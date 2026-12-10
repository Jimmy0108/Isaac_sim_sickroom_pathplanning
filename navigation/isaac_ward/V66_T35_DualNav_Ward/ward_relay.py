"""Authenticated T35-initiated ROS transport for the new ward."""

import asyncio
from collections import deque
import hashlib
import hmac
import json
import math
import os
from pathlib import Path
import secrets
import socket
import struct
import sys
import time
from runpy import run_path

PORT = 17662
HEADER = struct.Struct("!16s16sQBBB")
ZERO_SESSION = bytes(16)
CHUNK = 1100
MAX_CHUNKS = 16
PING, MODE, COMMAND, STATUS = range(4)
SCAN, CLOCK, JOINTS, STATIC_TF, TRUTH, GOAL = range(4, 10)
PATH_PREVIEW = 10
COMMAND_VALUE = struct.Struct("!Q16sdd")
MODES = {"disabled", "panel", "keyboard", "joy", "nav2", "v66"}


def key_path(folder):
    return Path(os.environ.get("WARD_RELAY_KEY_FILE", str(folder / "ward_relay.key"))).expanduser()


def load_key(folder):
    path = key_path(folder)
    try:
        content = path.read_text(encoding="ascii")
    except FileNotFoundError as exc:
        raise RuntimeError(
            f"Relay key missing: {path}. Place the same ward_relay.key on T35 and the Isaac Sim host."
        ) from exc
    except OSError as exc:
        raise RuntimeError(f"Cannot read relay key: {path} ({exc.strerror}).") from exc
    except UnicodeError as exc:
        raise RuntimeError(f"Invalid relay key encoding: {path}. Copy the original key file.") from exc
    try:
        value = bytes.fromhex(content.strip())
    except ValueError as exc:
        raise RuntimeError(f"Invalid relay key format: {path}. Copy the original key file.") from exc
    if len(value) != 32:
        raise RuntimeError(f"Invalid relay key length: {path}. Copy the original key file.")
    return value


def generate_key(folder):
    path = key_path(folder)
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as stream:
        stream.write(secrets.token_hex(32) + "\n")
    print("Paired key created:", path)


def relay_address(host_mode):
    """Return the listener address on Isaac Sim or the configured T35 destination."""
    try:
        port = int(os.environ.get("WARD_RELAY_PORT", PORT))
    except ValueError as exc:
        raise RuntimeError("WARD_RELAY_PORT must be an integer from 1 through 65535.") from exc
    if not 1 <= port <= 65535:
        raise RuntimeError("WARD_RELAY_PORT must be an integer from 1 through 65535.")
    if host_mode:
        return ("0.0.0.0", port)
    host = (os.environ.get("WARD_A6000_HOST") or os.environ.get("V66_A6000_HOST", "")).strip()
    if not host:
        raise RuntimeError("Set WARD_A6000_HOST on T35 to the current Isaac Sim host IP or DNS name.")
    return (host, port)


class Wire:
    def __init__(self, key, sock):
        self.key = key
        self.sock = sock
        self.number = 0
        self.received = {}
        self.fragments = {}

    def send(self, client, server, kind, payload, address):
        count = max(1, (len(payload) + CHUNK - 1) // CHUNK)
        if count > MAX_CHUNKS:
            print(f"[WARD LINK] stream {kind} payload exceeds the telemetry budget", flush=True)
            return None
        self.number += 1
        for index in range(count):
            data = (HEADER.pack(client, server, self.number, kind, index, count)
                    + payload[index * CHUNK:(index + 1) * CHUNK])
            try:
                self.sock.sendto(data + hmac.digest(self.key, data, hashlib.sha256), address)
            except (BlockingIOError, ConnectionRefusedError):
                return None
        return self.number

    def read(self):
        for _ in range(128):
            try:
                packet, addr = self.sock.recvfrom(1400)
            except (BlockingIOError, ConnectionRefusedError):
                return
            if len(packet) < HEADER.size + 32:
                continue
            body, tag = packet[:-32], packet[-32:]
            if not hmac.compare_digest(tag, hmac.digest(self.key, body, hashlib.sha256)):
                continue
            client, server, number, kind, index, count = HEADER.unpack_from(body)
            if number == 0 or kind > PATH_PREVIEW or not 0 <= index < count <= MAX_CHUNKS:
                continue
            yield client, server, number, kind, index, count, body[HEADER.size:], addr

    def reset_input(self):
        self.received.clear()
        self.fragments.clear()

    def assemble(self, number, kind, index, count, chunk):
        if number <= self.received.get(kind, 0):
            return None
        current = self.fragments.get(kind)
        if current is None or number > current[0]:
            current = (number, count, {})
            self.fragments[kind] = current
        if current[:2] != (number, count):
            return None
        current[2][index] = chunk
        if len(current[2]) != count:
            return None
        self.received[kind] = number
        del self.fragments[kind]
        return b"".join(current[2][i] for i in range(count))


def payload_json(value):
    return json.dumps(value, separators=(",", ":"), allow_nan=False).encode()


async def run(folder, isaac=None):
    remote = isaac is not None
    key = load_key(folder)
    address = relay_address(remote)
    t35_host = os.environ.get("WARD_T35_HOST", "").strip() if remote else ""
    next_keepalive = 0.0

    import rclpy
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.serialization import deserialize_message, serialize_message
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState, LaserScan
    from std_msgs.msg import String
    from tf2_msgs.msg import TFMessage

    if remote:
        import omni.kit.app
    context = Context()
    rclpy.init(args=[], context=context, domain_id=0)
    node = rclpy.create_node("ward_relay_a6000" if remote else "ward_relay_t35", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.setblocking(False)
    wire = Wire(key, sock)
    latest = {}
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    specs = {
        SCAN: ("/ward/raw/scan", "/scan", LaserScan, qos_profile_sensor_data),
        CLOCK: ("/ward/raw/clock", "/clock", Clock, qos_profile_sensor_data),
        JOINTS: ("/ward/raw/joints", "/joint_states", JointState, qos_profile_sensor_data),
        STATIC_TF: ("/ward/raw/static_tf", "/tf_static", TFMessage, latched),
        TRUTH: ("/ward/raw/truth", "/ward/truth", Odometry, qos_profile_sensor_data),
        GOAL: (None, "/ward/goal_relative", PoseStamped, 10),
    }
    client = ZERO_SESSION if remote else secrets.token_bytes(16)
    server = secrets.token_bytes(16) if remote else ZERO_SESSION
    retired = deque(maxlen=32)
    peer = None
    peer_at = -math.inf
    status_at = -math.inf
    last_status_seq = 0
    last_zero = -math.inf
    last_zero_epoch = None
    mode_at = -math.inf
    next_tick = 0.
    challenge = {}
    latest_static = None
    last_static_payload = None
    zero_epoch = secrets.token_hex(16)

    def receive_mode(msg):
        nonlocal mode_at
        try:
            data = json.loads(msg.data)
            mode, epoch = data["mode"], data["epoch"]
            if mode in MODES and len(bytes.fromhex(epoch)) == 16:
                latest[MODE] = (mode, epoch)
                mode_at = time.monotonic()
        except (ValueError, TypeError, KeyError):
            return

    def receive_command(msg):
        try:
            epoch, v, w = json.loads(msg.data)
            if len(bytes.fromhex(epoch)) == 16 and math.isfinite(v) and math.isfinite(w):
                latest[COMMAND] = (epoch, v, w, time.monotonic())
        except (ValueError, TypeError):
            return

    current_request = ("disabled", zero_epoch)
    preview = None
    preview_file = Path(folder) / "ward_path_preview.py"
    if remote and preview_file.is_file():
        preview = run_path(str(preview_file))["PreviewDisplay"](isaac)
    try:
        if remote:
            sock.bind(address)
            for kind, (source, _, cls, qos) in specs.items():
                if source:
                    node.create_subscription(cls, source,
                        lambda msg, kind=kind: latest.__setitem__(kind, msg), qos)
        else:
            sock.connect(address)
            publishers = {kind: node.create_publisher(cls, target, qos)
                          for kind, (_, target, cls, qos) in specs.items()}
            status_pub = node.create_publisher(String, "/ward/link/status", 10)
            node.create_subscription(String, "/ward/wire/mode", receive_mode, 10)
            node.create_subscription(String, "/ward/wire/cmd", receive_command, 1)
        endpoint = f"UDP {address[1]}" if remote else f"{address[0]}:{address[1]} (UDP)"
        print(f"[WARD LINK] {'Isaac Sim listening' if remote else 'T35 dialing'} {endpoint}", flush=True)
        while context.ok():
            now = time.monotonic()
            # Establish the UDP route before the first authenticated T35 ping.
            if t35_host and now - peer_at >= 1.5 and now >= next_keepalive:
                next_keepalive = now + 1.0
                try:
                    wire.send(ZERO_SESSION, ZERO_SESSION, PING, b"", (t35_host, address[1]))
                except OSError:
                    pass  # A transient route error should not stop the listener.
            for c, s, seq, kind, index, count, chunk, addr in wire.read():
                if remote:
                    if kind == PING and s in (ZERO_SESSION, server):
                        if c != client:
                            if c in retired or now - peer_at < 1.5:
                                continue
                            retired.append(client)
                            client = c
                            peer = addr
                            wire.reset_input()
                            challenge.clear()
                            last_zero = -math.inf
                            last_zero_epoch = None
                            isaac.accept_mode("disabled", secrets.token_hex(16))
                        if addr == peer and wire.assemble(seq, kind, index, count, chunk) is not None:
                            peer_at = now
                            isaac.heartbeat()
                        continue
                    if (c, s, addr) != (client, server, peer) or now - peer_at > 1.5:
                        continue
                    data = wire.assemble(seq, kind, index, count, chunk)
                    if data is None:
                        continue
                    if kind == PATH_PREVIEW and preview is not None:
                        preview.draw(data, now)
                        continue
                    if kind == MODE:
                        try:
                            mode, epoch, ack = json.loads(data)
                            if (mode in MODES and len(bytes.fromhex(epoch)) == 16
                                    and now - challenge.get(ack, -math.inf) < .9):
                                isaac.accept_mode(mode, epoch)
                        except (ValueError, TypeError):
                            continue
                    if kind == COMMAND and len(data) == COMMAND_VALUE.size:
                        ack, epoch, v, w = COMMAND_VALUE.unpack(data)
                        if (now - challenge.get(ack, -math.inf) < .9
                                and math.isfinite(v) and math.isfinite(w)):
                            accepted = isaac.receive_twist(v, w, epoch.hex())
                            if not v and not w and accepted:
                                last_zero = now
                                last_zero_epoch = epoch.hex()
                    continue

                if c != client or s in (ZERO_SESSION, *retired):
                    continue
                if s != server:
                    if kind != STATUS or now - status_at < 1.5:
                        continue
                    retired.append(server)
                    server = s
                    current_request = ("disabled", secrets.token_hex(16))
                    latest.clear()
                    wire.reset_input()
                    last_static_payload = None
                    print("[WARD LINK] Authenticated Isaac Sim session connected", flush=True)
                data = wire.assemble(seq, kind, index, count, chunk)
                if data is None:
                    continue
                if kind == STATUS:
                    try:
                        status = json.loads(data)
                        if not isinstance(status, dict):
                            continue
                    except ValueError:
                        continue
                    status_at = now
                    last_status_seq = seq
                    status["connected"] = True
                    out = String()
                    out.data = payload_json(status).decode()
                    status_pub.publish(out)
                elif kind in publishers and (kind != STATIC_TF or data != last_static_payload):
                    publishers[kind].publish(deserialize_message(data, specs[kind][2]))
                    if kind == STATIC_TF:
                        last_static_payload = data

            for _ in range(16):
                executor.spin_once(timeout_sec=0.)
            if remote:
                if STATIC_TF in latest:
                    latest_static = bytes(serialize_message(latest.pop(STATIC_TF)))
                if peer is not None and now - peer_at < 1.5:
                    if now >= next_tick:
                        status = dict(isaac.status())
                        status["path_preview"] = preview is not None
                        status["zero_ack"] = last_zero_epoch == status.get("epoch") and now - last_zero < 1.
                        number = wire.send(client, server, STATUS, payload_json(status), peer)
                        if number is not None:
                            challenge[number] = now
                        challenge = {seq: t for seq, t in challenge.items() if now - t < 1.}
                        if latest_static:
                            wire.send(client, server, STATIC_TF, latest_static, peer)
                        next_tick = now + .2
                    goal = isaac.pop_goal()
                    if goal is not None:
                        latest[GOAL] = goal
                        if preview is not None:
                            preview.remember_goal(goal)
                    for kind, msg in latest.items():
                        wire.send(client, server, kind, bytes(serialize_message(msg)), peer)
                    latest.clear()
                if preview is not None:
                    preview.expire(now, isaac.mode in {"nav2", "v66"} and isaac.timeline.is_playing())
                await omni.kit.app.get_app().next_update_async()
            else:
                if now >= next_tick:
                    wire.send(client, ZERO_SESSION, PING, b"", address)
                    if now - status_at < .9:
                        current_request = latest.pop(MODE, current_request)
                        if now - mode_at > .9 and current_request[0] != "disabled":
                            current_request = ("disabled", secrets.token_hex(16))
                            latest.pop(COMMAND, None)
                        mode, epoch = current_request
                        wire.send(client, server, MODE, payload_json([mode, epoch, last_status_seq]), address)
                        if mode == "disabled":
                            wire.send(client, server, COMMAND,
                                      COMMAND_VALUE.pack(last_status_seq, bytes.fromhex(epoch), 0., 0.), address)
                    next_tick = now + .15
                cmd = latest.pop(COMMAND, None)
                if cmd and current_request[0] != "disabled" and now - status_at < .9:
                    epoch, v, w, received = cmd
                    if epoch == current_request[1] and now - received < .3:
                        wire.send(client, server, COMMAND,
                                  COMMAND_VALUE.pack(last_status_seq, bytes.fromhex(current_request[1]), v, w), address)
                await asyncio.sleep(.005)
    finally:
        if preview is not None:
            preview.clear()
        if remote:
            isaac.accept_mode("disabled", secrets.token_hex(16))
        sock.close()
        executor.remove_node(node)
        node.destroy_node()
        executor.shutdown()
        context.try_shutdown()


def start_isaac(runtime, bundle_directory):
    import builtins

    folder = Path(bundle_directory)
    load_key(folder)
    old = getattr(builtins, "_v66_scan_clock_task", None)

    async def restart():
        if old is not None and not old.done():
            old.cancel()
            try:
                await old
            except asyncio.CancelledError:
                pass
        await run(folder, runtime)

    def report(task):
        if not task.cancelled() and task.exception():
            print("[WARD LINK]", str(task.exception()), flush=True)

    task = asyncio.ensure_future(restart())
    task.add_done_callback(report)
    builtins._v66_scan_clock_task = task
    return task


if __name__ == "__main__":
    folder = Path(__file__).resolve().parent
    try:
        if sys.argv[1:] == ["--generate-key"]:
            generate_key(folder)
        elif sys.argv[1:]:
            raise RuntimeError("Usage: ward_relay.py [--generate-key]")
        else:
            asyncio.run(run(folder))
    except KeyboardInterrupt:
        pass
    except (OSError, RuntimeError) as exc:
        raise SystemExit(str(exc)) from exc
