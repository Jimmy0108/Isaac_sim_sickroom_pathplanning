"""T35 wheel odometry, source selection and common B-goal router."""

import argparse
from collections import deque
import hashlib
import json
import math
import os
from pathlib import Path
import select
import sys
import time
from uuid import uuid4

MODES = ("disabled", "panel", "keyboard", "joy", "nav2", "v66")
NAVIGATION = ("nav2", "v66")
NAV2_GOAL_XY_TOLERANCE_M = .12
NAV2_GOAL_YAW_TOLERANCE_RAD = .15
ROOT = Path(__file__).resolve().parent


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def angle_delta(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def combine(a, b):
    x, y, theta = a
    u, v, phi = b
    return (x + math.cos(theta) * u - math.sin(theta) * v,
            y + math.sin(theta) * u + math.cos(theta) * v,
            angle_delta(theta + phi))


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def encoders(profile):
    return [profile.get(f"{side}_joint") or profile[f"{side}_joint_prim"].rsplit("/", 1)[-1]
            for side in ("left", "right")]


class WheelOdometry:
    def __init__(self, radius, track, signs, max_speed):
        self.radius = radius
        self.track = track
        self.signs = signs
        self.max_speed = max_speed
        self.position = (0., 0., 0.)
        self.previous = None
        self.distance = 0.

    def update(self, left, right, stamp):
        current = (left, right)
        if not all(map(math.isfinite, current)):
            raise ValueError("nonfinite wheel angle")
        if self.previous is None:
            self.previous = (current, stamp)
            return 0., 0.
        previous, seen = self.previous
        dt = (stamp - seen) * 1e-9
        if dt == 0.:
            return None
        # Unwrapping is ambiguous if a wheel could turn over pi between samples.
        if dt < 0. or dt * self.max_speed >= math.pi:
            raise ValueError("wheel clock reset or gaps too long for reliable odometry")
        tracks = [angle_delta(a - b) * sign * self.radius
                  for a, b, sign in zip(current, previous, self.signs)]
        distance = sum(tracks) / 2
        turn = (tracks[1] - tracks[0]) / self.track
        self.distance += abs(distance)
        step = (distance, 0., turn) if abs(turn) < 1e-9 else (
            distance * math.sin(turn) / turn, distance * (1 - math.cos(turn)) / turn, turn)
        self.position = combine(self.position, step)
        self.previous = (current, stamp)
        return distance / dt, turn / dt


def publish_json(publisher, value):
    from std_msgs.msg import String

    message = String()
    message.data = json.dumps(value, ensure_ascii=False, allow_nan=False)
    publisher.publish(message)


def quaternion(q, theta):
    q.z, q.w = math.sin(theta / 2), math.cos(theta / 2)


def run(profile_path):
    import rclpy
    from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import Odometry
    from rclpy.action import ActionClient
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.parameter import Parameter
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState, Joy, LaserScan
    from std_msgs.msg import Empty, String
    from tf2_ros import Buffer, TransformBroadcaster, TransformException, TransformListener

    profile = json.loads(Path(profile_path).read_text(encoding="utf-8-sig"))
    scene = str(profile["scene_id"])
    profile_hash = hashlib.sha256(json.dumps(profile, sort_keys=True, separators=(",", ":"),
                                             allow_nan=False).encode()).hexdigest()
    wheel_names = encoders(profile)
    raw_yaw_offset = math.pi if int(profile.get("base_front_sign", 1)) < 0 else 0.
    wheel_r, track = float(profile["wheel_radius_m"]), float(profile["wheel_track_m"])
    signs = (int(profile["left_sign"]), int(profile["right_sign"]))
    max_v, max_w = float(profile["max_v"]), float(profile["max_w"])
    if (not all(math.isfinite(value) and value > 0 for value in (wheel_r, track, max_v, max_w))
            or not all(sign in (-1, 1) for sign in signs) or len(set(wheel_names)) != 2):
        raise ValueError("invalid vehicle wheel profile")
    max_wheel = max(12., (max_v + max_w * track / 2) / wheel_r)
    odom = WheelOdometry(wheel_r, track, signs, max_wheel)

    class Controller(Node):
        def __init__(self):
            super().__init__("ward_control", parameter_overrides=[Parameter("use_sim_time", value=True)])
            self.buffer = Buffer(node=self)
            self.listener = TransformListener(self.buffer, self)
            self.tf = TransformBroadcaster(self)
            self.client = ActionClient(self, NavigateToPose, "/navigate_to_pose")
            self.mode_pub = self.create_publisher(String, "/ward/wire/mode", 10)
            self.cmd_pub = self.create_publisher(String, "/ward/wire/cmd", 1)
            self.status_pub = self.create_publisher(String, "/ward/drive/status", 10)
            self.odom_pub = self.create_publisher(Odometry, "/odom", 10)
            self.b_preview = self.create_publisher(PoseStamped, "/v66/goal_map", 10)
            self.custom_goal = self.create_publisher(PoseStamped, "/ward/navigation/v66/goal", 10)
            self.custom_cancel = self.create_publisher(Empty, "/ward/navigation/v66/cancel", 10)
            self.link = {}
            self.link_at = self.odom_at = self.scan_at = self.joy_at = -math.inf
            # Keep the 0.6 s TF freshness window even at 240 samples per sim second.
            self.scan_stamps = deque(maxlen=160)
            self.epoch = uuid4().hex
            self.mode = self.requested = "disabled"
            self.phase = "disabled"
            self.request_id = ""
            self.detail = "Waiting for A6000"
            self.deadline = 0.
            self.input_value = None
            self.odom_fault = ""
            self.latest_goal = None
            self.job = None
            self.goal_handle = None
            self.joy_config = None
            self.neutral_seen = False
            self.truth_history = deque(maxlen=120)
            self.last_status_at = -math.inf
            self.create_subscription(String, "/ward/link/status", self.link_update, 10)
            self.create_subscription(JointState, "/joint_states", self.wheels, qos_profile_sensor_data)
            self.create_subscription(LaserScan, "/scan", self.scan, qos_profile_sensor_data)
            self.create_subscription(Odometry, "/ward/truth", self.truth, qos_profile_sensor_data)
            self.create_subscription(String, "/ward/drive/request", self.select_mode, 10)
            self.create_subscription(Empty, "/ward/drive/keyboard_exit", self.keyboard_exit, 10)
            self.create_subscription(Twist, "/ward/cmd_vel/keyboard",
                                     lambda msg: self.candidate("keyboard", msg), 1)
            self.create_subscription(Twist, "/ward/cmd_vel/nav2",
                                     lambda msg: self.candidate("nav2", msg), 1)
            self.create_subscription(Twist, "/ward/cmd_vel/v66",
                                     lambda msg: self.candidate("v66", msg), 1)
            self.create_subscription(Joy, "/joy", self.joy, qos_profile_sensor_data)
            self.create_subscription(PoseStamped, "/ward/goal_relative", self.goal, 10)
            self.create_subscription(String, "/ward/navigation/v66/status", self.custom_result, 10)
            self.create_timer(.05, self.update, clock=Clock(clock_type=ClockType.STEADY_TIME))

        def notice(self, text):
            self.detail = text
            print("[WARD]", text, flush=True)

        def link_update(self, msg):
            try:
                report = json.loads(msg.data)
                if isinstance(report, dict):
                    self.link = report
                    self.link_at = time.monotonic()
            except ValueError:
                return

        def scan(self, msg):
            if (msg.header.frame_id == profile.get("lidar_frame", "laser")
                    and len(msg.ranges) == int(profile.get("scan_beams", 720))
                    and any(math.isfinite(value) and msg.range_min <= value <= msg.range_max for value in msg.ranges)):
                self.scan_stamps.append(msg.header.stamp)
                self.scan_at = time.monotonic()

        def wheels(self, msg):
            if self.odom_fault:
                return
            try:
                left, right = (msg.position[msg.name.index(name)] for name in wheel_names)
                step = odom.update(left, right, stamp_ns(msg.header.stamp))
            except (IndexError, ValueError) as exc:
                self.odom_fault = f"Wheel feedback invalid: {exc}. Restart this session."
                self.stop(self.odom_fault)
                return
            if step is None:
                return
            self.odom_at = time.monotonic()
            v, w = step
            x, y, theta = odom.position
            odo = Odometry()
            odo.header.frame_id = "odom"
            odo.header.stamp = msg.header.stamp
            odo.child_frame_id = "base_link"
            odo.pose.pose.position.x, odo.pose.pose.position.y = x, y
            quaternion(odo.pose.pose.orientation, theta)
            odo.twist.twist.linear.x, odo.twist.twist.angular.z = v, w
            self.odom_pub.publish(odo)
            tf = TransformStamped()
            tf.header = odo.header
            tf.child_frame_id = odo.child_frame_id
            tf.transform.translation.x, tf.transform.translation.y = x, y
            tf.transform.rotation = odo.pose.pose.orientation
            self.tf.sendTransform(tf)

        def truth(self, msg):
            pose = msg.pose.pose
            theta = yaw(pose.orientation)
            if msg.child_frame_id == "sim_base_raw":
                theta = angle_delta(theta + raw_yaw_offset)
            self.truth_history.append((stamp_ns(msg.header.stamp), msg.header.frame_id,
                                       (pose.position.x, pose.position.y, theta)))

        def select_mode(self, msg):
            try:
                request = json.loads(msg.data)
                desired, request_id = request["mode"], request["id"]
                if desired not in MODES or not isinstance(request_id, str) or request_id == self.request_id:
                    return
            except (TypeError, ValueError, KeyError):
                return
            self.request_id = request_id
            if desired == "joy":
                try:
                    self.joy_config = load_joy_config()
                    if time.monotonic() - self.joy_at > 1.:
                        raise ValueError("Joystick stream unavailable")
                except (OSError, ValueError, KeyError) as exc:
                    self.stop(str(exc))
                    return
            self.stop(f"Stopping before selecting {desired}")
            self.requested = desired
            self.deadline = time.monotonic() + 15.

        def keyboard_exit(self, _msg):
            if "keyboard" in (self.mode, self.requested):
                self.stop("Keyboard control has exited")

        def stop(self, detail):
            self.cancel_job()
            self.input_value = None
            self.latest_goal = None
            self.mode = self.requested = "disabled"
            self.phase = "stopping"
            self.deadline = time.monotonic() + 15.
            self.epoch = uuid4().hex
            self.notice(detail)

        def candidate(self, mode, msg):
            if (self.phase != "armed" or self.mode != mode
                    or (mode in NAVIGATION and (self.job is None or self.job.get("ending") or self.job.get("canceling")))):
                return
            v, w = msg.linear.x, msg.angular.z
            if math.isfinite(v) and math.isfinite(w):
                self.input_value = v, w, time.monotonic()

        def joy(self, msg):
            self.joy_at = time.monotonic()
            if self.mode != "joy" or self.phase != "armed" or not self.joy_config:
                return
            cfg = self.joy_config
            try:
                linear = (float(msg.axes[cfg["linear_axis"]]) - cfg.get("linear_center", 0.)) * cfg["linear_sign"]
                angular = (float(msg.axes[cfg["angular_axis"]]) - cfg.get("angular_center", 0.)) * cfg["angular_sign"]
                pressed = bool(msg.buttons[cfg["deadman"]])
            except IndexError:
                self.stop("Joystick layout does not match its calibration")
                return
            if not (math.isfinite(linear) and math.isfinite(angular)):
                self.stop("Invalid joystick axis sample")
                return
            if not pressed:
                self.neutral_seen = abs(linear) < .12 and abs(angular) < .12
            cmd = Twist()
            if self.neutral_seen and pressed:
                cmd.linear.x = max_v * deadzone(linear)
                cmd.angular.z = max_w * deadzone(angular)
            self.candidate("joy", cmd)

        def goal(self, msg):
            if self.phase != "armed" or self.mode not in NAVIGATION or self.job:
                self.notice("B discarded: select an idle navigation mode before submitting")
                return
            if msg.header.frame_id != "base_link" or stamp_ns(msg.header.stamp) <= 0:
                self.notice("B discarded: missing timestamp or robot-relative frame")
                return
            self.latest_goal = (msg, time.monotonic())

        def start_goal(self, now):
            msg, received = self.latest_goal
            if now - received > 4.:
                self.notice("B discarded: timestamped map transform unavailable")
                self.latest_goal = None
                return
            age = self.get_clock().now().nanoseconds - stamp_ns(msg.header.stamp)
            if age > 1_500_000_000:
                self.latest_goal = None
                self.notice("B discarded: its simulation timestamp is stale")
                return
            if age < -200_000_000:
                return
            try:
                transform = self.buffer.lookup_transform("map", "base_link", Time.from_msg(msg.header.stamp)).transform
            except TransformException:
                return
            relative = (msg.pose.position.x, msg.pose.position.y, yaw(msg.pose.orientation))
            if not all(map(math.isfinite, relative)):
                self.latest_goal = None
                self.notice("B discarded: invalid pose")
                return
            target = combine((transform.translation.x, transform.translation.y, yaw(transform.rotation)), relative)
            goal = PoseStamped()
            goal.header.stamp = msg.header.stamp
            goal.header.frame_id = "map"
            goal.pose.position.x, goal.pose.position.y = target[:2]
            quaternion(goal.pose.orientation, target[2])
            self.b_preview.publish(goal)
            self.latest_goal = None
            try:
                sample = min(self.truth_history, key=lambda row: abs(row[0] - stamp_ns(msg.header.stamp)))
                truth_goal = (sample[1], combine(sample[2], relative)) if abs(sample[0] - stamp_ns(msg.header.stamp)) < 150_000_000 else None
            except ValueError:
                truth_goal = None
            job = {"mode": self.mode, "start": now, "sim_ns": self.get_clock().now().nanoseconds,
                   "distance": odom.distance, "stamp": stamp_ns(msg.header.stamp),
                   "target": target, "truth_goal": truth_goal}
            self.job = job
            self.notice(f"B dispatched to {self.mode}, map=({target[0]:.3f}, {target[1]:.3f}, {math.degrees(target[2]):.1f}°)")
            if self.mode == "v66":
                self.custom_goal.publish(goal)
            else:
                request = NavigateToPose.Goal()
                request.pose = goal
                self.client.send_goal_async(request).add_done_callback(lambda future: self.nav2_accept(future, job))

        def nav2_accept(self, future, job):
            try:
                handle = future.result()
                if not handle.accepted:
                    self.result(job, "REJECTED", "Nav2 rejected B")
                    return
                if self.job is not job:
                    handle.cancel_goal_async()
                    return
                self.goal_handle = handle
                if job.get("canceling"):
                    handle.cancel_goal_async()
                handle.get_result_async().add_done_callback(lambda done: self.nav2_result(done, job))
            except Exception as exc:
                self.result(job, "FAILED", str(exc))

        def nav2_result(self, future, job):
            try:
                status = future.result().status
                self.result(job, {4: "SUCCEEDED", 5: "CANCELED"}.get(status, "FAILED"), f"Nav2 status={status}")
            except Exception as exc:
                self.result(job, "FAILED", str(exc))

        def custom_result(self, msg):
            try:
                value = json.loads(msg.data)
                job = self.job
                if (job is not None and job["mode"] == "v66" and value.get("goal_stamp_ns") == job["stamp"]
                        and value.get("state") in ("SUCCEEDED", "FAILED", "CANCELED", "REJECTED")):
                    self.result(job, value["state"], str(value.get("detail", "")))
            except (AttributeError, ValueError, TypeError):
                return

        def cancel_job(self):
            if self.job is None or self.job.get("ending") or self.job.get("canceling"):
                return
            self.job["canceling"] = True
            if self.job["mode"] == "v66":
                self.custom_cancel.publish(Empty())
            elif self.goal_handle is not None:
                self.goal_handle.cancel_goal_async()

        def result(self, job, result, reason):
            if self.job is not job or job.get("ending"):
                return
            self.input_value = None
            job["ending"] = (result, reason, time.monotonic())
            self.notice(f"[NAV BACKEND] {job['mode']} {result}: {reason}")

        def finish_result(self, now, stationary):
            job = self.job
            if not job or not job.get("ending"):
                return
            result, reason, ended = job["ending"]
            if not stationary and now - ended < 8.:
                return
            report = dict(backend=job["mode"], result=result, reason=reason,
                          distance_m=round(odom.distance-job["distance"], 4),
                          elapsed_wall_s=round(now-job["start"], 3),
                          elapsed_sim_s=round((self.get_clock().now().nanoseconds-job["sim_ns"]) * 1e-9, 3),
                          stopped=stationary, goal_map=job["target"])
            try:
                transform = self.buffer.lookup_transform("map", "base_link", Time())
                age_ns = self.get_clock().now().nanoseconds - stamp_ns(transform.header.stamp)
                if abs(age_ns) <= 600_000_000:
                    tf = transform.transform
                    report["map_error"] = pose_error(
                        (tf.translation.x, tf.translation.y, yaw(tf.rotation)), job["target"])
            except TransformException:
                pass
            if stationary and job["truth_goal"] and self.truth_history:
                stamp, frame, actual = self.truth_history[-1]
                expected, target = job["truth_goal"]
                if frame == expected and abs(stamp-self.get_clock().now().nanoseconds) < 300_000_000:
                    report["world_error"] = pose_error(actual, target)
            if job["mode"] == "nav2" and result == "SUCCEEDED":
                report["backend_result"] = result
                report["result"], report["reason"] = verify_nav2_arrival(report)
            self.notice(f"[NAV RESULT] {job['mode']} {report['result']}: {report['reason']}")
            print("[WARD METRICS]", json.dumps(report, allow_nan=False), flush=True)
            self.job = self.goal_handle = None

        def localized(self):
            if not self.buffer.can_transform("map", "base_link", Time()):
                return False
            now = self.get_clock().now().nanoseconds
            return any(0 <= now - stamp_ns(stamp) < 600_000_000
                       and self.buffer.can_transform("map", profile.get("lidar_frame", "laser"), Time.from_msg(stamp))
                       for stamp in reversed(self.scan_stamps))

        def update(self):
            now = time.monotonic()
            link_ok = (now - self.link_at < 1.25 and self.link.get("connected") is True
                       and self.link.get("scene_id") == scene
                       and self.link.get("profile_sha256") == profile_hash
                       and self.link.get("playing") is True and self.link.get("sensor_ready") is True)
            sensor_ok = not self.odom_fault and max(now-self.odom_at, now-self.scan_at) < 1.5
            matches = link_ok and self.link.get("epoch") == self.epoch and self.link.get("mode") == self.mode
            stationary = bool(link_ok and self.link.get("stationary") is True)
            self.finish_result(now, stationary)
            if self.phase == "armed" and (
                not (matches and sensor_ok) or self.link.get("fault")
                or (self.mode in NAVIGATION and not self.localized())
                or (self.mode == "joy" and now - self.joy_at > .75)
            ):
                self.stop("Command authority revoked: " + str(self.link.get("fault") or "feedback/TF/joystick stale"))
            if self.phase in ("stopping", "arming") and now > self.deadline:
                self.mode = self.requested = "disabled"
                self.phase = "failed"
                self.epoch = uuid4().hex
                self.notice("Handoff timed out. Verify link, stationary feedback and navigation state; select again.")
            if self.phase == "stopping" and matches and stationary and self.link.get("zero_ack") and self.job is None:
                desired = self.requested
                if desired == "disabled":
                    self.phase = "disabled"
                    self.notice("Drive disabled and vehicle stationary")
                elif (sensor_ok and (desired not in NAVIGATION or self.localized())
                      and (desired != "nav2" or self.client.server_is_ready())
                      and (desired != "joy" or now - self.joy_at <= .75)):
                    self.epoch, self.mode = uuid4().hex, desired
                    self.phase = "arming"
            elif self.phase == "arming" and matches and stationary and sensor_ok and not self.link.get("fault"):
                self.phase = "armed"
                self.neutral_seen = False
                self.notice(f"Selected {self.mode}")
            if self.latest_goal and self.phase == "armed" and stationary:
                self.start_goal(now)
            if self.latest_goal and now - self.latest_goal[1] > 4.:
                self.latest_goal = None
                self.notice("B expired waiting for stationary feedback")
            if now - self.last_status_at >= .2:
                nav2_goal_stamp = None
                if (self.job and self.job["mode"] == "nav2"
                        and not self.job.get("ending") and not self.job.get("canceling")):
                    nav2_goal_stamp = self.job["stamp"]
                publish_json(self.mode_pub, {"mode": self.mode, "epoch": self.epoch})
                publish_json(self.status_pub, {"mode": self.mode, "phase": self.phase, "id": self.request_id,
                             "detail": self.detail, "scene_id": scene, "stationary": stationary,
                             "nav2_preview_goal_ns": nav2_goal_stamp,
                             "profile_match": self.link.get("profile_sha256") == profile_hash,
                             "link_ready": bool(link_ok), "odom_fault": self.odom_fault})
                self.last_status_at = now
            if self.phase == "armed" and self.mode not in ("disabled", "panel"):
                v, w = 0., 0.
                if self.input_value is not None:
                    cv, cw, received = self.input_value
                    limit = .30 if self.mode == "keyboard" else .60
                    if now - received < limit:
                        v, w = max(-max_v, min(max_v, cv)), max(-max_w, min(max_w, cw))
                publish_json(self.cmd_pub, [self.epoch, v, w])

    rclpy.init(args=[])
    node = Controller()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def pose_error(actual, target):
    return {"xy_m": round(math.hypot(actual[0]-target[0], actual[1]-target[1]), 4),
            "yaw_deg": round(abs(math.degrees(angle_delta(actual[2]-target[2]))), 3)}


def verify_nav2_arrival(report):
    for frame in ("map", "world"):
        error = report.get(f"{frame}_error")
        if error and (error["xy_m"] > NAV2_GOAL_XY_TOLERANCE_M
                      or error["yaw_deg"] > round(math.degrees(NAV2_GOAL_YAW_TOLERANCE_RAD), 3)):
            return "FAILED", (f"Nav2 reported success but the {frame} error is "
                              f"{error['xy_m']:.3f} m / {error['yaw_deg']:.1f} deg")
    if not report["stopped"] or "map_error" not in report:
        return "UNVERIFIED", "Nav2 reported success; standstill or map pose could not be verified"
    return "SUCCEEDED", "Nav2 reported success and reached B within tolerance at standstill"


def deadzone(value):
    return math.copysign(max(0., abs(value)-.12) / .88, value)


def load_joy_config():
    data = json.loads((ROOT / "ward_joy.json").read_text(encoding="utf-8"))
    for field in ("linear_axis", "angular_axis", "deadman"):
        if not isinstance(data[field], int) or data[field] < 0:
            raise ValueError(f"Invalid joystick setting {field}")
    if data["linear_axis"] == data["angular_axis"]:
        raise ValueError("Joystick axes must differ")
    if any(data[field] not in (-1, 1) for field in ("linear_sign", "angular_sign")):
        raise ValueError("Invalid joystick axis direction")
    if any(not math.isfinite(data.get(field, 0.)) or abs(data.get(field, 0.)) > .3
           for field in ("linear_center", "angular_center")):
        raise ValueError("Invalid joystick center; recalibrate with the stick released")
    return data


def cli_select(node, desired):
    import rclpy
    from std_msgs.msg import String

    ticket = uuid4().hex
    status = {}
    node.create_subscription(String, "/ward/drive/status", lambda msg: status.update(json.loads(msg.data)), 10)
    pub = node.create_publisher(String, "/ward/drive/request", 10)
    deadline = time.monotonic() + 20.
    last = None
    while time.monotonic() < deadline and rclpy.ok():
        if status.get("id") != ticket:
            publish_json(pub, {"mode": desired, "id": ticket})
        else:
            if status.get("detail") != last:
                last = status.get("detail")
                print(last, flush=True)
            if status.get("phase") == ("disabled" if desired == "disabled" else "armed") and status.get("mode") == desired:
                return 0
            if status.get("phase") in ("failed", "disabled"):
                break
        rclpy.spin_once(node, timeout_sec=.2)
    print("Mode change did not complete. Check telemetry and stop state.", flush=True)
    return 1


def keyboard(node):
    import termios
    import tty

    import rclpy
    from geometry_msgs.msg import Twist
    from std_msgs.msg import Empty

    if not sys.stdin.isatty():
        raise RuntimeError("WASD must run in a terminal")
    pub = node.create_publisher(Twist, "/ward/cmd_vel/keyboard", 1)
    exit_pub = node.create_publisher(Empty, "/ward/drive/keyboard_exit", 10)
    fd = sys.stdin.fileno()
    options = termios.tcgetattr(fd)
    print("W/S forward/reverse, A/D rotate, Space stop, Q exit", flush=True)
    try:
        tty.setcbreak(fd)
        while rclpy.ok():
            if not select.select([fd], [], [], .2)[0]:
                continue
            key = os.read(fd, 1).lower()
            if key in (b"", b"q", b"\x1b"):
                break
            moves = {b"w": (.15, 0.), b"s": (-.15, 0.), b"a": (0., .35), b"d": (0., -.35), b" ": (0., 0.)}
            if key in moves:
                msg = Twist()
                msg.linear.x, msg.angular.z = moves[key]
                pub.publish(msg)
    finally:
        termios.tcsetattr(fd, termios.TCSADRAIN, options)
        if rclpy.ok():
            pub.publish(Twist())
            exit_pub.publish(Empty())
    return 0


def calibrate_joy(node):
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import Joy

    latest = []
    node.create_subscription(Joy, "/joy", lambda msg: latest.append(msg), qos_profile_sensor_data)

    def sample(prompt):
        input(prompt + "，保持姿態按 Enter")
        latest.clear()
        deadline = time.monotonic() + .8
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if not latest:
            raise RuntimeError("No /joy data; connect gamepad and start the Joy node")
        return latest[-1]

    neutral = sample("放開所有按鍵並置中搖桿")
    forward = sample("把蘑菇頭推向前")
    left = sample("把蘑菇頭推向左")
    enabled = sample("鬆開蘑菇頭，按住啟用鍵")

    def axis(msg):
        displacement = [value-center for value, center in zip(msg.axes, neutral.axes)]
        index = max(range(len(displacement)), key=lambda i: abs(displacement[i]))
        if abs(displacement[index]) < .4:
            raise ValueError("Insufficient joystick movement")
        return index, 1 if displacement[index] > 0 else -1

    linear, lsign = axis(forward)
    angular, asign = axis(left)
    buttons = [i for i, (now, old) in enumerate(zip(enabled.buttons, neutral.buttons)) if now and not old]
    if linear == angular or len(buttons) != 1:
        raise ValueError("Use two distinct axes and one enable button")
    path = ROOT / "ward_joy.json"
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps({"linear_axis": linear, "linear_sign": lsign, "angular_axis": angular,
                               "angular_sign": asign, "linear_center": neutral.axes[linear],
                               "angular_center": neutral.axes[angular], "deadman": buttons[0]}, indent=2), encoding="utf-8")
    temp.replace(path)
    print("Joystick mapping saved:", path)
    return 0


def main():
    import rclpy

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("run", "select", "keyboard", "calibrate-joy"), nargs="?", default="run")
    parser.add_argument("mode", choices=MODES, nargs="?")
    parser.add_argument("--vehicle-profile", type=Path, default=ROOT / "ward_vehicle_profile.json")
    args = parser.parse_args()
    if args.action == "run":
        run(args.vehicle_profile)
        return 0
    if args.action == "select" and args.mode is None:
        parser.error("select requires a mode")
    rclpy.init(args=[])
    node = rclpy.create_node("ward_cli_" + uuid4().hex[:8])
    try:
        if args.action == "select":
            return cli_select(node, args.mode)
        return keyboard(node) if args.action == "keyboard" else calibrate_joy(node)
    except (KeyboardInterrupt, EOFError):
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        print(str(exc), file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
