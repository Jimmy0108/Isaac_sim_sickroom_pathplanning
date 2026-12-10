"""One terminal entrypoint for the T35 Ward navigation and operator menu."""

import argparse
from contextlib import redirect_stdout
from datetime import datetime
import json
import math
from pathlib import Path
import os
import re
import shlex
import shutil
import signal
import subprocess
import sys
import time

from ward_isaac_audit import profile_digest
from ward_launcher_checks import check_dependencies, load_profile, report


BUNDLE = Path(__file__).resolve().parent
LOCALIZATION = ("ros2", "launch", "nav2_bringup", "localization_launch.py")
WINDOW_WORKER = """+owner=$1
shift
worker=$$
(
    while kill -0 "$worker" 2>/dev/null; do
        if ! kill -0 "$owner" 2>/dev/null; then
            kill -TERM "$worker" 2>/dev/null
            break
        fi
        sleep 1
    done
) &
exec "$@"
"""


def read_map(path):
    import yaml

    path = Path(path).expanduser().resolve()
    if path.suffix.lower() not in {".yaml", ".yml"}:
        raise ValueError("請選地圖 YAML")
    try:
        value = yaml.safe_load(path.read_text(encoding="utf-8-sig"))
    except yaml.YAMLError as exc:
        raise ValueError(f"地圖 YAML 格式無效：{path}") from exc
    if not isinstance(value, dict) or not isinstance(value.get("image"), str):
        raise ValueError("地圖 YAML 缺少影像路徑")
    image = (path.parent / value["image"]).resolve()
    if not image.is_file() or image.stat().st_size == 0:
        raise ValueError(f"缺少地圖影像 {image}")
    resolution = float(value["resolution"])
    origin = value["origin"]
    if (not math.isfinite(resolution) or resolution <= 0. or len(origin) != 3
            or not all(math.isfinite(float(x)) for x in origin)):
        raise ValueError("地圖解析度或原點無效")
    return path


def map_provenance(path, scene_id):
    sidecar = path.with_suffix(".ward.json")
    if not sidecar.is_file():
        print(f"舊地圖沒有病房來源紀錄：{path}")
        if input("確認這張圖屬於目前同一病房？輸入 y > ").strip().lower() != "y":
            raise ValueError("未確認舊地圖病房來源")
        return {"yaml": str(path), "source": "operator-confirmed", "scene_id": scene_id}
    value = json.loads(sidecar.read_text(encoding="utf-8-sig"))
    if not isinstance(value, dict) or not value.get("scene_id"):
        raise ValueError(f"地圖來源紀錄無效：{sidecar}")
    if value["scene_id"] != scene_id:
        raise ValueError(f"地圖屬於 {value['scene_id']}，目前場景是 {scene_id}。請選擇同病房的地圖。")
    return {**value, "yaml": str(path), "source": str(sidecar)}


def saved_maps(bundle):
    candidates = sorted((bundle / "runs").glob("*/*.yaml"), reverse=True)
    for candidate in candidates:
        try:
            yield read_map(candidate)
        except (OSError, ValueError, KeyError, TypeError):
            continue


def choose_map(args, scene_id):
    if args.map is not None:
        path = read_map(args.map)
        return path, map_provenance(path, scene_id)
    if args.new_map:
        return None, None
    print("\n地圖模式\n  1 重新建地圖（SLAM Toolbox）\n  2 使用舊地圖（Map Server + AMCL）")
    while True:
        selection = input("選擇 1 / 2（預設 1） > ").strip()
        if selection in {"", "1"}:
            return None, None
        if selection == "2":
            candidates = list(saved_maps(BUNDLE))
            for index, path in enumerate(candidates, start=1):
                print(f"  {index}: {path.parent.name}/{path.name}")
            value = input("輸入編號或地圖 YAML 路徑（Enter 回上層） > ").strip()
            if not value:
                continue
            try:
                if value.isdigit():
                    index = int(value)
                    if not 1 <= index <= len(candidates):
                        raise ValueError("地圖編號不存在")
                    path = candidates[index - 1]
                else:
                    path = read_map(value)
                return path, map_provenance(path, scene_id)
            except (OSError, ValueError, KeyError, TypeError) as exc:
                print(f"地圖無法載入　{exc}")


class Session:
    def __init__(self, run_dir, env):
        self.run_dir = run_dir
        self.env = env
        self.children = {}
        self.windows = {}
        self.tmux_session = None
        self.desktop_terminal = None
        self.desktop_windows = {}

    def start_rviz(self, software=False):
        current = self.children.get("rviz")
        if current is not None and current.poll() is None:
            current.terminate()
            try:
                current.wait(timeout=2)
            except subprocess.TimeoutExpired:
                current.kill()
                current.wait(timeout=2)
        args = ["rviz2", "-d", str(BUNDLE / "v66.rviz"), "--ros-args", "-p", "use_sim_time:=true"]
        if software:
            args = ["env", "LIBGL_ALWAYS_SOFTWARE=true", *args]
        renderer = BUNDLE / "ward_rviz_rendering.py"
        self.start("rviz", [sys.executable, str(renderer), str(self.run_dir), *args])

    def log(self, name):
        return self.run_dir / f"{name}.log"

    def foreground(self, args, timeout=None):
        return subprocess.run(args, cwd=BUNDLE, env=self.env, timeout=timeout).returncode == 0

    def check(self, args):
        with self.log("selfcheck").open("a", encoding="utf-8") as log:
            with subprocess.Popen(
                args, cwd=BUNDLE, env=self.env, stdout=subprocess.PIPE,
                stderr=subprocess.STDOUT, text=True, encoding="utf-8", errors="replace",
            ) as child:
                for line in child.stdout:
                    print(line, end="", flush=True)
                    log.write(line)
                    log.flush()
            return child.returncode == 0

    def serialize(self, destination):
        request = json.dumps({"filename": str(destination)}, ensure_ascii=False)
        report("CHECK", "SLAM Toolbox 位姿圖")
        try:
            result = subprocess.run([
                "ros2", "service", "call", "/slam_toolbox/serialize_map",
                "slam_toolbox/srv/SerializePoseGraph", request,
            ], cwd=BUNDLE, env=self.env, capture_output=True, text=True,
                encoding="utf-8", errors="replace", timeout=25)
        except subprocess.TimeoutExpired:
            self.log("serialize").write_text("serialize_map timed out\n", encoding="utf-8")
            report("WARN", "SLAM Toolbox 位姿圖", "序列化服務未回應。YAML 和地圖影像已保留。")
            return []
        self.log("serialize").write_text(result.stdout + result.stderr, encoding="utf-8")
        files = [destination.with_suffix(suffix) for suffix in (".posegraph", ".data")]
        valid = (result.returncode == 0 and re.search(r"\bresult\s*[=:]\s*0\b", result.stdout)
                 and all(path.is_file() and path.stat().st_size > 0 for path in files))
        if not valid:
            report("WARN", "SLAM Toolbox 位姿圖", "輸出或服務回傳異常，見 serialize.log。YAML 和影像已保留。")
            return []
        report("PASS", "SLAM Toolbox 位姿圖", ", ".join(path.name for path in files))
        return files

    def start(self, name, args):
        if name in self.children and self.children[name].poll() is None:
            return
        with self.log(name).open("ab") as output:
            self.children[name] = subprocess.Popen(
                args, cwd=BUNDLE, env=self.env, stdin=subprocess.DEVNULL,
                stdout=output, stderr=subprocess.STDOUT, start_new_session=True,
            )

    def tail(self, *names):
        for name in names:
            path = self.log(name)
            if path.is_file():
                with path.open("rb") as output:
                    output.seek(max(0, path.stat().st_size - 16000))
                    text = output.read().decode("utf-8", errors="replace")
                print(f"\n{path.name}\n" + "\n".join(text.splitlines()[-20:]))

    def new_window(self, name, command):
        if self.desktop_terminal:
            self.desktop_windows[name] = subprocess.Popen([
                self.desktop_terminal, "--window", "--wait", f"--title=T35 {name}",
                f"--working-directory={BUNDLE}", "--",
                "bash", "-c", WINDOW_WORKER, "ward_window", str(os.getpid()), *command,
            ], cwd=BUNDLE, env=self.env, stdin=subprocess.DEVNULL)
            return True
        if self.tmux_session is None:
            return False
        result = subprocess.run([
            "tmux", "new-window", "-d", "-P", "-F", "#{window_id}",
            "-t", self.tmux_session, "-n", name, shlex.join(command),
        ], capture_output=True, text=True)
        if result.returncode:
            report("WARN", f"tmux {name}", result.stderr.strip())
            return False
        self.windows[name] = result.stdout.strip()
        return True

    def open_windows(self):
        pane = os.environ.get("TMUX_PANE")
        if pane and shutil.which("tmux"):
            result = subprocess.run([
                "tmux", "display-message", "-p", "-t", pane, "#{session_id}",
            ], capture_output=True, text=True)
            if result.returncode == 0:
                self.tmux_session = result.stdout.strip()
        if self.tmux_session is None and (self.env.get("DISPLAY") or self.env.get("WAYLAND_DISPLAY")):
            self.desktop_terminal = shutil.which("gnome-terminal")
        if self.tmux_session is None and not self.desktop_terminal:
            report("WARN", "程序視窗", "找不到 tmux 或可用的 GNOME Terminal，改用主終端。")
            return
        check_paths = [self.log(name) for name in ("selfcheck", "relay")]
        log_paths = [self.log(name) for name in ("control", "map", "nav2", "v66", "serialize", "rviz")]
        for path in check_paths + log_paths:
            path.touch(exist_ok=True)
        self.new_window("自檢與連線", ["tail", "-n", "20", "-F", *map(str, check_paths)])
        self.keyboard_window()
        self.new_window("日誌", ["tail", "-n", "20", "-F", *map(str, log_paths)])

    def keyboard_window(self):
        if self.desktop_terminal:
            existing = self.desktop_windows.get("WASD")
            if existing is not None and existing.poll() is None:
                return True
        elif self.tmux_session is not None:
            listing = subprocess.run(
                ["tmux", "list-windows", "-t", self.tmux_session, "-F", "#{window_id}"],
                capture_output=True, text=True,
            )
            if self.windows.get("WASD") in listing.stdout.splitlines():
                return True
        else:
            return False
        return self.new_window("WASD", [
            "env", f"ROS_DOMAIN_ID={self.env['ROS_DOMAIN_ID']}",
            f"ROS_LOCALHOST_ONLY={self.env['ROS_LOCALHOST_ONLY']}",
            f"RMW_IMPLEMENTATION={self.env['RMW_IMPLEMENTATION']}",
            "bash", "-c",
            'source /opt/ros/humble/setup.bash && printf "從主選單選 2 後啟用 WASD。\n" && exec "$@"',
            "ward_keyboard", sys.executable, str(BUNDLE / "ward_control.py"), "keyboard",
        ])

    def show_keyboard(self):
        if self.desktop_terminal:
            keyboard = self.desktop_windows.get("WASD")
            if keyboard is None or keyboard.poll() is not None:
                return False
            print("WASD 已啟用。請切到 T35 WASD 終端視窗。")
            return True
        return subprocess.run(["tmux", "select-window", "-t", self.windows["WASD"]]).returncode == 0

    def close(self):
        # The launch process can exit before its ROS nodes in the same group.
        groups = {child.pid: child for child in reversed(tuple(self.children.values()))}
        for sig, timeout in ((signal.SIGINT, 3.), (signal.SIGTERM, 2.), (signal.SIGKILL, 1.)):
            for pid in tuple(groups):
                try:
                    os.killpg(pid, sig)
                except ProcessLookupError:
                    del groups[pid]
            deadline = time.monotonic() + timeout
            while groups:
                for pid, child in tuple(groups.items()):
                    child.poll()
                    try:
                        os.killpg(pid, 0)
                    except ProcessLookupError:
                        del groups[pid]
                remaining = deadline - time.monotonic()
                if not groups or remaining <= 0:
                    break
                time.sleep(min(.05, remaining))
        for window in self.windows.values():
            subprocess.run(["tmux", "kill-window", "-t", window], capture_output=True)


def run_session(args):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_path

    env = dict(os.environ, ROS_DOMAIN_ID="0", ROS_LOCALHOST_ONLY="0",
               RMW_IMPLEMENTATION="rmw_fastrtps_cpp", PYTHONUNBUFFERED="1")
    key = Path(env.get("WARD_RELAY_KEY_FILE", str(BUNDLE / "ward_relay.key"))).expanduser().resolve()
    env["WARD_RELAY_KEY_FILE"] = str(key)
    profile = args.vehicle_profile.resolve()
    run_dir = BUNDLE / "runs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    run_dir.mkdir(parents=True)
    print(f"地圖、設定與日誌將存於 {run_dir}", flush=True)
    session = Session(run_dir, env)

    class Transcript:
        def __init__(self, log):
            self.log = log
            self.console = sys.stdout

        def write(self, value):
            self.log.write(value)
            return self.console.write(value)

        def flush(self):
            self.log.flush()
            self.console.flush()

    with session.log("selfcheck").open("a", encoding="utf-8") as log, redirect_stdout(Transcript(log)):
        if not check_dependencies(BUNDLE, key, profile, not args.one_terminal):
            print("有必要項目未通過，程序尚未啟動。依 FAIL 項目補齊後重試。")
            return 1
        report("CHECK", "新車體設定")
        try:
            config = load_profile(profile)
        except (OSError, KeyError, ValueError, TypeError) as exc:
            report("FAIL", "新車體設定", str(exc))
            return 1
        report("PASS", "新車體設定", config["scene_id"])
    chosen_map, provenance = choose_map(args, config["scene_id"])
    profile_sha256 = profile_digest(config)
    manifest = {"schema_version": 1, "scene_id": config["scene_id"], "profile_sha256": profile_sha256,
                "vehicle_profile": str(profile), "map_mode": "existing" if chosen_map else "mapping",
                "loaded_map": provenance, "saved_maps": []}

    def write_manifest():
        (run_dir / "session.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding="utf-8")

    write_manifest()
    try:
        get_package_share_path("joy")
        have_joy = True
    except PackageNotFoundError:
        have_joy = False
    python = sys.executable
    common = [python, "ward_control.py"]
    nav_parameters = run_dir / "v66_nav2.yaml"
    saved = None
    map_confirmed = False

    def inspect(stage, timeout=20):
        return session.check([
            python, "t35_check.py", stage, "--ward", "--vehicle-profile", str(profile),
            "--seconds", str(timeout), *(["--require-amcl"] if chosen_map and stage != "sensors" else []),
        ])

    def select(mode):
        try:
            return session.foreground([*common, "select", mode], timeout=35)
        except subprocess.TimeoutExpired:
            report("FAIL", "控制權切換逾時", "請在 Isaac Sim 按 STOP 後查看 control.log")
            return False

    def ensure_map(need_save, force_save=False):
        nonlocal saved, map_confirmed
        if chosen_map and not map_confirmed:
            print("請先在 RViz2 用 2D Pose Estimate 設定位置與方向，再確認紅色掃描貼合牆面。")
            if input("已檢查雷達與地圖對齊？輸入 y 確認 > ").strip().lower() != "y":
                return False
        if not inspect("map"):
            session.tail("map")
            return False
        map_confirmed = True
        if not need_save or (saved and not force_save):
            return True
        name = "v66_ward_map" if not saved else datetime.now().strftime("v66_ward_map_%H%M%S_%f")
        destination = run_dir / name
        if not session.foreground([
            "ros2", "run", "nav2_map_server", "map_saver_cli", "-f", str(destination),
            "--ros-args", "-p", "use_sim_time:=true",
        ], timeout=25):
            return False
        saved = read_map(destination.with_suffix(".yaml"))
        report("PASS", "地圖已儲存", str(saved))
        graphs = session.serialize(destination)
        entry = {"yaml": str(saved), "scene_id": config["scene_id"], "profile_sha256": profile_sha256,
                 "pose_graph_status": "saved" if graphs else "failed",
                 "pose_graph_files": [path.name for path in graphs]}
        saved.with_suffix(".ward.json").write_text(json.dumps(entry, ensure_ascii=False, indent=2), encoding="utf-8")
        manifest["saved_maps"].append(entry)
        write_manifest()
        return True

    def start_navigation(mode):
        if not select("disabled") or not ensure_map(need_save=not chosen_map):
            return
        if mode == "nav2":
            session.start(mode, ["ros2", "launch", str(BUNDLE / "ward_launcher_nav2.launch.py"),
                                 f"params_file:={nav_parameters}"])
        else:
            session.start(mode, [python, "ward_v66.py", "--vehicle-profile", str(profile)])
        if not inspect("nav" if mode == "nav2" else mode, timeout=25):
            session.tail(mode)
            return
        if select(mode):
            print("可在 Isaac Sim 選取並拖曳 B，再送出導航目標。")

    def use_joystick(action):
        if not have_joy:
            report("WARN", "搖桿", "缺少 ros-humble-joy")
            return
        session.start("joystick", ["ros2", "run", "joy", "joy_node",
                                   "--ros-args", "-p", "autorepeat_rate:=20.0"])
        if action == "calibrate":
            if select("disabled"):
                session.foreground([*common, "calibrate-joy"])
        else:
            select("joy")

    try:
        if not session.foreground([python, "t35_prepare_params.py", "--vehicle-profile", str(profile),
                                   "--output", str(run_dir)]):
            return 1
        if not args.one_terminal:
            session.open_windows()
        session.start("relay", [python, "ward_relay.py"])
        session.start("control", [*common, "--vehicle-profile", str(profile)])
        if not inspect("sensors"):
            session.tail("relay", "control")
            return 1
        session.start_rviz()
        if chosen_map:
            session.start("map", [*LOCALIZATION, "use_sim_time:=true", f"map:={chosen_map}",
                                  f"params_file:={nav_parameters}"])
            print(f"舊地圖 {chosen_map}。先在 RViz2 設定初始位姿。")
        else:
            session.start("map", ["ros2", "launch", "slam_toolbox", "online_async_launch.py",
                                  "use_sim_time:=true", f"slam_params_file:={run_dir / 'v66_slam.yaml'}"])
            print("新地圖已開始。選擇控制方式並手動掃圖，再選擇導航演算法。")
        while True:
            choice = input(
                "\n[1] Isaac 面板  [2] WASD  [3] 搖桿  [C] 校正搖桿  [0] 停車\n"
                "[A] 放下機器手臂\n"
                "[4] Nav2 Smac 2D + RPP  [5] 自訂 V66 2.4 快速規劃（Hybrid A* / RPP）\n"
                "[M] 驗收／存圖  [L] 日誌\n"
                "[R] 重開 RViz2  [RS] 軟體渲染重開 RViz2  [Q] 結束 > "
            ).strip().lower()
            try:
                if choice == "q":
                    return 0
                if choice == "l":
                    session.tail("selfcheck", "relay", "control", "map", "nav2", "v66", "serialize", "rviz", "joystick")
                elif choice in {"r", "rs"}:
                    session.start_rviz(software=choice == "rs")
                elif choice == "0":
                    select("disabled")
                elif choice == "a":
                    if select("disabled"):
                        pose = json.dumps({
                            "name": ["arm_joint1_R", "arm_joint2_R", "arm_joint1_L", "arm_joint2_L"],
                            "position": [1.5708, 1.5708, 1.5708, 1.5708],
                        })
                        try:
                            ok = session.foreground([
                                "ros2", "topic", "pub", "--once", "-w", "1",
                                "/upper/joint_command", "sensor_msgs/msg/JointState", pose,
                            ], timeout=10)
                        except subprocess.TimeoutExpired:
                            report("FAIL", "放下機器手臂", "發布逾時。請確認 /upper/joint_command 有訂閱者。")
                        else:
                            if ok:
                                report("PASS", "手臂姿態已發布", "/upper/joint_command")
                            else:
                                report("FAIL", "放下機器手臂", "ROS 2 發布失敗，請查看終端訊息。")
                elif choice == "1":
                    select("panel")
                elif choice == "2":
                    window = session.keyboard_window()
                    if select("keyboard"):
                        if window:
                            if not session.show_keyboard():
                                select("disabled")
                        else:
                            try:
                                session.foreground([*common, "keyboard"])
                            finally:
                                select("disabled")
                elif choice in {"3", "c"}:
                    use_joystick("calibrate" if choice == "c" else "drive")
                elif choice == "m":
                    if select("disabled"):
                        ensure_map(need_save=not chosen_map, force_save=True)
                elif choice in {"4", "5"}:
                    start_navigation("nav2" if choice == "4" else "v66")
            except (OSError, ValueError, subprocess.TimeoutExpired) as exc:
                report("FAIL", "選單操作", str(exc))
    finally:
        try:
            control = session.children.get("control")
            if control is not None and control.poll() is None:
                select("disabled")
        finally:
            session.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--one-terminal", action="store_true", help="不用 tmux")
    options = parser.add_mutually_exclusive_group()
    options.add_argument("--new-map", action="store_true", help="直接啟動新建圖")
    options.add_argument("--map", type=Path, help="指定既有地圖的 YAML")
    parser.add_argument("--vehicle-profile", type=Path, default=BUNDLE / "ward_vehicle_profile.json")
    parser.add_argument("--humble-env", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--inside-tmux", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    if not sys.platform.startswith("linux"):
        print("請在 T35（Ubuntu／ROS 2 Humble）執行。", file=sys.stderr)
        return 2
    try:
        if not args.humble_env:
            setup = Path("/opt/ros/humble/setup.bash")
            report("CHECK", "ROS 2 Humble setup", str(setup))
            if not setup.is_file():
                report("FAIL", "ROS 2 Humble setup", str(setup))
                return 1
            report("PASS", "ROS 2 Humble setup", str(setup))
            os.execvp("bash", [
                "bash", "-c", 'source /opt/ros/humble/setup.bash && exec "$@"',
                "t35_start", sys.executable, str(BUNDLE / "t35_start.py"),
                *sys.argv[1:], "--humble-env",
            ])
        if not args.one_terminal and not args.inside_tmux and sys.stdin.isatty() and shutil.which("tmux"):
            preserved = {
                key: os.environ[key] for key in (
                    "DISPLAY", "WAYLAND_DISPLAY", "XAUTHORITY", "ROS_DOMAIN_ID",
                    "WARD_A6000_HOST", "WARD_RELAY_PORT", "WARD_RELAY_KEY_FILE",
                ) if key in os.environ
            }
            flags = [arg for arg in sys.argv[1:] if arg != "--humble-env"]
            invocation = shlex.join([
                "env", *(f"{key}={value}" for key, value in preserved.items()),
                sys.executable, str(BUNDLE / "t35_start.py"), *flags, "--inside-tmux",
            ])
            name = f"t35-ward-{os.getpid()}"
            nested = bool(os.environ.get("TMUX"))
            code = subprocess.run([
                "tmux", "new-session", *(["-d"] if nested else []),
                "-c", os.getcwd(), "-s", name, "-n", "主選單", invocation,
            ]).returncode
            if not code and nested:
                code = subprocess.run(["tmux", "switch-client", "-t", name]).returncode
            return code
        import fcntl
        runtime = Path(os.environ.get("XDG_RUNTIME_DIR", f"/tmp/t35-ward-{os.getuid()}"))
        runtime.mkdir(mode=0o700, exist_ok=True)
        with (runtime / "t35-ward.lock").open("w") as lock:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            signal.signal(signal.SIGHUP, lambda *_: sys.exit(129))
            signal.signal(signal.SIGTERM, lambda *_: sys.exit(143))
            return run_session(args)
    except BlockingIOError:
        report("FAIL", "T35 單一工作階段", "另一個 t35_start.py 還在執行")
        return 1
    except (OSError, ValueError, KeyError, ImportError, subprocess.TimeoutExpired) as exc:
        report("FAIL", "T35 啟動", str(exc))
        return 1
    except (KeyboardInterrupt, EOFError):
        return 130


if __name__ == "__main__":
    raise SystemExit(main())
