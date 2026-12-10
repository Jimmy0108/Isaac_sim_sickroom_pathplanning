"""Streaming T35 dependency and remote ROS 2 contract checks."""

from collections import deque
from dataclasses import dataclass
import importlib.util
import json
import math
import os
from pathlib import Path
import shutil
import time

from ward_isaac_audit import load_profile, profile_digest


def report(state, name, detail=""):
    print(f"{state:5} {name}{' | ' + detail if detail else ''}", flush=True)


def check_dependencies(bundle, key_path, profile_path, pane_mode):
    from ament_index_python.packages import PackageNotFoundError, get_package_share_path

    required = []
    checks = [
        ("T35 ROS 2 Humble", True, lambda: (
            os.environ.get("ROS_DISTRO") == "humble", "Ubuntu 22.04 / Humble")),
        ("ros2 executable", True, lambda: (bool(shutil.which("ros2")), "")),
        ("relay authentication key", True, lambda: (key_path.is_file(), str(key_path))),
        ("scene vehicle profile", True, lambda: (profile_path.is_file(), str(profile_path))),
    ]
    for module in ("rclpy", "yaml", "numpy", "scipy", "geometry_msgs", "nav_msgs",
                   "sensor_msgs", "rosgraph_msgs", "std_msgs", "tf2_ros", "nav2_msgs",
                   "action_msgs", "std_srvs", "slam_toolbox"):
        checks.append((f"Python {module}", True,
                       lambda module=module: (importlib.util.find_spec(module) is not None, "")))
    for package in ("rmw_fastrtps_cpp", "slam_toolbox", "nav2_bringup", "nav2_common",
                    "nav2_map_server", "nav2_amcl", "nav2_controller", "nav2_smoother",
                    "nav2_planner", "nav2_behaviors", "nav2_bt_navigator", "nav2_waypoint_follower",
                    "nav2_velocity_smoother", "nav2_lifecycle_manager", "nav2_smac_planner",
                    "nav2_regulated_pure_pursuit_controller", "rviz2", "joy"):
        def find(package=package):
            try:
                return True, str(get_package_share_path(package))
            except PackageNotFoundError:
                return False, "套件未安裝"
        checks.append((f"ROS package {package}", package != "joy", find))
    if pane_mode:
        def terminal_windows():
            if shutil.which("tmux"):
                return True, "tmux"
            if (os.environ.get("DISPLAY") or os.environ.get("WAYLAND_DISPLAY")) and shutil.which("gnome-terminal"):
                return True, "GNOME Terminal"
            return False, "單終端"
        checks.append(("程序視窗", False, terminal_windows))
    for filename in ("ward_relay.py", "ward_control.py", "ward_v66.py", "t35_check.py",
                     "t35_prepare_params.py", "ward_isaac_audit.py", "ward_launcher_nav2.launch.py", "v66.rviz"):
        checks.append((filename, True, lambda filename=filename: ((bundle / filename).is_file(), "")))
    for name, mandatory, run in checks:
        report("CHECK", name)
        try:
            ok, detail = run()
        except (OSError, ImportError, ValueError) as exc:
            ok, detail = False, str(exc)
        report("PASS" if ok else "FAIL" if mandatory else "WARN", name, detail)
        if not ok and mandatory:
            required.append(name)
    return not required


@dataclass
class Sample:
    message: object
    received: float
    prior_stamp: float | None
    latest_stamp: float | None


def ward_check(node, tf, profile, stage, timeout, require_amcl=False):
    import rclpy
    from geometry_msgs.msg import PoseWithCovarianceStamped
    from nav2_msgs.action import NavigateToPose
    from nav_msgs.msg import OccupancyGrid, Odometry
    from rclpy.action import ActionClient
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.time import Time
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import JointState, LaserScan
    from std_msgs.msg import String

    profile_hash = profile_digest(profile)
    latest = {}
    scans = deque(maxlen=8)
    static_map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

    def stamp(message):
        value = getattr(getattr(message, "header", None), "stamp", None)
        value = message.clock if hasattr(message, "clock") else value
        return None if value is None else value.sec + 1e-9 * value.nanosec

    def watch(topic, cls, qos):
        def receive(message):
            prior = latest.get(topic)
            latest[topic] = Sample(message, time.monotonic(),
                                   prior.latest_stamp if prior else None, stamp(message))
            if topic == "/scan":
                scans.append(latest[topic])
        node.create_subscription(cls, topic, receive, qos)

    for cls, topic, qos in (
        (String, "/ward/link/status", 10),
        (String, "/ward/drive/status", 10),
        (Clock, "/clock", qos_profile_sensor_data),
        (LaserScan, "/scan", qos_profile_sensor_data),
        (JointState, "/joint_states", qos_profile_sensor_data),
        (Odometry, "/odom", qos_profile_sensor_data),
        (Odometry, "/ward/truth", qos_profile_sensor_data),
    ):
        watch(topic, cls, qos)
    if stage in {"map", "nav", "v66"}:
        watch("/map", OccupancyGrid, static_map_qos)
    if require_amcl:
        watch("/amcl_pose", PoseWithCovarianceStamped, static_map_qos)
    if stage == "v66":
        watch("/ward/navigation/v66/status", String, 10)
    action = ActionClient(node, NavigateToPose, "/navigate_to_pose") if stage == "nav" else None

    def sample(topic, fresh=True):
        value = latest.get(topic)
        return value if value and (not fresh or time.monotonic() - value.received < 3.) else None

    def payload(topic):
        value = sample(topic)
        if value is not None:
            try:
                data = json.loads(value.message.data)
            except (ValueError, TypeError):
                return {}
            return data if isinstance(data, dict) else {}
        return {}

    def moving_timestamp(topic, validate):
        message = sample(topic)
        if message is None:
            return False, "等待新訊息"
        if node.count_publishers(topic) != 1:
            return False, f"需要一個發布者，發現 {node.count_publishers(topic)} 個"
        if message.prior_stamp is None or message.latest_stamp <= message.prior_stamp:
            return False, "時間戳尚未推進"
        return validate(message.message)

    def check_link():
        link = payload("/ward/link/status")
        if not link.get("connected"):
            return False, "等待 A6000 雙向回報"
        scene = link.get("scene_id")
        if scene != profile["scene_id"]:
            return False, f"遠端場景 {scene}，本機 {profile['scene_id']}"
        if link.get("profile_sha256") != profile_hash:
            return False, "A6000 與 T35 車體設定指紋不同"
        if not link.get("playing") or not link.get("sensor_ready"):
            return False, str(link.get("fault") or "等待 Isaac Sim Play 與感測器")
        fault = link.get("fault")
        if fault == "operator STOP" and link.get("mode") == "disabled":
            return True, f"{scene}（操作員已停車）"
        return not fault, str(fault or scene)

    def check_scan(msg):
        valid = sum(math.isfinite(x) and msg.range_min <= x <= msg.range_max for x in msg.ranges)
        return (
            msg.header.frame_id == profile["lidar_frame"] and len(msg.ranges) == profile["scan_beams"]
            and math.isfinite(msg.angle_increment) and abs(msg.angle_increment) > 0.
            and math.isfinite(msg.range_min) and math.isfinite(msg.range_max)
            and msg.range_min <= msg.range_max and valid > 0,
            f"frame={msg.header.frame_id} beams={len(msg.ranges)} angle={math.degrees(msg.angle_increment):.3f}° finite={valid}",
        )

    def check_joints(msg):
        names = {name: pos for name, pos in zip(msg.name, msg.position)}
        wheels = [profile["left_joint"], profile["right_joint"]]
        return all(name in names and math.isfinite(names[name]) for name in wheels), ", ".join(wheels)

    def check_odom(msg):
        fields = (msg.pose.pose.position.x, msg.pose.pose.position.y, msg.twist.twist.linear.x,
                  msg.twist.twist.angular.z)
        return (msg.header.frame_id == "odom" and msg.child_frame_id == "base_link"
                and all(map(math.isfinite, fields))), f"{msg.header.frame_id} → {msg.child_frame_id}"

    def scan_tf(frame):
        lidar = profile["lidar_frame"]
        detail = ""
        for laser in reversed(scans):
            if time.monotonic() - laser.received >= 3.:
                break
            stamp = Time.from_msg(laser.message.header.stamp)
            available, reason = tf.can_transform(frame, lidar, stamp, return_debug_tuple=True)
            if available:
                return True, f"{frame} ← {lidar} @ {laser.latest_stamp:.3f} sim s"
            if not detail:
                detail = f" @ {laser.latest_stamp:.3f} sim s | {reason}"
        return False, f"等待 TF {frame} ← {lidar}（依掃描時間）{detail}"

    def clock_alignment():
        values = [sample(topic) for topic in ("/clock", "/scan", "/odom")]
        if not all(values):
            return False, "等待共同模擬時間"
        clock, scan, odom = values
        scan_age = clock.latest_stamp - scan.latest_stamp
        odom_age = clock.latest_stamp - odom.latest_stamp
        return abs(scan_age) < .5 and abs(odom_age) < .5, f"scan Δ={scan_age:+.3f}s odom Δ={odom_age:+.3f}s"

    def drive_ready():
        drive = payload("/ward/drive/status")
        link = payload("/ward/link/status")
        same_state = (drive.get("mode") == link.get("mode") == "disabled"
                      and drive.get("phase") == "disabled" and drive.get("profile_match"))
        return bool(same_state and link.get("stationary") and link.get("zero_ack")), (
            f"mode={link.get('mode')} stationary={link.get('stationary')} zero_ack={link.get('zero_ack')}")

    tests = {
        "A6000 雙向連線與場景": check_link,
        "/clock": lambda: moving_timestamp("/clock", lambda msg: (True, "模擬時鐘推進")),
        "/scan": lambda: moving_timestamp("/scan", check_scan),
        "/joint_states": lambda: moving_timestamp("/joint_states", check_joints),
        "/odom": lambda: moving_timestamp("/odom", check_odom),
        "/ward/truth": lambda: moving_timestamp(
            "/ward/truth", lambda msg: (bool(msg.header.frame_id), "PhysX 模擬參考值")),
        "共同模擬時鐘": clock_alignment,
        "TF base_link → 雷達": lambda: (
            tf.can_transform("base_link", profile["lidar_frame"], Time()), profile["lidar_frame"]),
        "TF 掃描時間點 odom → 雷達": lambda: scan_tf("odom"),
    }
    if stage == "sensors":
        tests["零速指令與遠端停穩"] = drive_ready
    if stage in {"map", "nav", "v66"}:
        def check_map():
            value = sample("/map", fresh=False)
            if value is None:
                return False, "等待地圖"
            count = node.count_publishers("/map")
            if count != 1:
                return False, f"需要一個地圖發布者，發現 {count} 個"
            msg = value.message
            valid = (msg.header.frame_id == "map" and len(msg.data) == msg.info.width * msg.info.height
                     and 0 in msg.data and any(cell > 50 for cell in msg.data))
            return valid, f"{msg.info.width} × {msg.info.height} @ {msg.info.resolution:.3f} m"
        tests["/map"] = check_map
        tests["TF 掃描時間點 map → 雷達"] = lambda: scan_tf("map")
    if require_amcl:
        def amcl_ready():
            value = sample("/amcl_pose", fresh=False)
            if value is None:
                return False, "等待 RViz2 的 2D Pose Estimate 與雷達匹配"
            msg = value.message
            x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
            return msg.header.frame_id == "map" and math.isfinite(x) and math.isfinite(y), (
                f"AMCL x={x:.3f} m y={y:.3f} m")
        tests["AMCL 初始定位"] = amcl_ready
    if action is not None:
        tests["/navigate_to_pose"] = lambda: (action.server_is_ready(), "Nav2")
        tests["導航速度來源"] = lambda: (
            node.count_publishers("/ward/cmd_vel/nav2") > 0, "/ward/cmd_vel/nav2")
    if stage == "v66":
        tests["V66 後端"] = lambda: (bool(payload("/ward/navigation/v66/status")), "global + local")

    pending = dict(tests)
    details = {}
    for name in pending:
        report("CHECK", name)
    deadline = time.monotonic() + timeout
    while pending and rclpy.ok() and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.05)
        for name, test in tuple(pending.items()):
            passed, details[name] = test()
            if passed:
                report("PASS", name, details[name])
                del pending[name]
    for name in pending:
        report("FAIL", name, details.get(name, "等待逾時"))
    return bool(pending)
