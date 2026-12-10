"""Run on T35 after sourcing ROS 2 Humble. No velocity publishing."""

import argparse
import math
import time

import rclpy
from pathlib import Path

from ward_launcher_checks import load_profile, ward_check

from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def yaw(q):
    return math.atan2(2 * (q.w*q.z + q.x*q.y), 1 - 2 * (q.y*q.y + q.z*q.z))


def navigator(node):
    return ActionClient(node, NavigateToPose, "/navigate_to_pose")


def check(node, tf, duration, stage):
    samples = {"/clock": [], "/scan": [], "/odom": [], "/map": []}

    def record(topic):
        def receive(msg):
            samples[topic].append(msg)
            del samples[topic][200:]
        return receive

    for topic, cls in (("/clock", Clock), ("/scan", LaserScan), ("/odom", Odometry)):
        node.create_subscription(cls, topic, record(topic), qos_profile_sensor_data)
    if stage != "sensors":
        map_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "/map", record("/map"), map_qos)
    action = navigator(node) if stage == "nav" else None

    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.1)

    failed = []

    def report(name, ok, detail=""):
        print(f"{'PASS' if ok else 'FAIL'} {name} {detail}")
        if not ok:
            failed.append(name)

    clocks, scans, odoms = (samples[name] for name in ("/clock", "/scan", "/odom"))
    advanced = len(clocks) > 1 and seconds(clocks[-1].clock) > seconds(clocks[0].clock)
    report("/clock", advanced, f"samples={len(clocks)}")
    if scans:
        scan = scans[-1]
        valid = sum(math.isfinite(r) and scan.range_min <= r <= scan.range_max for r in scan.ranges)
        step = math.degrees(scan.angle_increment)
        report("/scan", len(scans) > 1 and scan.header.frame_id == "laser"
               and len(scan.ranges) == 720 and abs(step - .5) < .001 and valid > 0,
               f"frame={scan.header.frame_id} beams={len(scan.ranges)} step={step:.3f}deg valid={valid}")
    else:
        report("/scan", False, "no message")
    if odoms:
        odom = odoms[-1]
        good_frame = odom.header.frame_id == "odom" and odom.child_frame_id == "base_link"
        report("/odom", len(odoms) > 1 and good_frame,
               f"{odom.header.frame_id} -> {odom.child_frame_id} samples={len(odoms)}")
    else:
        report("/odom", False, "no message")
    if clocks and scans and odoms:
        now = seconds(clocks[-1].clock)
        scan_age = now - seconds(scans[-1].header.stamp)
        odom_age = now - seconds(odoms[-1].header.stamp)
        report("shared simulation clock", abs(scan_age) < .5 and abs(odom_age) < .5,
               f"clock-scan={scan_age:+.3f}s clock-odom={odom_age:+.3f}s")

    report("static TF base_link -> laser", tf.can_transform("base_link", "laser", Time()))
    if scans:
        usable = any(tf.can_transform("odom", "laser", Time.from_msg(s.header.stamp))
                     for s in scans[-10:])
        report("TF odom -> laser at a scan stamp", usable)
    else:
        report("TF odom -> laser at a scan stamp", False)
    if stage != "sensors":
        maps = samples["/map"]
        report("/map", bool(maps and maps[-1].header.frame_id == "map"
                            and any(cell >= 0 for cell in maps[-1].data)))
        report("TF map -> base_link", tf.can_transform("map", "base_link", Time()))
    if action is not None:
        report("/navigate_to_pose", action.server_is_ready())
        writers = {ep.node_name for ep in node.get_publishers_info_by_topic('/cmd_vel')}
        report("/cmd_vel endpoints", "velocity_smoother" in writers
               and writers <= {"velocity_smoother", "behavior_server"}
               and any(ep.node_name == "v66_nav2_t35"
                       for ep in node.get_subscriptions_info_by_topic("/cmd_vel")),
               f"publishers={sorted(writers)}")
    return bool(failed)


def goal_bridge(node, tf):
    client = navigator(node)
    active = False
    request = None
    preview = node.create_publisher(PoseStamped, "/v66/goal_map", 10)

    def result_ready(future, target):
        nonlocal active
        active = False
        status = future.result().status
        print(f"[NAV2 RESULT] status={status} (4=succeeded, 5=canceled, 6=aborted)", flush=True)
        try:
            actual = tf.lookup_transform("map", "base_link", Time()).transform
            error = math.hypot(actual.translation.x-target.pose.position.x,
                               actual.translation.y-target.pose.position.y)
            angle = yaw(actual.rotation) - yaw(target.pose.orientation)
            deg = abs(math.degrees(math.atan2(math.sin(angle), math.cos(angle))))
            print(f"[MAP ESTIMATE] XY error={error:.3f} m, yaw error={deg:.1f} deg", flush=True)
        except TransformException as exc:
            print(f"[MAP ESTIMATE] TF unavailable: {exc}", flush=True)

    def response(future, target):
        nonlocal active
        handle = future.result()
        if not handle.accepted:
            active = False
            print("[NAV2 GOAL] Rejected", flush=True)
            return
        print("[NAV2 GOAL] Accepted", flush=True)
        handle.get_result_async().add_done_callback(lambda f: result_ready(f, target))

    def receive(msg):
        nonlocal request
        if active:
            print("[NAV2 GOAL] Current task is still active. Finish or cancel it first.", flush=True)
        else:
            request = (msg, time.monotonic())

    def submit():
        nonlocal request, active
        if request is None:
            return
        msg, received = request
        age = node.get_clock().now().nanoseconds * 1e-9 - seconds(msg.header.stamp)
        if (time.monotonic() - received > 4. or msg.header.frame_id != "odom"
                or age > 2.):
            request = None
            print("[NAV2 GOAL] Stale B or unavailable TF/action. Check time, then send B again.", flush=True)
            return
        if age < -.3 or not client.server_is_ready():
            return
        try:
            transform = tf.lookup_transform("map", "odom", Time.from_msg(msg.header.stamp)).transform
        except TransformException:
            return
        a = yaw(transform.rotation)
        x, y = msg.pose.position.x, msg.pose.position.y
        angle = a + yaw(msg.pose.orientation)
        target = PoseStamped()
        target.header.frame_id = "map"
        target.header.stamp = node.get_clock().now().to_msg()
        target.pose.position.x = transform.translation.x + math.cos(a)*x - math.sin(a)*y
        target.pose.position.y = transform.translation.y + math.sin(a)*x + math.cos(a)*y
        target.pose.orientation.z = math.sin(angle/2)
        target.pose.orientation.w = math.cos(angle/2)
        preview.publish(target)
        goal = NavigateToPose.Goal()
        goal.pose = target
        request = None
        active = True
        print(f"[NAV2 GOAL] map XY=({target.pose.position.x:.3f}, {target.pose.position.y:.3f}) "
              f"yaw={math.degrees(angle):.1f} deg", flush=True)
        client.send_goal_async(goal).add_done_callback(lambda f: response(f, target))

    from rclpy.clock import Clock as RclClock, ClockType

    node.create_subscription(PoseStamped, "/v66/goal_odom", receive, 10)
    node.create_timer(.10, submit, clock=RclClock(clock_type=ClockType.STEADY_TIME))
    print("[NAV2 GOAL] Waiting for Isaac Sim B", flush=True)
    rclpy.spin(node)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("sensors", "map", "nav", "v66", "goals"))
    parser.add_argument("--seconds", type=float, default=15.)
    parser.add_argument("--ward", action="store_true")
    parser.add_argument("--vehicle-profile", type=Path)
    parser.add_argument("--require-amcl", action="store_true")
    args = parser.parse_args()
    if args.ward and args.vehicle_profile is None:
        parser.error("--ward requires --vehicle-profile")
    if args.stage == "v66" and not args.ward:
        parser.error("v66 requires --ward")
    if args.ward and args.stage == "goals":
        parser.error("The ward goal router runs inside ward_control.py")
    profile = load_profile(args.vehicle_profile) if args.ward else None
    rclpy.init(args=[])
    node = Node("v66_t35_" + args.stage, parameter_overrides=[Parameter("use_sim_time", value=True)])
    tf = Buffer(node=node)
    listener = TransformListener(tf, node)
    try:
        if args.stage == "goals":
            goal_bridge(node, tf)
            return 0
        if args.ward:
            return int(ward_check(node, tf, profile, args.stage, args.seconds, args.require_amcl))
        return int(check(node, tf, args.seconds, args.stage))
    except KeyboardInterrupt:
        return 130
    finally:
        listener.unregister()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
