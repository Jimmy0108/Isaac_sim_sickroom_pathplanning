"""T35 ROS 2 runtime adapter for V66 2.4 fast planning."""

import argparse
from collections import deque
from dataclasses import asdict
import json
import math
import multiprocessing
import string
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rclpy.clock import Clock as RclClock, ClockType
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Empty, String
from tf2_ros import Buffer, TransformException, TransformListener

from ward_v66_core import (
    BASELINE, MapSnapshot, RPP, load_profile, plan_worker, project_scan,
    rotation_sweep_clear, verify_baseline, wrap, xy_yaw,
)


NAV = "/ward/navigation/v66"
WALL_FRESHNESS_S = 1.5
NANO = 10**9


def stamp_ns(stamp):
    return int(stamp.sec) * NANO + int(stamp.nanosec)


def set_pose(msg, pose):
    msg.position.x = float(pose[0])
    msg.position.y = float(pose[1])
    msg.orientation.z = math.sin(float(pose[2]) / 2.)
    msg.orientation.w = math.cos(float(pose[2]) / 2.)


class V66Navigation(Node):
    def __init__(self, profile):
        verify_baseline()
        self.vehicle, self.config, self.rpp_params, self.defaults = load_profile(profile)
        super().__init__("ward_v66_navigation",
                         parameter_overrides=[Parameter("use_sim_time", value=True)])
        self.tf = Buffer(node=self)
        self.tf_listener = TransformListener(self.tf, self)
        self.rpp = RPP(self.rpp_params)
        self.map = None
        self.clock_ns = 0
        self.clock_advance_at = -math.inf
        self.link = {}
        self.link_at = -math.inf
        self.odoms = deque(maxlen=32)
        self.scans = deque(maxlen=18)
        self.clouds = deque(maxlen=16)
        self.goal = None
        self.goal_stamp_ns = 0
        self.goal_epoch = None
        self.state = "IDLE"
        self.job = None
        self.replans = 0
        self.plan_snapshot = None
        self.grid = None
        self.last_update_ns = None
        self.last_cmd = (0., 0.)
        self.final_rotation = False
        self.ctx = multiprocessing.get_context("spawn")

        self.cmd_writer = self.create_publisher(Twist, "/ward/cmd_vel/v66", 1)
        self.status_writer = self.create_publisher(String, NAV + "/status", 10)
        self.plan_writer = self.create_publisher(Path, NAV + "/plan", 1)
        self.local_writer = self.create_publisher(Path, NAV + "/local_path", 1)
        self.last_local_preview_ns = 0
        self.create_subscription(OccupancyGrid, "/map", self.on_map,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_subscription(Odometry, "/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(LaserScan, "/scan", self.on_scan, qos_profile_sensor_data)
        self.create_subscription(Clock, "/clock", self.on_clock, qos_profile_sensor_data)
        self.create_subscription(String, "/ward/link/status", self.on_link, 10)
        self.create_subscription(PoseStamped, NAV + "/goal", self.on_goal, 10)
        self.create_subscription(Empty, NAV + "/cancel", self.on_cancel, 10)
        self.create_timer(.05, self.tick, clock=RclClock(clock_type=ClockType.STEADY_TIME))
        self.status("IDLE", "V66 baseline verified",
                    planner=asdict(self.config), rpp=self.rpp_params)
        self.create_timer(1., self.publish_status, clock=RclClock(clock_type=ClockType.STEADY_TIME))

    def status(self, state, detail, **fields):
        self.state = state
        self.status_line = json.dumps(
            dict(state=state, detail=detail, goal_stamp_ns=self.goal_stamp_ns,
                 baseline=BASELINE, scene_id=self.vehicle["scene_id"], **fields),
            ensure_ascii=False, allow_nan=False,
        )
        self.publish_status()
        self.get_logger().info(self.status_line)

    def publish_status(self):
        self.status_writer.publish(String(data=self.status_line))

    def publish_command(self, v=0., w=0.):
        self.last_cmd = float(v), float(w)
        msg = Twist()
        msg.linear.x, msg.angular.z = self.last_cmd
        self.cmd_writer.publish(msg)

    def on_map(self, msg):
        if msg.header.frame_id != "map":
            return
        try:
            snapshot = MapSnapshot.from_message(msg)
        except ValueError as exc:
            self.get_logger().warning(f"Invalid /map: {exc}")
            return
        if self.goal is not None and self.map is not None and (
                self.map.resolution != snapshot.resolution
                or not np.allclose(self.map.origin, snapshot.origin)
                or self.map.occupied.shape != snapshot.occupied.shape):
            self.finish("FAILED", "Map geometry changed during navigation")
        self.map = snapshot

    def on_odom(self, msg):
        if msg.header.frame_id == "odom" and msg.child_frame_id == "base_link":
            self.odoms.append((stamp_ns(msg.header.stamp), time.monotonic(), msg))

    def on_scan(self, msg):
        if msg.header.frame_id == self.vehicle["lidar_frame"]:
            self.scans.append((stamp_ns(msg.header.stamp), time.monotonic(), msg))

    def on_clock(self, msg):
        current = stamp_ns(msg.clock)
        if current == self.clock_ns:
            return
        if current < self.clock_ns:
            self.odoms.clear()
            self.scans.clear()
            self.clouds.clear()
            if self.goal is not None:
                self.finish("FAILED", "Isaac simulation clock reset")
        self.clock_ns, self.clock_advance_at = current, time.monotonic()

    def on_link(self, msg):
        try:
            status = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if not isinstance(status, dict) or status.get("scene_id") != self.vehicle["scene_id"]:
            self.link = {}
            self.link_at = -math.inf
            return
        self.link = status
        self.link_at = time.monotonic()

    def link_ready(self, now):
        epoch = self.link.get("epoch")
        return (now - self.link_at <= WALL_FRESHNESS_S and self.link.get("mode") == "v66"
                and self.link.get("connected") is True and not self.link.get("fault")
                and isinstance(epoch, str) and len(epoch) == 32
                and all(char in string.hexdigits for char in epoch))

    def stopped(self, v, w):
        return (self.link.get("stationary") is True and self.link.get("zero_ack") is True
                and abs(v) <= .03 and abs(w) <= .04)

    def pose_at(self, frame, stamp):
        t = self.tf.lookup_transform("map", frame, Time.from_msg(stamp)).transform
        return xy_yaw(t.translation, t.rotation)

    def sync_scans(self, now):
        while self.scans:
            sample, received, scan = self.scans[0]
            if now - received > WALL_FRESHNESS_S or self.clock_ns - sample > .8 * NANO:
                self.scans.popleft()
                continue
            if sample <= 0:
                self.scans.popleft()
                continue
            try:
                transform = self.pose_at(scan.header.frame_id, scan.header.stamp)
            except TransformException:
                break
            self.scans.popleft()
            points = project_scan(scan, transform)
            if len(points) >= 25:
                self.clouds.append((sample, received, points))
        while self.clouds and (
                now - self.clouds[0][1] > WALL_FRESHNESS_S
                or self.clock_ns - self.clouds[0][0] > .75 * NANO):
            self.clouds.popleft()

    def observations(self, now):
        if now - self.clock_advance_at > WALL_FRESHNESS_S or self.map is None:
            raise ValueError("Simulation clock stalled or map unavailable")
        self.sync_scans(now)
        if not self.clouds:
            raise ValueError("No fresh LaserScan with map TF and at least 25 valid returns")
        for stamp, received, odom in reversed(self.odoms):
            if not (0 < stamp and -.05 * NANO <= self.clock_ns - stamp <= .8 * NANO
                    and now - received <= WALL_FRESHNESS_S):
                continue
            try:
                pose = self.pose_at("base_link", odom.header.stamp)
            except TransformException:
                continue
            v, w = odom.twist.twist.linear.x, odom.twist.twist.angular.z
            if math.isfinite(v) and math.isfinite(w):
                return stamp, pose, v, w, np.concatenate([sample[2] for sample in self.clouds])
        raise ValueError("No recent odometry sample with timestamp-matched map TF")

    def on_goal(self, msg):
        if self.goal is not None:
            return  # The arbiter cancels and waits for standstill before replacing a goal.
        self.goal_stamp_ns = stamp_ns(msg.header.stamp)
        now = time.monotonic()
        try:
            if msg.header.frame_id != "map" or not self.link_ready(now):
                raise ValueError("Expected a map goal with an authenticated V66 motion lease")
            if not (0 < self.goal_stamp_ns
                    and -.2 * NANO <= self.clock_ns - self.goal_stamp_ns <= 2. * NANO):
                raise ValueError("Goal timestamp is stale or not in simulation time")
            _, _, v, w, _ = self.observations(now)
            if not self.stopped(v, w):
                raise ValueError("New goals require acknowledged stationary vehicle")
            pose = xy_yaw(msg.pose.position, msg.pose.orientation)
        except (ValueError, TransformException) as exc:
            self.finish("FAILED", str(exc))
            return
        self.goal, self.goal_epoch = pose, self.link["epoch"]
        self.replans = 0
        self.final_rotation = False
        self.status("PLANNING", "Waiting for confirmed stop before computing the global path")
        self.wait_since_ns = self.clock_ns

    def on_cancel(self, _msg):
        if self.goal is not None:
            self.finish("CANCELED", "Goal canceled by T35")

    def close_plan(self):
        if self.job is not None:
            process, channel, _ = self.job
            self.job = None
            channel.close()
            if process.is_alive():
                process.terminate()
            process.join(timeout=.15)
            if process.is_alive():
                process.kill()
                process.join(timeout=.15)
            if not process.is_alive():
                process.close()

    def finish(self, state, detail, **fields):
        self.publish_command()
        self.close_plan()
        self.goal = self.goal_epoch = self.grid = None
        self.publish_path(())
        self.publish_path((), publisher=self.local_writer)
        self.status(state, detail, **fields)

    def publish_path(self, poses, *, publisher=None):
        msg = Path()
        msg.header.frame_id = "map"
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(self.clock_ns, NANO)
        for pose in poses:
            point = PoseStamped()
            point.header = msg.header
            set_pose(point.pose, pose)
            msg.poses.append(point)
        (self.plan_writer if publisher is None else publisher).publish(msg)

    def replan(self, reason):
        self.publish_command()
        self.publish_path((), publisher=self.local_writer)
        self.replans += 1
        if self.replans > 3:
            self.finish("FAILED", f"Blocked after three replans: {reason}")
            return
        self.wait_since_ns = self.clock_ns
        self.final_rotation = False
        self.status("PLANNING", f"Replan {self.replans}: {reason}")

    def planning_step(self, now, stamp, pose, v, w, points):
        self.publish_command()
        if self.job is None:
            if not self.stopped(v, w):
                if self.clock_ns - self.wait_since_ns > 8 * NANO:
                    self.finish("FAILED", "Standstill was not confirmed before planning")
                return
            self.plan_snapshot = self.map
            self.plan_start = pose
            receive, send = self.ctx.Pipe(duplex=False)
            process = self.ctx.Process(target=plan_worker,
                args=(send, self.plan_snapshot, self.config, points, pose, self.goal), daemon=True)
            try:
                process.start()
            except OSError:
                receive.close()
                raise
            finally:
                send.close()
            self.job = (process, receive, now)
            return
        process, channel, began = self.job
        if not channel.poll():
            if not process.is_alive() or now - began > self.config.timeout_seconds + self.config.optimizer_seconds + 5.:
                self.finish("FAILED", "Planning worker exited or exceeded its total budget")
            return
        try:
            ok, output = channel.recv()
        except (EOFError, OSError) as exc:
            self.finish("FAILED", f"Planning worker returned no result: {exc}")
            return
        self.close_plan()
        if not ok:
            self.finish("FAILED", str(output))
            return
        if (np.linalg.norm(pose[:2] - self.plan_start[:2]) > .08
                or abs(wrap(pose[2] - self.plan_start[2])) > math.radians(5.)):
            self.finish("FAILED", "Start pose changed during planning")
            return
        self.grid, samples, stats = output
        end = len(samples)
        while end > 1 and abs(samples[end - 1][1]) < 1e-8:
            end -= 1
        # Preserve original V66 behavior: verify stopped position before final yaw.
        self.rpp.set_path(samples[:end], finish_with_spin=False)
        self.publish_path(self.plan_snapshot.to_map(sample[0]) for sample in samples)
        self.last_update_ns = stamp
        self.progress_pose, self.progress_stamp = pose, stamp
        self.status(
            "TRACKING", str(stats["search_mode"]),
            planning_wall_s=round(stats["wall_seconds_including_grid"], 3),
            grid_wall_s=round(stats["grid_wall_s"], 3),
            search_wall_s=round(stats["seconds_total_search"], 3),
            smoothing_wall_s=round(stats["smoothing_wall_s"], 3),
            expansions=stats["expansions"], previous_attempts=stats["attempts"],
            start_map=self.plan_start.tolist(), goal_map=self.goal.tolist(),
        )

    def tracking_step(self, stamp, pose, v, w, points):
        local_pose = self.plan_snapshot.to_local(pose)
        local_points = self.plan_snapshot.local_points(points)
        xy_error = float(np.linalg.norm(pose[:2] - self.goal[:2]))
        yaw_error = float(abs(wrap(pose[2] - self.goal[2])))
        if self.state == "VERIFY":
            self.publish_command()
            if not self.stopped(v, w):
                if self.clock_ns - self.wait_since_ns > 3 * NANO:
                    self.finish("FAILED", "Stopped pose could not be verified at the goal")
                return
            if xy_error > self.rpp_params["position_tolerance"]:
                self.replan("Final XY outside tolerance at standstill")
            elif yaw_error <= self.rpp_params["yaw_tolerance"]:
                self.finish("SUCCEEDED", "XY, yaw and standstill confirmed",
                            position_error_m=xy_error, yaw_error_deg=math.degrees(yaw_error))
            elif self.final_rotation or not rotation_sweep_clear(
                    self.grid, local_pose, self.plan_snapshot.to_local(self.goal)[2], local_points):
                self.replan("Final rotation sweep blocked")
            else:
                target = local_pose.copy()
                target[2] = self.plan_snapshot.to_local(self.goal)[2]
                angle = wrap(target[2] - local_pose[2])
                self.rpp.set_path([(local_pose, 0., 0., 0.),
                                   (target, 0., math.copysign(1., angle), abs(angle))],
                                  finish_with_spin=False)
                self.final_rotation = True
                self.progress_pose, self.progress_stamp = pose, stamp
                self.last_update_ns = stamp
                self.status("TRACKING", "Final rotation sweep clear")
            return
        if self.final_rotation and (
                xy_error > self.rpp_params["position_tolerance"]
                or not rotation_sweep_clear(self.grid, local_pose,
                                            self.plan_snapshot.to_local(self.goal)[2], local_points)):
            self.replan("Final pose drift or blocked rotation sweep")
            return
        if stamp <= self.last_update_ns:
            self.publish_command(*self.last_cmd)
            return
        dt = (stamp - self.last_update_ns) / NANO
        self.last_update_ns = stamp
        cmd_v, cmd_w, result = self.rpp.command(
            local_pose, v, self.grid, local_points, dt, measured_w=w,
            stop_confirmed=self.stopped(v, w), terminal_spin=self.final_rotation)
        if self.clock_ns - self.last_local_preview_ns >= 100_000_000:
            self.last_local_preview_ns = self.clock_ns
            self.publish_path(
                (self.plan_snapshot.to_map(pose) for pose in self.rpp.local_path),
                publisher=self.local_writer,
            )
        if result == "done":
            self.publish_command()
            self.wait_since_ns = self.clock_ns
            self.status("VERIFY", "Verifying vehicle standstill and final pose")
        elif result.startswith("replan"):
            self.replan(result)
        elif (np.linalg.norm(pose[:2] - self.progress_pose[:2]) > .1
              or abs(wrap(pose[2] - self.progress_pose[2])) > .1):
            self.progress_pose, self.progress_stamp = pose, stamp
            self.publish_command(cmd_v, cmd_w)
        elif stamp - self.progress_stamp > 12 * NANO:
            self.finish("FAILED", "No progress for 12 simulation seconds")
        else:
            self.publish_command(cmd_v, cmd_w)

    def tick(self):
        if self.goal is None:
            return
        now = time.monotonic()
        if not self.link_ready(now) or self.link["epoch"] != self.goal_epoch:
            self.finish("CANCELED", "V66 drive lease changed or link status timed out")
            return
        try:
            observation = self.observations(now)
            if self.state == "PLANNING":
                self.planning_step(now, *observation)
            else:
                self.tracking_step(*observation)
        except (ValueError, RuntimeError, OSError, TransformException) as exc:
            self.finish("FAILED", str(exc))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vehicle-profile", required=True, help="Validated Isaac scene profile JSON")
    args = parser.parse_args()
    rclpy.init(args=[])
    node = None
    try:
        node = V66Navigation(args.vehicle_profile)
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.close_plan()
            if rclpy.ok():
                node.publish_command()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
