"""Local Isaac panel and command guard for the optional T35 mode."""

import math
import time

import numpy as np

from ward_isaac_audit import profile_digest
from ward_motion import MotionLimits


MODES = {"disabled", "panel", "keyboard", "joy", "nav2", "v66"}
TAKEOVER_WAIT = .35
LINK_TIMEOUT = 1.5
COMMAND_TIMEOUT = 1.0
SENSOR_TIMEOUT = 1.2
GRAPH_LEASE_S = .35
GOAL_PATH = "/World/WardGoalB"


PANEL_LIDAR_OBSTACLE_STOP = False


def sweep_clear(points, polygon, v, w):
    """Check current scan points against the vehicle's commanded swept polygon."""
    if not (v or w):
        return True
    horizon = .35 + max(abs(v) / .5, abs(w) / .8)
    edge = np.roll(polygon, -1, axis=0) - polygon
    expansion = .025 * np.linalg.norm(edge, axis=1)
    limit = np.linalg.norm(polygon, axis=1).max() + abs(v) * horizon + .03
    near = points[np.linalg.norm(points, axis=1) < limit]
    times = np.linspace(0, horizon, max(8, math.ceil(horizon * 25)))
    theta = w * times
    if abs(w) < 1e-6:
        x, y = v * times, np.zeros_like(times)
    else:
        x, y = v * np.sin(theta) / w, v * (1 - np.cos(theta)) / w
    c, s = np.cos(theta), np.sin(theta)
    dx, dy = near[:, 0] - x[:, None], near[:, 1] - y[:, None]
    qx, qy = c[:, None] * dx + s[:, None] * dy, -s[:, None] * dx + c[:, None] * dy
    crosses = (edge[:, 0] * (qy[..., None] - polygon[:, 1])
               - edge[:, 1] * (qx[..., None] - polygon[:, 0]))
    return not bool(np.any(np.all(crosses >= -expansion, axis=-1)))


def mask_scan(depths, paths, robot, minimum, maximum):
    """Separate self-occlusion, known misses, and usable external returns."""
    ranges = np.asarray(depths, dtype=float).copy()
    own = np.asarray([str(path) == robot or str(path).startswith(robot + "/")
                      for path in paths], dtype=bool)
    miss = np.asarray([not str(path) for path in paths], dtype=bool) & (ranges >= maximum - 1e-4)
    invalid = own | ~np.isfinite(ranges) | (ranges < minimum) | (ranges >= maximum) | (
        np.asarray([not str(path) for path in paths], dtype=bool) & ~miss
    )
    ranges[invalid] = np.nan
    ranges[miss & ~own] = np.inf
    return ranges, own


class WardRuntime:
    """Manage the T35 control lease and Isaac panel."""

    def __init__(self, stage, profile, drive, sensors, laser_tf, command_topic):
        import omni.graph.core as og
        import omni.kit.app
        import omni.timeline
        import omni.ui as ui
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import JointState, LaserScan

        self.stage, self.profile = stage, profile
        self.og = og
        self.motion = MotionLimits.from_profile(profile)
        self.limits = [
            og.Controller.attribute(drive + "/LeaseStart.inputs:value"),
            og.Controller.attribute(drive + "/LeaseEnd.inputs:value"),
        ]
        self.hit_paths = og.Controller.attribute(sensors + "/Raycast.outputs:hitPrimPaths")
        self.ray_depths = og.Controller.attribute(sensors + "/Raycast.outputs:depths")
        self.ray_time = og.Controller.attribute(sensors + "/Raycast.outputs:sensorTime")
        graph_scan_topic = og.Controller.attribute(sensors + "/Scan.inputs:topicName")
        if not all(attr.is_valid() for attr in (self.hit_paths, self.ray_depths, self.ray_time, graph_scan_topic)):
            raise RuntimeError("Missing raycast snapshot ports")
        # Keep the native scan for diagnostics and publish only the filtered scan to the relay.
        og.Controller.set(graph_scan_topic, "/ward/debug/raw_scan", update_usd=False)
        if og.Controller.get(graph_scan_topic) != "/ward/debug/raw_scan":
            raise RuntimeError("Could not isolate the unfiltered scan topic")

        self.timeline = omni.timeline.get_timeline_interface()
        self.rclpy, self.twist = rclpy, Twist
        self.context = Context()
        rclpy.init(context=self.context, domain_id=0)
        self.node = rclpy.create_node("ward_isaac_local_guard", context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        self.pub = self.node.create_publisher(Twist, command_topic, 1)
        self.scan_pub = self.node.create_publisher(LaserScan, "/ward/raw/scan", qos_profile_sensor_data)
        self.scan_message = LaserScan
        self.last_scan_stamp = None
        self.mask_reported = None
        self.unobserved_rays = 0
        for topic, kind, callback in (
            ("/ward/raw/clock", Clock, self._clock),
            ("/ward/raw/joints", JointState, self._joints),
            ("/ward/raw/truth", Odometry, self._truth),
        ):
            self.node.create_subscription(kind, topic, callback, qos_profile_sensor_data)
        self.mode, self.epoch = "disabled", ""
        self.digest = profile_digest(profile)
        self.retired = set()
        self.pending = None
        self.fault = ""
        self.panel_block = ""
        self.link_at = self.command_at = -math.inf
        self.joint_at = self.scan_at = self.truth_at = self.clock_at = -math.inf
        self.joint_time = self.sim_time = self.still_since = None
        self.wheels_still = self.body_still = False
        self.measured_twist = (0., 0.)
        self.target = (0., 0.)
        self.polygon = np.asarray(profile["footprint_xy_m"], dtype=float)
        self.points = np.empty((0, 2))
        self.laser_xy = np.asarray(laser_tf[0][:2], dtype=float)
        qx, qy, qz, qw = laser_tf[1]
        self.laser_yaw = math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz))
        self.goal = None
        self.closed = False
        self.body_view = None
        self.next_publish = 0.
        self._lease(False)
        self.window = ui.Window("Ward control and Goal B", width=500, height=240)
        with self.window.frame:
            with ui.VStack(spacing=6):
                self.label = ui.Label("Disabled. Select the control source on T35.", word_wrap=True)
                with ui.HStack():
                    ui.Button("Forward", clicked_fn=lambda: self._panel(1, 0))
                    ui.Button("Reverse", clicked_fn=lambda: self._panel(-1, 0))
                with ui.HStack():
                    ui.Button("Left", clicked_fn=lambda: self._panel(0, 1))
                    ui.Button("Right", clicked_fn=lambda: self._panel(0, -1))
                with ui.HStack():
                    ui.Button("STOP", clicked_fn=self._stop_panel)
                    ui.Button("STOP and disable", clicked_fn=lambda: self.disarm("operator STOP"))
                with ui.HStack():
                    ui.Button("Create / Select B", clicked_fn=self._select_b)
                    ui.Button("Send B", clicked_fn=self._send_b)
        self.sub = omni.kit.app.get_app().get_update_event_stream().create_subscription_to_pop(
            self._update, name="WardControlAndPanel")

    def _lease(self, moving):
        now = time.time() if moving else 0.
        end = now + GRAPH_LEASE_S if moving else 0.
        for attribute, limit in zip(self.limits, (now, end)):
            if attribute.is_valid():
                self.og.Controller.set(attribute, limit, update_usd=False, undoable=False)
            elif moving:
                raise RuntimeError("OmniGraph motion lease input is unavailable")

    def _stationary(self, now):
        return (self.still_since is not None and now - self.still_since >= TAKEOVER_WAIT
                and self.wheels_still and self.body_still
                and max(now - self.joint_at, now - self.truth_at) <= SENSOR_TIMEOUT)

    def _healthy(self, now):
        return (self.timeline.is_playing()
                and max(now - self.joint_at, now - self.scan_at,
                        now - self.truth_at, now - self.clock_at) <= SENSOR_TIMEOUT)

    def heartbeat(self):
        self.link_at = time.monotonic()

    def accept_mode(self, mode, epoch):
        if (self.closed or mode not in MODES or not isinstance(epoch, str)
                or not epoch or epoch in self.retired):
            return False
        if (mode, epoch) in ((self.mode, self.epoch), self.pending):
            return True
        if epoch == self.epoch:
            return False
        self.disarm("")
        self.pending = (mode, epoch)
        return True

    def receive_twist(self, v, w, epoch):
        if self.closed or not math.isfinite(v) or not math.isfinite(w):
            return False
        if epoch != self.epoch:
            return False
        if self.mode in ("panel", "disabled"):
            return not (v or w)
        if self.pending:
            return False
        self.target = (
            float(np.clip(v, -self.profile["max_v"], self.profile["max_v"])),
            float(np.clip(w, -self.profile["max_w"], self.profile["max_w"])),
        )
        self.command_at = time.monotonic()
        return True

    def status(self):
        now = time.monotonic()
        return {
            "mode": self.mode, "epoch": self.epoch, "scene_id": self.profile["scene_id"],
            "profile_sha256": self.digest, "stationary": self._stationary(now),
            "fault": self.fault, "playing": bool(self.timeline.is_playing()),
            "sensor_ready": self._healthy(now),
        }

    def pop_goal(self):
        msg, self.goal = self.goal, None
        return msg

    def disarm(self, reason="remote stop"):
        self._lease(False)
        for epoch in (self.epoch, self.pending[1] if self.pending else ""):
            if epoch:
                self.retired.add(epoch)
        self.mode, self.epoch = "disabled", ""
        self.pending = None
        self.fault = reason
        self.panel_block = ""
        self.target = (0., 0.)
        self.command_at = -math.inf
        self.goal = None

    def _clock(self, msg):
        stamp = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.sim_time is not None and stamp < self.sim_time - 0.25:
            self.disarm("simulation clock reset")
            self.body_view = None
            self.still_since = None
        if self.sim_time is None or stamp != self.sim_time:
            self.sim_time, self.clock_at = stamp, time.monotonic()

    def _joints(self, msg):
        dq = dict(zip(msg.name, msg.velocity))
        left = dq.get(self.profile["left_joint"], math.inf)
        right = dq.get(self.profile["right_joint"], math.inf)
        if math.isfinite(left) and math.isfinite(right):
            self.joint_at = time.monotonic()
            self.joint_time = msg.header.stamp
        self.wheels_still = max(abs(left), abs(right)) <= .08

    def _truth(self, msg):
        linear, angular = msg.twist.twist.linear, msg.twist.twist.angular
        speeds = (linear.x, linear.y, linear.z, angular.x, angular.y, angular.z)
        if all(map(math.isfinite, speeds)):
            self.truth_at = time.monotonic()
            self.measured_twist = (self.profile["base_front_sign"] * linear.x, angular.z)
        self.body_still = (math.hypot(linear.x, linear.y, linear.z) <= .02
                           and math.hypot(angular.x, angular.y, angular.z) <= .035)

    def _scan(self):
        get = self.og.Controller.get
        stamp = float(get(self.ray_time) or 0.)
        if not math.isfinite(stamp) or stamp <= 0. or stamp == self.last_scan_stamp:
            return
        # Copy both arrays from one native sensor snapshot, then check its timestamp again.
        depths, paths = get(self.ray_depths), get(self.hit_paths)
        count = int(self.profile["scan_beams"])
        if depths is None or paths is None or len(depths) != count or len(paths) != count:
            return
        depths, paths = list(depths), list(paths)
        if float(get(self.ray_time) or 0.) != stamp:
            return
        minimum = float(self.profile["scan_min_range_m"])
        maximum = float(self.profile["scan_max_range_m"])
        robot = self.profile.get("robot_prim", self.profile["base_prim"]).rstrip("/")
        ranges, own = mask_scan(depths, paths, robot, minimum, maximum)
        valid = np.isfinite(ranges)
        if not valid.any():
            return
        step = math.tau / count
        theta = -math.pi + step * np.arange(count) + self.laser_yaw
        directions = np.column_stack((np.cos(theta), np.sin(theta)))
        self.points = ranges[valid, None] * directions[valid] + self.laser_xy
        # Missing returns stay unknown in the scan and are not treated as obstacles.
        self.unobserved_rays = int(np.isnan(ranges).sum())
        msg = self.scan_message()
        ns = round(stamp * 1e9)
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(ns, 10**9)
        msg.header.frame_id = self.profile["lidar_frame"]
        msg.angle_min = -math.pi
        msg.angle_max = -math.pi + (count - 1) * step
        msg.angle_increment = step
        msg.range_min, msg.range_max = minimum, maximum
        if self.last_scan_stamp is not None and stamp > self.last_scan_stamp:
            msg.scan_time = stamp - self.last_scan_stamp
        msg.ranges = ranges.tolist()
        self.scan_pub.publish(msg)
        self.last_scan_stamp = stamp
        self.scan_at = time.monotonic()
        masked = int(own.sum())
        if self.mask_reported is None:
            print(f"[WARD SCAN] {count} beams, self masked={masked}, external={int(valid.sum())}", flush=True)
            self.mask_reported = masked

    def _panel(self, v, w):
        if self.mode != "panel":
            self.label.text = "Select Isaac panel on T35 first."
            return
        self.panel_block = ""
        self.target = (v * self.motion.max_v, w * self.motion.max_w)

    def _stop_panel(self):
        if self.mode == "panel":
            self.target = (0., 0.)
            self.panel_block = ""
            self._lease(False)
        else:
            self.disarm("operator STOP")

    def _base_pose(self):
        from isaacsim.core.simulation_manager import SimulationManager
        from pxr import Gf

        if self.body_view is None:
            sim = SimulationManager.get_physics_simulation_view()
            if sim is None:
                raise RuntimeError("Physics view is not ready")
            self.body_view = sim.create_rigid_body_view(self.profile["base_prim"])
            if self.body_view.count != 1:
                self.body_view = None
                raise RuntimeError("Expected exactly one chassis rigid body")
        values = self.body_view.get_transforms()
        if hasattr(values, "detach"):
            values = values.detach().cpu().numpy()
        elif hasattr(values, "numpy"):
            values = values.numpy()
        x, y, z, qx, qy, qz, qw = map(float, values[0])
        if not all(map(math.isfinite, (x, y, z, qx, qy, qz, qw))):
            raise RuntimeError("Nonfinite chassis pose")
        matrix = Gf.Matrix4d(1.0)
        matrix.SetRotate(Gf.Quatd(qw, Gf.Vec3d(qx, qy, qz)))
        matrix.SetTranslateOnly(Gf.Vec3d(x, y, z))
        if self.profile["base_front_sign"] < 0:
            yaw = Gf.Matrix4d(1.0)
            yaw.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 180.0))
            matrix = yaw * matrix
        return matrix

    def _select_b(self):
        import omni.usd
        from pxr import Gf, Usd, UsdGeom

        try:
            with Usd.EditContext(self.stage, self.stage.GetSessionLayer()):
                if not self.stage.GetPrimAtPath(GOAL_PATH):
                    base = self._base_pose()
                    parent = UsdGeom.XformCache().GetLocalToWorldTransform(self.stage.GetPrimAtPath("/World"))
                    goal = UsdGeom.Xform.Define(self.stage, GOAL_PATH)
                    pose = Gf.Matrix4d(base)
                    pose.SetTranslateOnly(base.Transform(Gf.Vec3d(.8, 0, .08)))
                    goal.AddTransformOp().Set(pose * parent.GetInverse())
                    arrow = UsdGeom.BasisCurves.Define(self.stage, GOAL_PATH + "/Arrow")
                    arrow.CreateTypeAttr("linear")
                    arrow.CreateCurveVertexCountsAttr([2, 3])
                    arrow.CreatePointsAttr([(0, 0, 0), (.30, 0, 0), (.22, .06, 0),
                                            (.30, 0, 0), (.22, -.06, 0)])
                    arrow.CreateWidthsAttr([.018])
                    arrow.SetWidthsInterpolation("constant")
                    arrow.CreateDisplayColorAttr([(1., .1, .04)])
            omni.usd.get_context().get_selection().set_selected_prim_paths([GOAL_PATH], True)
        except Exception as exc:
            self.label.text = f"Cannot create B: {exc}"
            print(f"[WARD] create B failed: {exc}")

    def _send_b(self):
        from geometry_msgs.msg import PoseStamped
        from pxr import Gf, UsdGeom

        if self.mode not in ("nav2", "v66") or not self._stationary(time.monotonic()) or not self.joint_time:
            print("[WARD] Select a navigation mode on T35 and wait for standstill.")
            return
        goal = self.stage.GetPrimAtPath(GOAL_PATH)
        if not goal:
            print("[WARD] Create B first.")
            return
        try:
            world = UsdGeom.XformCache().GetLocalToWorldTransform(goal)
            relative = world * self._base_pose().GetInverse()
            position = relative.ExtractTranslation()
            heading = relative.TransformDir(Gf.Vec3d(1, 0, 0))
            yaw = math.atan2(heading[1], heading[0])
            if not all(map(math.isfinite, (*position, yaw))) or math.hypot(heading[0], heading[1]) < .5:
                raise ValueError("Goal B needs a finite and nonvertical +X direction")
            msg = PoseStamped()
            msg.header.frame_id, msg.header.stamp = "base_link", self.joint_time
            msg.pose.position.x, msg.pose.position.y = position[0], position[1]
            msg.pose.orientation.z, msg.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            self.goal = msg
            print(f"[WARD] Goal B queued x={position[0]:.3f} y={position[1]:.3f} yaw={yaw:.3f} rad")
        except Exception as exc:
            print(f"[WARD] Cannot send Goal B: {exc}")

    def _update(self, _event):
        import omni.usd

        if self.closed:
            return
        if omni.usd.get_context().get_stage() != self.stage or not self.window.visible:
            self.close()
            return
        try:
            for _ in range(16):
                self.executor.spin_once(timeout_sec=0.)
            if self.timeline.is_playing():
                self._scan()
            else:
                self.last_scan_stamp = None
            now = time.monotonic()
            ready = self._healthy(now)
            if self.wheels_still and self.body_still and ready:
                self.still_since = now if self.still_since is None else self.still_since
            else:
                self.still_since = None
            connected = now - self.link_at <= LINK_TIMEOUT
            if not self.timeline.is_playing():
                self.body_view = None
            if self.mode != "disabled" and not (ready and connected):
                self.disarm("missing heartbeat, stopped timeline, or stale sensors")
            if self.pending and connected and self._stationary(now):
                self.mode, self.epoch = self.pending
                self.pending = None
            if now < self.next_publish:
                return
            self.next_publish = now + .05
            if self.mode not in ("disabled", "panel") and now - self.command_at > COMMAND_TIMEOUT and self.command_at > -math.inf:
                self.disarm("remote velocity command expired")
            v, w = self.target
            notice = self.panel_block
            if v or w:
                twists = ((v, w), self.measured_twist)
                guard_enabled = PANEL_LIDAR_OBSTACLE_STOP or self.mode != "panel"
                if guard_enabled and not all(
                    sweep_clear(self.points, self.polygon, *twist) for twist in twists
                ):
                    if self.mode == "panel":
                        self.target = (0., 0.)
                        self.panel_block = notice = "Stopped: LiDAR obstacle in the vehicle's path"
                    else:
                        self.disarm("Lidar obstacle intersects the commanded swept footprint")
                    v, w = 0., 0.
                elif self.unobserved_rays:
                    notice = f"LiDAR: {self.unobserved_rays} unobserved rays"
            msg = self.twist()
            msg.linear.x, msg.angular.z = v, w
            self.pub.publish(msg)
            self._lease(bool(v or w))
            self.label.text = (
                f"{self.mode} | {'connected' if connected else 'no T35 link'} | "
                f"{'stationary' if self._stationary(now) else 'not settled'}\n"
                f"{self.fault or notice or ('Ready' if ready else 'Waiting for sensor streams')}"
            )
        except Exception as exc:
            self.disarm(f"runtime error: {exc}")
            print(f"[WARD] guard error: {exc}")

    def close(self):
        if self.closed:
            return
        self.closed = True
        self.disarm("ward control closed")
        self.sub.unsubscribe()
        self.window.visible = False
        self.executor.remove_node(self.node)
        self.node.destroy_node()
        self.executor.shutdown()
        self.context.try_shutdown()
