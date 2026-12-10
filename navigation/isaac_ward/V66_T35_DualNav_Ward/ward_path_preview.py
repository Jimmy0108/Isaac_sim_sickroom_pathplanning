"""Share Nav2 and V66 display paths and draw them in the ward's USD session layer."""

import json
import math
import time


GOAL_TOPIC = "/v66/goal_map"
PLAN_TOPIC = "/ward/navigation/v66/plan"
LOCAL_TOPIC = "/ward/navigation/v66/local_path"
NAV2_PLAN_TOPIC = "/plan"
DRIVE_STATUS_TOPIC = "/ward/drive/status"
NAV2_ENDPOINT_TOLERANCE_M = 0.25
MAX_POINTS = 256
PATH_ROOT = "/World/WardNavigationPreview"


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def planar_pose(pose):
    q = pose.orientation
    yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y*q.y + q.z*q.z))
    return pose.position.x, pose.position.y, yaw


def display_points(poses):
    count = min(len(poses), MAX_POINTS)
    if count < 2:
        return []
    points = []
    for i in range(count):
        pos = poses[i * (len(poses) - 1) // (count - 1)].pose.position
        if not (math.isfinite(pos.x) and math.isfinite(pos.y)):
            return []
        points.append([round(pos.x, 3), round(pos.y, 3)])
    return points


def align_points(points, map_goal, world_goal):
    """Apply the rigid XY transform between the same goal in the two frames."""
    mx, my, ma = map_goal
    wx, wy, wa = world_goal
    c, s = math.cos(wa - ma), math.sin(wa - ma)
    return [(wx + c*(x-mx) - s*(y-my), wy + s*(x-mx) + c*(y-my)) for x, y in points]


class PreviewSource:
    def __init__(self, node):
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Path
        from std_msgs.msg import String

        self.goal = None
        self.routes = {}
        self.nav2_plan = None
        self.nav2_active_goal_ns = None
        self.nav2_status_at = -math.inf
        self.last = None
        self.last_at = -math.inf
        node.create_subscription(PoseStamped, GOAL_TOPIC, self.on_goal, 10)
        node.create_subscription(Path, PLAN_TOPIC, self.on_global, 1)
        node.create_subscription(Path, LOCAL_TOPIC, self.on_local, 1)
        node.create_subscription(Path, NAV2_PLAN_TOPIC, self.on_nav2_plan, 1)
        node.create_subscription(String, DRIVE_STATUS_TOPIC, self.on_drive_status, 10)

    def on_goal(self, msg):
        stamp = stamp_ns(msg.header.stamp)
        pose = planar_pose(msg.pose)
        if msg.header.frame_id == "map" and stamp > 0 and all(map(math.isfinite, pose)):
            if self.goal is not None and stamp < self.goal[0]:
                self.nav2_plan = None
            self.goal = (stamp, tuple(round(value, 6) for value in pose))
            self.routes.clear()

    def on_global(self, msg):
        self.on_path("global", msg)

    def on_local(self, msg):
        self.on_path("local", msg)

    def on_nav2_plan(self, msg):
        if msg.header.frame_id == "map":
            stamp = stamp_ns(msg.header.stamp)
            if self.nav2_plan is None or stamp >= self.nav2_plan[0]:
                self.nav2_plan = (stamp, display_points(msg.poses))

    def on_drive_status(self, msg):
        try:
            status = json.loads(msg.data)
            stamp = status.get("nav2_preview_goal_ns")
        except (ValueError, TypeError, AttributeError):
            return
        self.nav2_active_goal_ns = (
            stamp if status.get("mode") == "nav2" and type(stamp) is int else None
        )
        self.nav2_status_at = time.monotonic()

    def nav2_points(self, now):
        if (self.nav2_plan is None or self.nav2_active_goal_ns != self.goal[0]
                or now - self.nav2_status_at > 1.5):
            return []
        stamp, points = self.nav2_plan
        gx, gy, _ = self.goal[1]
        if (stamp < self.goal[0] or not points
                or math.hypot(points[-1][0] - gx, points[-1][1] - gy) > NAV2_ENDPOINT_TOLERANCE_M):
            return []
        return points

    def on_path(self, name, msg):
        if self.goal and msg.header.frame_id == "map" and stamp_ns(msg.header.stamp) >= self.goal[0]:
            self.routes[name] = (display_points(msg.poses), time.monotonic())

    def payload(self, now, enabled, *, mode="v66"):
        if not enabled or self.goal is None:
            return None
        if mode == "nav2":
            global_points, local_points = self.nav2_points(now), []
        else:
            global_points = self.routes.get("global", ([], 0.0))[0]
            local_points, received = self.routes.get("local", ([], -math.inf))
            if now - received >= 1.5:
                local_points = []
        data = json.dumps({
            "goal_ns": self.goal[0], "map_goal": self.goal[1],
            "mode": mode, "global": global_points, "local": local_points,
        }, separators=(",", ":"), allow_nan=False).encode("ascii")
        if data == self.last and now - self.last_at < 1.0:
            return None
        self.last, self.last_at = data, now
        return data


class PreviewDisplay:
    def __init__(self, runtime):
        self.runtime = runtime
        self.reference = None
        self.previous = None
        self.last_at = -math.inf

    def remember_goal(self, msg):
        """Recover the clicked B in world coordinates while the car is stationary."""
        from pxr import Gf

        self.clear()
        self.reference = None
        try:
            base = self.runtime._base_pose()
            x, y, yaw = planar_pose(msg.pose)
            point = base.Transform(Gf.Vec3d(x, y, 0))
            forward = base.TransformDir(Gf.Vec3d(math.cos(yaw), math.sin(yaw), 0))
            self.reference = (stamp_ns(msg.header.stamp), (point[0], point[1], math.atan2(forward[1], forward[0])))
        except (TypeError, ValueError, RuntimeError) as exc:
            print(f"[WARD PATH] Cannot locate goal B for preview: {exc}", flush=True)

    def draw(self, data, now):
        from pxr import Usd, UsdGeom

        if self.reference is None:
            return
        try:
            message = json.loads(data)
            mode = message.get("mode", "v66")
            if mode != self.runtime.mode or message["goal_ns"] != self.reference[0]:
                return
            map_goal = tuple(float(value) for value in message["map_goal"])
            if len(map_goal) != 3 or not all(map(math.isfinite, map_goal)):
                return
            self.last_at = now
            if data == self.previous:
                return
            stage = self.runtime.stage
            floor = stage.GetPrimAtPath("/World/Colider_01/floor")
            bound = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_])
            height = bound.ComputeWorldBound(floor).ComputeAlignedRange().GetMax()[2] if floor else 0.0
            height = height + 0.025 if math.isfinite(height) else 0.025
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                color = (0.05, 0.75, 1.0) if mode == "nav2" else (0.1, 0.95, 0.25)
                self.set_curve("Global", message["global"], map_goal, height, color)
                self.set_curve("Local", message["local"], map_goal, height + 0.018, (1.0, 0.7, 0.06))
            self.previous = data
        except (KeyError, TypeError, ValueError, RuntimeError, OverflowError) as exc:
            print(f"[WARD PATH] Invalid preview: {exc}", flush=True)

    def set_curve(self, name, points, map_goal, z, color):
        from pxr import Gf, UsdGeom

        stage = self.runtime.stage
        path = f"{PATH_ROOT}/{name}"
        if not 2 <= len(points) <= MAX_POINTS:
            stage.RemovePrim(path)
            return
        world = align_points(points, map_goal, self.reference[1])
        if not all(math.isfinite(value) for xy in world for value in xy):
            return
        parent = UsdGeom.Xform.Define(stage, PATH_ROOT)
        parent.SetResetXformStack(True)
        curve = UsdGeom.BasisCurves.Define(stage, path)
        curve.CreateTypeAttr("linear")
        curve.CreateCurveVertexCountsAttr([len(world)])
        curve.CreatePointsAttr([Gf.Vec3f(x, y, z) for x, y in world])
        curve.CreateWidthsAttr([0.025])
        curve.SetWidthsInterpolation("constant")
        curve.CreateDisplayColorAttr([Gf.Vec3f(*color)])

    def clear(self):
        if self.previous is not None:
            from pxr import Usd

            stage = self.runtime.stage
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                stage.RemovePrim(PATH_ROOT)
            self.previous = None

    def expire(self, now, enabled):
        if not enabled:
            self.reference = None
        if not enabled or now - self.last_at > 2.0:
            self.clear()
