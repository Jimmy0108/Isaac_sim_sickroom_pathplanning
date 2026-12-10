"""Install a ROS Bridge Action Graph in the copied ward stage's session layer."""

import builtins
import hashlib
import math
from pathlib import Path
import runpy
import sys
from uuid import uuid4


LEGACY_GRAPH_ROOT = "/World/WardROS"
GRAPH_ROOT = "/World/WardROS_Runtime"
RAYCAST_NAME = "WardPhysicsRaycast"
INPUT_TOPIC = "/ward/cmd_vel"


def pose_relative(stage, target, origin, front_sign):
    from pxr import Gf, UsdGeom
    cache = UsdGeom.XformCache()
    child = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(target))
    parent = cache.GetLocalToWorldTransform(stage.GetPrimAtPath(origin))
    if front_sign < 0:
        yaw = Gf.Matrix4d(1.0)
        yaw.SetRotate(Gf.Rotation(Gf.Vec3d(0, 0, 1), 180.0))
        parent = yaw * parent
    matrix = child * parent.GetInverse()
    rotation = matrix.ExtractRotationQuat()
    return list(matrix.ExtractTranslation()), [*rotation.GetImaginary(), rotation.GetReal()]


def graph_edit(stage, graph_root, name, nodes, values, links):
    import omni.graph.core as og
    from pxr import Usd

    path = f"{graph_root}/{name}"
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        try:
            spec = {"graph_path": path, "evaluator_name": "execution",
                    "pipeline_stage": og.GraphPipelineStage.GRAPH_PIPELINE_STAGE_ONDEMAND}
            controller = og.Controller()
            keys = controller.Keys
            graph, _, _, _ = controller.edit(spec, {keys.CREATE_NODES: nodes})
            # Give polymorphic math ports typed neighbors before assigning values.
            for output, input_ in links:
                try:
                    controller.edit(graph, {keys.CONNECT: [(output, input_)]})
                except Exception as exc:
                    print(f"[WARD GRAPH] FAIL {name}: {output} -> {input_}: {exc}", flush=True)
                    raise
            for port, value in values:
                try:
                    controller.edit(graph, {keys.SET_VALUES: [(port, value)]})
                except Exception as exc:
                    print(f"[WARD GRAPH] FAIL {name}: {port} ({type(value).__name__}): {exc}", flush=True)
                    raise
        except Exception:
            stage.RemovePrim(path)
            raise
    return path


def add_drive_graph(stage, graph_root, profile):
    from pxr import Sdf
    from ward_motion import MotionLimits

    limits = MotionLimits.from_profile(profile)
    nodes = [
        ("Step", "isaacsim.core.nodes.OnPhysicsStep"),
        ("Sub", "isaacsim.ros2.bridge.ROS2SubscribeTwist"),
        ("WallTime", "isaacsim.core.nodes.IsaacReadSystemTime"),
        ("LeaseStart", "omni.graph.nodes.ConstantDouble"),
        ("LeaseEnd", "omni.graph.nodes.ConstantDouble"),
        ("Zero", "omni.graph.nodes.ConstantDouble"),
        ("BeforeExpiry", "omni.graph.nodes.Compare"),
        ("AfterIssue", "omni.graph.nodes.Compare"),
        ("Fresh", "omni.graph.nodes.BooleanAnd"),
        ("Linear", "omni.graph.nodes.BreakVector3"),
        ("Angular", "omni.graph.nodes.BreakVector3"),
        ("SafeLinear", "omni.graph.nodes.SelectIf"),
        ("SafeAngular", "omni.graph.nodes.SelectIf"),
        ("Diff", "isaacsim.robot.wheeled_robots.DifferentialController"),
        ("Signs", "omni.graph.nodes.Multiply"),
        ("Drive", "isaacsim.core.nodes.IsaacArticulationController"),
    ]
    values = [
        ("Sub.inputs:topicName", INPUT_TOPIC),
        ("LeaseStart.inputs:value", 0.0),
        ("LeaseEnd.inputs:value", 0.0),
        ("Zero.inputs:value", 0.0),
        ("Sub.inputs:queueSize", 1),
        ("BeforeExpiry.inputs:operation", "<="),
        ("AfterIssue.inputs:operation", ">="),
        ("Diff.inputs:wheelRadius", profile["wheel_radius_m"]),
        ("Diff.inputs:wheelDistance", profile["wheel_track_m"]),
        ("Diff.inputs:maxLinearSpeed", limits.max_v),
        ("Diff.inputs:maxAngularSpeed", limits.max_w),
        ("Diff.inputs:maxAcceleration", limits.linear_acceleration),
        ("Diff.inputs:maxDeceleration", limits.linear_deceleration),
        ("Diff.inputs:maxAngularAcceleration", limits.angular_acceleration),
        ("Drive.inputs:jointNames", [profile["left_joint"], profile["right_joint"]]),
        ("Drive.inputs:targetPrim", [Sdf.Path(profile["articulation_prim"])]),
    ]
    links = [
        ("Step.outputs:step", "Sub.inputs:execIn"),
        ("Step.outputs:step", "Diff.inputs:execIn"),
        ("Step.outputs:step", "Drive.inputs:execIn"),
        ("Step.outputs:deltaSimulationTime", "Diff.inputs:dt"),
        ("LeaseEnd.inputs:value", "BeforeExpiry.inputs:b"),
        ("LeaseStart.inputs:value", "AfterIssue.inputs:b"),
        ("Zero.inputs:value", "SafeLinear.inputs:ifFalse"),
        ("Zero.inputs:value", "SafeAngular.inputs:ifFalse"),
        ("WallTime.outputs:systemTime", "BeforeExpiry.inputs:a"),
        ("WallTime.outputs:systemTime", "AfterIssue.inputs:a"),
        ("BeforeExpiry.outputs:result", "Fresh.inputs:a"),
        ("AfterIssue.outputs:result", "Fresh.inputs:b"),
        ("Sub.outputs:linearVelocity", "Linear.inputs:tuple"),
        ("Sub.outputs:angularVelocity", "Angular.inputs:tuple"),
        ("Linear.outputs:x", "SafeLinear.inputs:ifTrue"),
        ("Angular.outputs:z", "SafeAngular.inputs:ifTrue"),
        ("Fresh.outputs:result", "SafeLinear.inputs:condition"),
        ("Fresh.outputs:result", "SafeAngular.inputs:condition"),
        ("SafeLinear.outputs:result", "Diff.inputs:linearVelocity"),
        ("SafeAngular.outputs:result", "Diff.inputs:angularVelocity"),
        ("Diff.outputs:velocityCommand", "Signs.inputs:a"),
        ("Signs.outputs:product", "Drive.inputs:velocityCommand"),
    ]
    left, right = profile["left_sign"], profile["right_sign"]
    if left == right:
        nodes.append(("WheelSign", "omni.graph.nodes.ConstantDouble"))
        values.append(("WheelSign.inputs:value", float(left)))
        links.append(("WheelSign.inputs:value", "Signs.inputs:b"))
    else:
        values.append(("Signs.inputs:b", [float(left), float(right)]))
    return graph_edit(stage, graph_root, "Drive", nodes, values, links)


def retire_prim(stage, path):
    """Remove generated session specs and deactivate any remaining saved prim."""
    if stage.GetSessionLayer().GetPrimAtPath(path):
        stage.RemovePrim(path)
    prim = stage.GetPrimAtPath(path)
    if prim and prim.IsActive():
        if not prim.SetActive(False) or prim.IsActive():
            raise RuntimeError(f"Could not deactivate old ward prim: {path}")
        print(f"[WARD] Disabled saved ward prim in session: {path}", flush=True)


def generated_name(name, prefix):
    base, _, suffix = name.rpartition("_")
    return base == prefix and len(suffix) == 12 and all(c in "0123456789abcdef" for c in suffix)


def add_sensor_graph(stage, graph_root, profile, ray_path):
    from pxr import Sdf, Usd
    from isaacsim.sensors.experimental.physics import Raycast

    lidar_path = profile["lidar_prim"]
    laser_tf = pose_relative(stage, lidar_path, profile["base_prim"], profile["base_front_sign"])
    qx, qy, _, _ = laser_tf[1]
    if abs(qx) + abs(qy) > .01:
        raise ValueError("2D laser mount must be level with base_link")
    rays = profile["scan_beams"]
    angles = [-math.pi + i * math.tau / rays for i in range(rays)]
    params = {
        "ray_origins": [[0.0, 0.0, 0.0] for _ in angles],
        "ray_directions": [[math.cos(a), math.sin(a), 0.0] for a in angles],
        "min_range": profile["scan_min_range_m"],
        "max_range": profile["scan_max_range_m"],
        "report_hit_prim_paths": True,
    }
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        sensor = Raycast.create(ray_path, **params)
        sensor_path = str(sensor.paths[0])
    common = "isaacsim.ros2.bridge."
    nodes = [
        ("Step", "isaacsim.core.nodes.OnPhysicsStep"),
        ("Time", "isaacsim.core.nodes.IsaacReadSimulationTime"),
        ("Clock", common + "ROS2PublishClock"),
        ("Joints", "isaacsim.sensors.physics.IsaacReadJointState"),
        ("PublishJoints", common + "ROS2PublishJointState"),
        ("Raycast", "isaacsim.sensors.physics.IsaacReadRaycastSensor"),
        ("Scan", common + "ROS2PublishLaserScan"),
        ("StaticTF", common + "ROS2PublishRawTransformTree"),
        ("Truth", "isaacsim.core.nodes.IsaacComputeOdometry"),
        ("PublishTruth", common + "ROS2PublishOdometry"),
    ]
    values = [
        ("Time.inputs:resetOnStop", True),
        ("Clock.inputs:topicName", "/ward/raw/clock"),
        ("Joints.inputs:prim", [Sdf.Path(profile["articulation_prim"])]),
        ("PublishJoints.inputs:topicName", "/ward/raw/joints"),
        ("Raycast.inputs:raycastSensorPrim", [Sdf.Path(sensor_path)]),
        ("Scan.inputs:topicName", "/ward/debug/raw_scan"),
        ("Scan.inputs:frameId", profile["lidar_frame"]),
        ("Scan.inputs:azimuthRange", [-180.0, 180.0]),
        ("Scan.inputs:horizontalFov", 360.0),
        ("Scan.inputs:horizontalResolution", 360.0 / rays),
        ("Scan.inputs:depthRange", [profile["scan_min_range_m"], profile["scan_max_range_m"]]),
        ("Scan.inputs:numCols", rays),
        ("Scan.inputs:numRows", 1),
        ("StaticTF.inputs:topicName", "/ward/raw/static_tf"),
        ("StaticTF.inputs:parentFrameId", "base_link"),
        ("StaticTF.inputs:childFrameId", profile["lidar_frame"]),
        ("StaticTF.inputs:translation", laser_tf[0]),
        ("StaticTF.inputs:rotation", laser_tf[1]),
        ("StaticTF.inputs:staticPublisher", True),
        ("Truth.inputs:chassisPrim", [Sdf.Path(profile["base_prim"])]),
        ("PublishTruth.inputs:topicName", "/ward/raw/truth"),
        ("PublishTruth.inputs:odomFrameId", "sim_start"),
        ("PublishTruth.inputs:chassisFrameId", "sim_base_raw"),
        ("PublishTruth.inputs:publishRawVelocities", True),
    ]
    links = [("Step.outputs:step", f"{name}.inputs:execIn")
             for name in ("Clock", "Joints", "Raycast", "StaticTF", "Truth")]
    links += [("Time.outputs:simulationTime", f"{name}.inputs:timeStamp")
              for name in ("Clock", "StaticTF", "PublishTruth")]
    links += [(f"Joints.outputs:{name}", f"PublishJoints.inputs:{name}")
              for name in ("jointNames", "jointPositions", "jointVelocities", "jointEfforts",
                           "jointDofTypes", "stageMetersPerUnit", "sensorTime")]
    links += [(f"Truth.outputs:{name}", f"PublishTruth.inputs:{name}")
              for name in ("position", "orientation", "linearVelocity", "angularVelocity")]
    links += [
        ("Joints.outputs:execOut", "PublishJoints.inputs:execIn"),
        ("Raycast.outputs:execOut", "Scan.inputs:execIn"),
        ("Raycast.outputs:depths", "Scan.inputs:linearDepthData"),
        ("Raycast.outputs:sensorTime", "Scan.inputs:timeStamp"),
        ("Truth.outputs:execOut", "PublishTruth.inputs:execIn"),
    ]
    graph = graph_edit(stage, graph_root, "Sensors", nodes, values, links)
    return graph, laser_tf


def load_scan_runtime(folder):
    path = folder / "ward_isaac_runtime.py"
    try:
        source = path.read_bytes()
    except FileNotFoundError as exc:
        raise RuntimeError(f"Missing LiDAR runtime. Copy ward_isaac_runtime.py to {path}") from exc

    # Read this bundle's runtime afresh when Script Editor retains older imports.
    scope = runpy.run_path(str(path), run_name="ward_isaac_runtime")
    runtime = scope.get("WardRuntime")
    if not callable(scope.get("mask_scan")) or not callable(getattr(runtime, "_scan", None)):
        raise RuntimeError(f"Old LiDAR runtime at {path}. Replace it with the self-mask version.")
    digest = hashlib.sha256(source).hexdigest()
    print(f"[WARD RUNTIME] self-mask loaded | sha256={digest[:12]} | {path}", flush=True)
    return runtime


def main():
    import os
    import omni.timeline
    import omni.usd
    from pxr import Usd, UsdGeom

    script = globals().get("__file__", "")
    folder = Path(os.environ.get("WARD_BUNDLE_DIR") or Path(script).parent).expanduser().resolve()
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open the copied ward stage first")
    if not omni.timeline.get_timeline_interface().is_stopped():
        raise RuntimeError("Stop the Isaac Sim timeline before setting up the new ward")

    # Script Editor retains imports between attempts. Read the installed relay afresh.
    relay = runpy.run_path(str(folder / "ward_relay.py"), run_name="ward_relay")
    relay["load_key"](folder)
    relay["relay_address"](True)
    sys.path.insert(0, str(folder))
    try:
        from ward_isaac_audit import PROFILE_NAME, audit, load_profile
        WardRuntime = load_scan_runtime(folder)
    finally:
        sys.path.pop(0)
    profile = load_profile(folder / PROFILE_NAME)
    stability = runpy.run_path(str(folder.parent / "ward_stabilize_casters.py"))
    old = getattr(builtins, "_ward_isaac_runtime", None)
    if old:
        old.close()
    builtins._ward_isaac_runtime = None

    # Give Kit new graph and sensor identities even when setup is retried.
    run_id = uuid4().hex[:12]
    graph_root = f"{GRAPH_ROOT}_{run_id}"
    lidar_path = profile["lidar_prim"]
    ray_path = f"{lidar_path}/{RAYCAST_NAME}_{run_id}"
    with Usd.EditContext(stage, stage.GetSessionLayer()):
        retire_prim(stage, LEGACY_GRAPH_ROOT)
        world = stage.GetPrimAtPath("/World")
        if world:
            for child in world.GetChildren():
                if generated_name(child.GetName(), "WardROS_Runtime"):
                    retire_prim(stage, child.GetPath())
        mount = stage.GetPrimAtPath(lidar_path)
        if mount:
            retire_prim(stage, f"{lidar_path}/{RAYCAST_NAME}")
            for child in mount.GetChildren():
                if generated_name(child.GetName(), RAYCAST_NAME):
                    retire_prim(stage, child.GetPath())
    audit_report = audit(stage, profile)
    if any(item["result"] == "FAIL" for item in audit_report["checks"]):
        raise RuntimeError("Fix required [WARD AUDIT] failures before running setup")
    runtime = None
    stability_applied = False
    try:
        with Usd.EditContext(stage, stage.GetSessionLayer()):
            UsdGeom.Scope.Define(stage, graph_root)
        drive = add_drive_graph(stage, graph_root, profile)
        sensors, laser_tf = add_sensor_graph(stage, graph_root, profile, ray_path)
        runtime = WardRuntime(stage, profile, drive, sensors, laser_tf, INPUT_TOPIC)
        stability["apply_settings"](stage, profile, runtime.motion)
        stability_applied = True
        relay["start_isaac"](runtime, folder)
        builtins._ward_isaac_runtime = runtime
    except Exception:
        try:
            if runtime is not None:
                runtime.close()
        finally:
            if stability_applied:
                stability["clear_settings"](stage)
            with Usd.EditContext(stage, stage.GetSessionLayer()):
                stage.RemovePrim(graph_root)
                stage.RemovePrim(ray_path)
        raise
    print(f"[WARD] Action Graph ready: {graph_root}. Press Play, then run T35.")
    print("[WARD] Initial mode disabled. Verify contact, wheel directions, and scan alignment.")


if __name__ == "__main__":
    main()
