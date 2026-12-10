"""Move CustomRobot v3 from its parked pose to the checked driving pose."""

import asyncio
import builtins
import math
import time

import numpy as np


ROBOT = "/World/AGV_configured_v66"
UPPER = f"{ROBOT}/CustomRobot_v3/Geometry/world/base_link"
CHASSIS = f"{ROBOT}/TZAGV_B02_vendor_v4/TZAGV_B02_root/base_link"
STOW_TASK = "_ward_stow_arms_task"
WHEELS = ("right_wheel_joint", "left_wheel_joint")
JOINTS = (
    "lift_left_joint", "lift_right_joint",
    "arm_joint2_L", "arm_joint2_R",
    "arm_joint3_L", "arm_joint3_R",
    "arm_joint4_L", "arm_joint4_R",
)
# Lift stroke in metres, followed by the three paired arm angles in degrees.
WAYPOINTS = (
    (0.12, -90.0, 0.0, 0.0),
    (0.40, -90.0, 0.0, 0.0),
    (0.40, -75.0, 0.0, 0.0),
    (0.40, -75.0, 85.0, 0.0),
    (0.40, -75.0, 85.0, -45.0),
    (0.40, -90.0, 60.0, -45.0),
)
SEGMENT_SECONDS = (5.5, 1.4, 3.5, 2.4, 2.4)
POSITION_TOLERANCE = np.array([0.01, 0.01] + [math.radians(2.0)] * 6)


def joint_targets(waypoint):
    """Convert the symmetric waypoint to Isaac's metres and radians."""
    lift, shoulder, twist, elbow = waypoint
    values = (lift, math.radians(shoulder), math.radians(twist), math.radians(elbow))
    return np.repeat(values, 2)


def within_tolerance(actual, target, tolerance):
    """Compare all DOFs using their own linear or angular tolerance."""
    if actual is None:
        return False
    return bool(np.all(np.abs(np.asarray(actual) - target) <= tolerance))


async def stow_arms():
    """Apply smooth targets while the ward stage is playing and stationary."""
    import omni.kit.app
    import omni.timeline
    import omni.usd
    from isaacsim.core.prims import SingleArticulation
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.utils.types import ArticulationAction

    app = omni.kit.app.get_app()
    context = omni.usd.get_context()
    timeline = omni.timeline.get_timeline_interface()
    stage = context.get_stage()
    if not stage or not stage.GetPrimAtPath(UPPER) or not timeline.is_playing():
        raise RuntimeError("Open the ward scene and press Play before running the stow script.")

    arms = SingleArticulation(prim_path=UPPER, name="ward_stow_arms")
    wheels = SingleArticulation(prim_path=CHASSIS, name="ward_stow_wheel_check")
    arms.initialize()
    wheels.initialize()
    arm_indices = np.array([arms.get_dof_index(name) for name in JOINTS])
    wheel_indices = np.array([wheels.get_dof_index(name) for name in WHEELS])
    centers = {"turret_joint": 0.0}
    for side in ("L", "R"):
        centers[f"arm_joint1_{side}"] = -math.pi / 2
        for index in (5, 6, 7):
            centers[f"arm_joint{index}_{side}"] = 0.0
    center_indices = np.array([arms.get_dof_index(name) for name in centers])
    center_targets = np.array(list(centers.values()))

    def ensure_parked():
        if context.get_stage() != stage or not timeline.is_playing():
            raise RuntimeError("The stage closed or the timeline stopped.")
        speed = wheels.get_joint_velocities(joint_indices=wheel_indices)
        if speed is None or not np.isfinite(speed).all() or np.max(np.abs(speed)) > 0.15:
            raise RuntimeError("Stop the chassis and release drive commands before stowing.")

    def apply(target):
        action = ArticulationAction(joint_positions=target, joint_indices=arm_indices)
        arms.apply_action(action)

    ensure_parked()
    observed = arms.get_joint_positions(joint_indices=center_indices)
    if not within_tolerance(observed, center_targets, math.radians(2.0)):
        raise RuntimeError("Center the turret and restore the initial arms-down pose first.")

    targets = [joint_targets(waypoint) for waypoint in WAYPOINTS]
    position = np.asarray(arms.get_joint_positions(joint_indices=arm_indices))
    start_index = next(
        (
            i for i, target in enumerate(targets)
            if within_tolerance(position, target, POSITION_TOLERANCE)
        ),
        None,
    )
    if start_index is None:
        raise RuntimeError("Start from the scene's arms-down pose or a completed stow waypoint.")

    for i in range(start_index, len(SEGMENT_SECONDS)):
        initial = np.asarray(arms.get_joint_positions(joint_indices=arm_indices)).copy()
        target = targets[i + 1]
        duration = SEGMENT_SECONDS[i]
        started = SimulationManager.get_simulation_time()
        deadline = time.monotonic() + max(30.0, 4.0 * duration)
        while True:
            ensure_parked()
            elapsed = SimulationManager.get_simulation_time() - started
            if elapsed < -0.001:
                raise RuntimeError("Simulation time restarted during stowing.")
            fraction = min(1.0, max(0.0, elapsed / duration))
            smooth = fraction * fraction * (3.0 - 2.0 * fraction)
            apply(initial + (target - initial) * smooth)
            actual = arms.get_joint_positions(joint_indices=arm_indices)
            if fraction == 1 and within_tolerance(actual, target, POSITION_TOLERANCE):
                break
            if elapsed > duration + 5.0 or time.monotonic() >= deadline:
                raise RuntimeError(f"Arm drive did not reach stow waypoint {i + 1}.")
            await app.next_update_async()
    print("[WARD] Travel pose reached. The articulation drives are holding the targets.")


def report_result(task):
    """Report asynchronous failures in the Script Editor console."""
    try:
        task.result()
    except (RuntimeError, ValueError) as exc:
        print(f"[WARD] Stow stopped: {exc}")


def main():
    """Schedule the script once on Isaac Sim's existing event loop."""
    existing = getattr(builtins, STOW_TASK, None)
    if existing is not None and not existing.done():
        print("[WARD] An arm stow is already running.")
        return
    task = asyncio.ensure_future(stow_arms())
    setattr(builtins, STOW_TASK, task)
    task.add_done_callback(report_result)


if __name__ == "__main__":
    main()
