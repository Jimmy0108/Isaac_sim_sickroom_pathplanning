"""Apply temporary ward caster and physics settings before pressing Play."""

import builtins
import math
from types import SimpleNamespace

import omni.timeline
import omni.usd
from pxr import PhysxSchema, Sdf, Usd, UsdPhysics


ENABLE = True
PHYSICS_HZ = 180
SWIVEL_MAX_RAD_S = 45.0
SWIVEL_ARMATURE_KG_M2 = 0.005
OVERRIDE_NAME = "_ward_caster_stability"
CASTER_NAMES = ("front_left", "front_right", "rear_left", "rear_right")
FLOOR_PATH = "/World/Colider_01/floor"


def swivel_joints(stage, profile):
    chassis = Sdf.Path(profile["articulation_prim"])
    root = chassis.GetParentPath()
    joints = []
    for location in CASTER_NAMES:
        name = f"{location}_caster_swivel"
        joint = UsdPhysics.RevoluteJoint.Get(stage, root.AppendPath(f"{name}_link/{name}_joint"))
        if (not joint or joint.GetAxisAttr().Get() != "Z"
                or joint.GetBody0Rel().GetTargets() != [chassis]
                or joint.GetPrim().HasAPI(UsdPhysics.DriveAPI, "angular")):
            raise RuntimeError(f"Could not verify the passive steering joint for {location}")
        joints.append(joint.GetPrim())
    return joints


def set_swivel_physics(prim):
    """Add joint inertia and limit only the passive steering axis."""
    axis_api = getattr(PhysxSchema, "PhysxJointAxisAPI", None)
    if axis_api is not None:
        api = axis_api.Apply(prim, "angular")
    else:
        api = PhysxSchema.PhysxJointAPI.Apply(prim)
    values = (
        (api.CreateArmatureAttr(), SWIVEL_ARMATURE_KG_M2),
        (api.CreateMaxJointVelocityAttr(), math.degrees(SWIVEL_MAX_RAD_S)),
    )
    for attribute, value in values:
        if not attribute.Set(value) or not math.isclose(attribute.Get(), value, rel_tol=1e-5):
            raise RuntimeError(f"Could not set {attribute.GetName()} at {prim.GetPath()}")


def remove_override(override):
    paths = override.stage.GetSessionLayer().subLayerPaths
    if override.layer.identifier in paths:
        paths.remove(override.layer.identifier)
    # The earlier version temporarily capped the manual panel speed.
    if hasattr(override, "original_motion"):
        override.runtime.motion = override.original_motion


def clear_settings(stage):
    """Remove this stage's temporary settings, if installed."""
    override = getattr(builtins, OVERRIDE_NAME, None)
    if override is not None and override.stage == stage:
        remove_override(override)
        delattr(builtins, OVERRIDE_NAME)


def apply_settings(stage, profile, motion):
    previous = getattr(builtins, OVERRIDE_NAME, None)
    if not ENABLE:
        clear_settings(stage)
        print("[WARD STABILITY] Temporary settings removed.")
        return

    scene = UsdPhysics.Scene.Get(stage, "/PhysicsScene")
    if not scene:
        raise RuntimeError("Could not find /PhysicsScene in the ward.")
    joints = swivel_joints(stage, profile)
    layer = Sdf.Layer.CreateAnonymous("ward_caster_stability.usda")
    paths = stage.GetSessionLayer().subLayerPaths
    paths.insert(0, layer.identifier)
    try:
        with Usd.EditContext(stage, layer):
            physics = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
            attr = physics.CreateTimeStepsPerSecondAttr()
            if not attr.Set(PHYSICS_HZ) or attr.Get() != PHYSICS_HZ:
                raise RuntimeError("Could not set PhysicsScene Time Steps Per Second.")
            for prim in joints:
                set_swivel_physics(prim)
    except Exception:
        paths.remove(layer.identifier)
        raise
    if previous is not None:
        remove_override(previous)
    setattr(builtins, OVERRIDE_NAME, SimpleNamespace(stage=stage, layer=layer))
    floor = UsdPhysics.CollisionAPI.Get(stage, FLOOR_PATH)
    floor_enabled = bool(floor and floor.GetPrim().IsActive() and floor.GetCollisionEnabledAttr().Get())
    print(
        f"[WARD STABILITY] {PHYSICS_HZ} Hz | "
        f"panel {motion.max_v:.2f} m/s, {motion.max_w:.2f} rad/s"
    )
    print(
        f"[WARD STABILITY] Four passive steering joints: armature {SWIVEL_ARMATURE_KG_M2:g} kg*m^2, "
        f"velocity guard {SWIVEL_MAX_RAD_S:g} rad/s. Floor collision: {floor_enabled}"
    )


def main():
    stage = omni.usd.get_context().get_stage()
    runtime = getattr(builtins, "_ward_isaac_runtime", None)
    if not stage or stage.GetRootLayer().GetDisplayName() != "Ward_CustomRobot_v3.usd":
        raise RuntimeError("Open Ward_CustomRobot_v3.usd first.")
    if not omni.timeline.get_timeline_interface().is_stopped() or runtime is None or runtime.stage != stage:
        raise RuntimeError("With the timeline stopped, run the ward launcher before this script.")
    apply_settings(stage, runtime.profile, runtime.motion)


if __name__ == "__main__":
    main()
