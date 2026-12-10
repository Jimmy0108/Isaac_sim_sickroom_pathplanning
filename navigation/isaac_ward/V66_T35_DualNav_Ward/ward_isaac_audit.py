"""Read-only USD audit for the new ward. Run in the Isaac Sim Script Editor."""

import hashlib
import json
import math
import os
from pathlib import Path

from ward_motion import MotionLimits

PROFILE_NAME = "ward_vehicle_profile.json"
REQUIRED_PLUGINS = (
    "isaacsim.ros2.bridge",
    "isaacsim.core.nodes",
    "isaacsim.robot.wheeled_robots",
    "isaacsim.sensors.physics.nodes",
    "isaacsim.sensors.experimental.physics",
)


def profile_digest(profile):
    raw = json.dumps(profile, sort_keys=True, separators=(",", ":"), allow_nan=False)
    return hashlib.sha256(raw.encode()).hexdigest()


def load_profile(path):
    profile = json.loads(Path(path).read_text(encoding="utf-8"))
    required = {
        "scene_id", "articulation_prim", "base_prim", "left_joint_prim", "right_joint_prim",
        "left_joint", "right_joint", "left_sign", "right_sign", "base_front_sign", "wheel_radius_m",
        "wheel_track_m", "footprint_xy_m", "lidar_prim", "lidar_frame", "scan_beams",
        "scan_min_range_m", "scan_max_range_m", "max_v", "max_w",
    }
    if not isinstance(profile, dict) or profile.get("schema_version") != 1:
        raise ValueError("vehicle profile schema_version must be 1")
    if missing := required.difference(profile):
        raise ValueError(f"missing vehicle profile values: {', '.join(sorted(missing))}")
    MotionLimits.from_profile(profile)
    for name in ("articulation_prim", "base_prim", "left_joint_prim", "right_joint_prim", "lidar_prim"):
        path = profile[name]
        if not isinstance(path, str) or not path.startswith("/") or path == "/" or "REPLACE_ME" in path:
            raise ValueError(f"{name} must be an absolute USD prim path")
    if profile.get("robot_prim") and (
        not isinstance(profile["robot_prim"], str) or not profile["robot_prim"].startswith("/")
        or profile["robot_prim"] in ("/", "/World")
    ):
        raise ValueError("robot_prim must be an absolute USD path to the robot subtree")
    for name in ("scene_id", "left_joint", "right_joint"):
        if not isinstance(profile[name], str) or not profile[name].strip():
            raise ValueError(f"{name} must be nonempty")
    if profile["left_joint"] == profile["right_joint"]:
        raise ValueError("drive joint names must be distinct")
    if profile["left_joint_prim"] == profile["right_joint_prim"]:
        raise ValueError("drive joint prims must be distinct")
    for name in ("left_sign", "right_sign", "base_front_sign"):
        if type(profile[name]) is not int or profile[name] not in (-1, 1):
            raise ValueError(f"{name} must be -1 or 1")
    for name in ("wheel_radius_m", "wheel_track_m", "scan_max_range_m", "max_v", "max_w"):
        if type(profile[name]) not in (int, float) or not math.isfinite(profile[name]) or profile[name] <= 0:
            raise ValueError(f"{name} must be finite and positive")
    if not 0 <= profile["scan_min_range_m"] < profile["scan_max_range_m"]:
        raise ValueError("scan ranges must satisfy 0 <= min < max")
    if type(profile["scan_beams"]) is not int or not 32 <= profile["scan_beams"] <= 1800:
        raise ValueError("scan_beams must be an integer between 32 and 1800")
    if profile["lidar_frame"] != "laser":
        raise ValueError("lidar_frame must be laser")
    points = profile["footprint_xy_m"]
    if len(points) < 3 or any(len(p) != 2 or not all(map(math.isfinite, p)) for p in points):
        raise ValueError("footprint_xy_m must have at least three finite XY vertices")
    for a, b, c in zip(points, points[1:] + points[:1], points[2:] + points[:2]):
        if ((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) <= 1e-9:
            raise ValueError("footprint_xy_m must be a strictly convex counterclockwise polygon")
        if (b[0] - a[0]) * -a[1] - (b[1] - a[1]) * -a[0] < 0:
            raise ValueError("footprint_xy_m must contain the base origin")
    return profile


def composition_issues(stage):
    blocking, inactive = [], []
    for problem in stage.GetCompositionErrors():
        site = getattr(problem, "rootSite", None)
        path = getattr(site, "path", None)
        prim = stage.GetPrimAtPath(path) if path is not None and path.IsPrimPath() else None
        (inactive if prim and not prim.IsActive() else blocking).append(str(problem))
    return blocking, inactive


def audit(stage, profile=None):
    """Read USD and extension metadata. Unknown live quantities remain pending."""
    import omni.kit.app
    from pxr import Gf, UsdGeom, UsdPhysics

    items = []

    def report(name, ok, detail, required=True):
        result = "PASS" if ok else ("FAIL" if required else "WARN")
        items.append(dict(check=name, result=result, detail=detail))
        print(f"[WARD AUDIT] {result} {name} | {detail}")

    unresolved, inactive = composition_issues(stage)
    report("usd_composition", not unresolved, unresolved or "active USD references resolve")
    if inactive:
        report("inactive_usd_references", False, inactive, required=False)

    prims = list(stage.Traverse())
    physics_scenes = [str(p.GetPath()) for p in prims if p.IsA(UsdPhysics.Scene)]
    roots = [str(p.GetPath()) for p in prims if p.HasAPI(UsdPhysics.ArticulationRootAPI)]
    revolute = [str(p.GetPath()) for p in prims if p.IsA(UsdPhysics.RevoluteJoint)]
    colliders = [str(p.GetPath()) for p in prims if p.HasAPI(UsdPhysics.CollisionAPI)]
    cameras = [str(p.GetPath()) for p in prims if p.IsA(UsdGeom.Camera)]
    sensors = [str(p.GetPath()) for p in prims
               if p.GetTypeName() in ("IsaacRaycastSensor", "OmniLidar")]
    report("physics_scene", bool(physics_scenes), physics_scenes)
    report("articulation_candidates", bool(roots), roots)
    report("revolute_joint_candidates", len(revolute) >= 2, revolute)
    report("collision_geometry", bool(colliders), f"{len(colliders)} collision prims")
    report("sensor_candidates", bool(sensors), sensors, required=False)
    report("camera_candidates", bool(cameras), cameras, required=False)
    units = UsdGeom.GetStageMetersPerUnit(stage)
    up = UsdGeom.GetStageUpAxis(stage)
    report("units_and_axis", math.isclose(units, 1., abs_tol=1e-8) and up == "Z",
           f"{units:g} m/unit, {up} up (expected metres, Z up)")
    manager = omni.kit.app.get_app().get_extension_manager()
    for extension in REQUIRED_PLUGINS:
        report("extension", manager.is_extension_enabled(extension), extension)
    actuators = []
    for p in prims:
        kind = p.GetAttribute("node:type")
        if not kind or not str(kind.Get()).endswith("ArticulationController"):
            continue
        if str(p.GetPath()).startswith("/World/WardROS/"):
            continue
        rel = p.GetRelationship("inputs:targetPrim")
        attr = p.GetAttribute("inputs:robotPath")
        targets = [str(x) for x in rel.GetTargets()] if rel else []
        if attr and attr.Get():
            targets.append(str(attr.Get()))
        actuators.append(dict(path=str(p.GetPath()), targets=targets))

    mass_entries = []
    for p in prims:
        if not p.HasAPI(UsdPhysics.MassAPI):
            continue
        mass = UsdPhysics.MassAPI(p)
        center = mass.GetCenterOfMassAttr()
        center_value = center.Get() if center.HasAuthoredValueOpinion() else None
        weight = mass.GetMassAttr()
        density = mass.GetDensityAttr()
        weight_value = weight.Get() if weight.HasAuthoredValueOpinion() else None
        density_value = density.Get() if density.HasAuthoredValueOpinion() else None
        mass_entries.append({
            "prim": str(p.GetPath()),
            "mass_kg_authored": weight_value if weight_value is not None and math.isfinite(weight_value) else None,
            "density_kg_m3_authored": density_value if density_value is not None and math.isfinite(density_value) else None,
            "center_of_mass_local_authored": (list(center_value) if center_value is not None and
                                              all(map(math.isfinite, center_value)) else None),
        })
    xform = UsdGeom.XformCache()
    joint_records = {}
    for path in revolute:
        p = stage.GetPrimAtPath(path)
        joint = UsdPhysics.RevoluteJoint(p)
        body0, body1 = joint.GetBody0Rel().GetTargets(), joint.GetBody1Rel().GetTargets()
        body = body0 or body1
        local = joint.GetLocalPos0Attr().Get() if body0 else joint.GetLocalPos1Attr().Get()
        position = None
        if body and stage.GetPrimAtPath(body[0]) and local is not None:
            position = list(xform.GetLocalToWorldTransform(
                stage.GetPrimAtPath(body[0])).Transform(Gf.Vec3d(*local)))
        joint_records[path] = {
            "axis": str(joint.GetAxisAttr().Get()),
            "body0": [str(item) for item in body0],
            "body1": [str(item) for item in body1],
            "anchor_world_stage_units": position,
        }
    result = {
        "schema_version": 1,
        "stage": stage.GetRootLayer().identifier,
        "checks": items,
        "scene_profile": profile,
        "measurements": {},
        "scene_candidates": {
            "physics_scenes": physics_scenes, "articulation_roots": roots, "joints": joint_records,
            "colliders": colliders, "lidars": sensors, "cameras": cameras, "motor_writers": actuators,
            "mass_properties": mass_entries,
        },
        "legacy_v66_reference": {
            "wheel_radius_m": .08, "wheel_track_m": .4769668332689978,
            "envelope_xyz_m": [.898, .5698, .444],
            "source": "docs/PARAMETERS.md (prior geometry; comparison only)",
        },
        "runtime_pending": [
            "measured rigid-body mass/center of mass after USD/PhysX resolves density and defaults",
            "ground contact and correct positive forward and positive yaw",
            "laser alignment and zero self hits during stationary rotation",
            "clock/TF and remote stop verification",
        ],
    }
    if profile is None:
        report("vehicle_profile", False, f"Supply {PROFILE_NAME}; candidates above are suggestions.")
        return result

    robot_paths = (profile["articulation_prim"], profile["base_prim"])
    conflicts = [entry for entry in actuators if not entry["targets"] or any(
        (target == robot or target.startswith(robot + "/") or robot.startswith(target + "/"))
        for target in entry["targets"] for robot in robot_paths
    )]
    report("old_motor_writers", not conflicts, conflicts)

    def prim(key):
        return stage.GetPrimAtPath(profile[key])

    root = prim("articulation_prim")
    base = prim("base_prim")
    lidar = prim("lidar_prim")
    report("articulation", bool(root and root.HasAPI(UsdPhysics.ArticulationRootAPI)), profile["articulation_prim"])
    report("base", bool(base and base.HasAPI(UsdPhysics.RigidBodyAPI)), profile["base_prim"])
    if profile.get("robot_prim"):
        scope = prim("robot_prim")
        report("robot_scope", bool(scope and root and base and root.GetPath().HasPrefix(scope.GetPath())
                                   and base.GetPath().HasPrefix(scope.GetPath())
                                   and all(path == str(scope.GetPath()) or path.startswith(str(scope.GetPath()) + "/")
                                           for path in (profile["left_joint_prim"], profile["right_joint_prim"]))),
               profile["robot_prim"])
    for side in ("left", "right"):
        joint = prim(f"{side}_joint_prim")
        revolute_joint = UsdPhysics.RevoluteJoint(joint) if joint else None
        name_attr = joint.GetAttribute("isaac:nameOverride") if joint else None
        usd_name = (name_attr.Get() if name_attr else None) or (joint.GetName() if joint else None)
        report(f"{side}_wheel_joint", bool(revolute_joint and usd_name == profile[f"{side}_joint"]),
               f"{profile[f'{side}_joint_prim']} | USD/ROS name={usd_name} | sign={profile[f'{side}_sign']}")
        if revolute_joint:
            joint_drive = UsdPhysics.DriveAPI(joint, "angular")
            report(f"{side}_wheel_drive", bool(joint_drive), f"angular drive on {joint.GetPath()}")
            print(f"[WARD AUDIT] INFO {side} axis={revolute_joint.GetAxisAttr().Get()} "
                  f"body0={revolute_joint.GetBody0Rel().GetTargets()} body1={revolute_joint.GetBody1Rel().GetTargets()}")
    measurements = result["measurements"]
    front_sign = profile["base_front_sign"]
    drive_records = [joint_records.get(profile[f"{side}_joint_prim"]) for side in ("left", "right")]
    if base and all(record and record["anchor_world_stage_units"] for record in drive_records):
        inverse_base = xform.GetLocalToWorldTransform(base).GetInverse()
        centers = [list(inverse_base.Transform(Gf.Vec3d(*record["anchor_world_stage_units"])))
                   for record in drive_records]
        for center in centers:
            center[0] *= front_sign
            center[1] *= front_sign
        measurements["wheel_joint_anchors_base_m"] = centers
        track = centers[0][1] - centers[1][1]
        measurements["wheel_track_m"] = track
        report("wheel_track_and_side", track > 0 and math.isclose(
                   track, profile["wheel_track_m"], abs_tol=.01, rel_tol=.05),
               f"measured {track:.4f} m, configured {profile['wheel_track_m']:.4f} m; expected left +Y")
    else:
        report("wheel_track_and_side", False, "wheel center anchors unavailable")
    if base:
        # Explicit robot_prim handles USDs with a chassis articulation-root link and sibling wheels.
        common = os.path.commonpath([*robot_paths, profile["left_joint_prim"],
                                     profile["right_joint_prim"]]).replace(chr(92), "/")
        robot_scope = profile.get("robot_prim") or (common if common not in ("/", "/World") else robot_paths[0])
        box_cache = UsdGeom.BBoxCache(xform.GetTime(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.proxy,
                                                     UsdGeom.Tokens.render, UsdGeom.Tokens.guide])
        extents = []
        radius_measured = {}
        for p in prims:
            if not str(p.GetPath()).startswith(robot_scope + "/") or not p.HasAPI(UsdPhysics.CollisionAPI):
                continue
            if not UsdPhysics.CollisionAPI(p).GetCollisionEnabledAttr().Get():
                continue
            bounds = box_cache.ComputeRelativeBound(p, base).ComputeAlignedRange()
            if not bounds.IsEmpty():
                lo, hi = list(bounds.GetMin()), list(bounds.GetMax())
                if front_sign < 0:
                    lo, hi = [-hi[0], -hi[1], lo[2]], [-lo[0], -lo[1], hi[2]]
                extents.append(dict(prim=str(p.GetPath()), lo_m=lo, hi_m=hi))
            if p.IsA(UsdGeom.Cylinder):
                collider_radius = UsdGeom.Cylinder(p).GetRadiusAttr().Get()
                if collider_radius is None:
                    continue
                for side, record in zip(("left", "right"), drive_records):
                    if record and any(str(p.GetPath()).startswith(path + "/")
                                      for path in record["body1"]):
                        scale = Gf.Transform(xform.GetLocalToWorldTransform(p)).GetScale()
                        if max(scale) - min(scale) < 1e-5:
                            radius_measured[side] = abs(float(collider_radius * scale[0]))
        measurements["collider_bounds_base_m"] = extents
        if extents:
            lo = [min(item["lo_m"][axis] for item in extents) for axis in range(3)]
            hi = [max(item["hi_m"][axis] for item in extents) for axis in range(3)]
            measurements["collision_envelope_xyz_m"] = [high - low for low, high in zip(lo, hi)]
            poly = profile["footprint_xy_m"]
            corners = [(x, y) for x in (lo[0], hi[0]) for y in (lo[1], hi[1])]
            contained = all(
                (b[0]-a[0])*(y-a[1]) - (b[1]-a[1])*(x-a[0])
                >= -.01*math.hypot(b[0]-a[0], b[1]-a[1])
                for x, y in corners for a, b in zip(poly, poly[1:] + poly[:1])
            )
            report("collision_envelope", contained, f"base bounds min={lo}, max={hi}; footprint covers XY")
        else:
            report("collision_envelope", False, f"no enabled bounded colliders under {robot_scope}")
        measurements["cylinder_radius_m"] = radius_measured
        for side in ("left", "right"):
            radius = radius_measured.get(side)
            valid = radius is not None and math.isclose(radius, profile["wheel_radius_m"], rel_tol=.05)
            report(f"{side}_wheel_radius", valid,
                   f"measured {radius} m, configured {profile['wheel_radius_m']} m; a missing cylinder radius requires manual measurement",
                   required=radius is not None)

    report("lidar_mount", bool(lidar and lidar.GetPath().HasPrefix(base.GetPath()) and
                             lidar.GetPath() != base.GetPath()) if base else False,
           profile["lidar_prim"])
    if lidar:
        offsets = lidar.GetAttribute("rayTimeOffsets")
        report("lidar_type_and_sweep", lidar.GetTypeName() in ("IsaacRaycastSensor", "Xform")
               and not (offsets and offsets.Get()), f"{lidar.GetTypeName()} | expected full instantaneous sweep")
    print("[WARD AUDIT] PENDING wheel radius/track and left/right signs must match measured drive geometry.")
    print("[WARD AUDIT] PENDING verify contact, no self-hits, +v/+w and stationary rotation against a wall.")
    return result


def bundle_dir():
    explicit = os.environ.get("WARD_BUNDLE_DIR")
    if explicit:
        return Path(explicit).expanduser().resolve()
    path = globals().get("__file__")
    if path:
        return Path(path).resolve().parent
    raise RuntimeError("Open the source by its real path or set WARD_BUNDLE_DIR.")


def main():
    import omni.usd
    stage = omni.usd.get_context().get_stage()
    if stage is None:
        raise RuntimeError("Open the copied ward stage first.")
    path = bundle_dir() / PROFILE_NAME
    profile = load_profile(path) if path.is_file() else None
    result = audit(stage, profile)
    output = path.with_name("ward_vehicle_audit.json")
    output.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    print(f"[WARD AUDIT] Wrote {output}")


if __name__ == "__main__":
    main()
