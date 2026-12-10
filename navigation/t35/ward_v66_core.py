"""ROS-independent input adaptation for the pinned V66 2.4 planner and tracker."""

from dataclasses import asdict, dataclass
from pathlib import Path
import hashlib
import json
import math
import sys
import time

import numpy as np


CORE_DIR = Path(__file__).resolve().parent / "v66_24"
# The upstream single-directory bundle imports sibling modules by plain name.
sys.path.insert(0, str(CORE_DIR))
from amr_planner_core import Config, Grid, plan
from path_smoothing import smooth_samples
from rpp_core import RPP
from slam_core import compose, inverse, transform, wrap
from tracking_safety import rotation_sweep_clear


BASELINE = "v66-nav-2.4-fast-planning"
# The 2D LiDAR and RealSense are front-mounted, so reverse travel costs more.
T35_REVERSE_MULTIPLIER = 2.5


def verify_baseline():
    manifest = json.loads((CORE_DIR / "RELEASE_MANIFEST_2_4.json").read_text(encoding="utf-8-sig"))
    if manifest["release"] != BASELINE:
        raise ValueError(f"Unexpected V66 release {manifest['release']}")
    for path in CORE_DIR.iterdir():
        if path.suffix not in (".py", ".json") or path.name.startswith("RELEASE_MANIFEST"):
            continue
        if hashlib.sha256(path.read_bytes()).hexdigest() != manifest["runtime_sha256"].get(path.name):
            raise ValueError(f"V66 baseline hash mismatch: {path.name}")


def load_profile(path):
    vehicle = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if vehicle.get("schema_version") != 1 or not vehicle.get("scene_id"):
        raise ValueError("Expected ward vehicle profile schema_version=1 with scene_id")

    def positive(key):
        value = float(vehicle[key])
        if not math.isfinite(value) or value <= 0.:
            raise ValueError(f"Expected positive finite {key}")
        return value

    footprint = np.asarray(vehicle["footprint_xy_m"], dtype=float)
    if (footprint.ndim != 2 or footprint.shape[1] != 2 or len(footprint) < 3
            or not np.isfinite(footprint).all()):
        raise ValueError("Expected footprint_xy_m polygon with at least 3 finite XY points")
    # The original V66 collision checker accepts a centered rectangular footprint.
    length, width = 2. * np.max(np.abs(footprint), axis=0)
    radius, track = positive("wheel_radius_m"), positive("wheel_track_m")
    defaults = json.loads((CORE_DIR / "v66_nav_config.json").read_text(encoding="utf-8-sig"))
    defaults["planner"]["reverse_multiplier"] = T35_REVERSE_MULTIPLIER
    config = Config(**defaults["planner"], length=float(length), width=float(width),
                    wheel_radius=radius, track=track, margin=defaults["margin"])
    config.validate()
    rpp = defaults["rpp"]
    rpp.update(
        max_v=min(rpp["max_v"], positive("max_v")),
        max_w=min(rpp["max_w"], positive("max_w")),
        wheel_radius_m=radius,
        wheel_track_m=track,
    )
    if "wheel_speed_limit_rad_s" in vehicle:
        rpp["wheel_speed_limit_rad_s"] = min(
            rpp["wheel_speed_limit_rad_s"], positive("wheel_speed_limit_rad_s"))
    return vehicle, config, rpp, defaults


def yaw_from_quaternion(q):
    values = np.array([q.x, q.y, q.z, q.w], dtype=float)
    length = np.linalg.norm(values)
    if not math.isfinite(length) or length < 1e-8:
        raise ValueError("Invalid quaternion")
    x, y, z, w = values / length
    return math.atan2(2. * (w*z + x*y), 1. - 2. * (y*y + z*z))


def xy_yaw(translation, rotation):
    pose = np.asarray([translation.x, translation.y, yaw_from_quaternion(rotation)])
    if not np.isfinite(pose).all():
        raise ValueError("Nonfinite planar pose")
    return pose


@dataclass(frozen=True)
class MapSnapshot:
    origin: np.ndarray
    resolution: float
    occupied: np.ndarray

    @classmethod
    def from_message(cls, msg):
        info = msg.info
        data = np.asarray(msg.data).reshape(info.height, info.width)
        if min(data.shape) < 3 or not math.isfinite(info.resolution) or info.resolution <= 0.:
            raise ValueError("Invalid map dimensions or resolution")
        if not np.any(data == 0):
            raise ValueError("No known free cells in map")
        origin = xy_yaw(info.origin.position, info.origin.orientation)
        return cls(origin, info.resolution, data != 0)

    def to_local(self, pose):
        return compose(inverse(self.origin), pose)

    def to_map(self, pose):
        return compose(self.origin, pose)

    def local_points(self, points):
        return transform(points, inverse(self.origin))

    def grid(self, config, live_points):
        occupied = self.occupied.copy()
        if len(live_points):
            cells = np.floor(self.local_points(live_points) / self.resolution).astype(int)
            ends = np.asarray([occupied.shape[1], occupied.shape[0]])
            keep = np.all((cells >= 0) & (cells < ends), axis=1)
            occupied[cells[keep, 1], cells[keep, 0]] = True
        return Grid(occupied, self.resolution, (0., 0.), config)


def project_scan(msg, map_from_laser):
    ranges = np.asarray(msg.ranges, dtype=float)
    valid = np.isfinite(ranges) & (ranges > 0.) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
    angles = msg.angle_min + np.flatnonzero(valid) * msg.angle_increment
    rig = np.column_stack((np.cos(angles), np.sin(angles))) * ranges[valid, None]
    return transform(rig, map_from_laser)


def plan_route(snapshot, config, live_points, start, goal):
    began = time.monotonic()
    grid = snapshot.grid(config, live_points)
    grid_ready = time.monotonic()
    samples, stats = plan(grid, snapshot.to_local(start), snapshot.to_local(goal))
    smoothing_started = time.monotonic()
    samples, stats["smoothing"] = smooth_samples(grid, samples)
    finished = time.monotonic()
    stats["grid_wall_s"] = grid_ready - began
    stats["smoothing_wall_s"] = finished - smoothing_started
    stats["wall_seconds_including_grid"] = finished - began
    return grid, samples, stats


def plan_worker(result, snapshot, config, live_points, start, goal):
    try:
        result.send((True, plan_route(snapshot, config, live_points, start, goal)))
    except Exception as exc:
        result.send((False, str(exc)))
    finally:
        result.close()


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Check V66 2.4 hashes and effective vehicle parameters")
    parser.add_argument("--vehicle-profile", required=True, help="Validated Isaac scene profile JSON")
    args = parser.parse_args()
    verify_baseline()
    vehicle, planner_config, rpp_params, _ = load_profile(args.vehicle_profile)
    print(json.dumps(dict(baseline=BASELINE, scene_id=vehicle["scene_id"],
                          planner=asdict(planner_config), rpp=rpp_params), allow_nan=False))
