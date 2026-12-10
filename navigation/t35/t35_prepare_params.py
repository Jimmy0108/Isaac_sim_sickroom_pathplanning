"""Generate dedicated Humble configurations using installed package defaults."""

import argparse
import json
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_path
from ward_control import NAV2_GOAL_XY_TOLERANCE_M, NAV2_GOAL_YAW_TOLERANCE_RAD

BUNDLE = Path(__file__).resolve().parent


def read(package, path):
    return yaml.safe_load((get_package_share_path(package) / path).read_text())


def write(output, filename, data):
    path = output / filename
    path.write_text(yaml.safe_dump(data, sort_keys=False), encoding="utf-8")
    print(path, flush=True)


def prepare(output, vehicle):
    slam = read("slam_toolbox", "config/mapper_params_online_async.yaml")
    slam["slam_toolbox"]["ros__parameters"].update(
        use_sim_time=True, odom_frame="odom", map_frame="map", base_frame="base_link",
        scan_topic="/scan", resolution=.05, map_update_interval=2.,
        scan_queue_size=4,  # Allow scan timestamps to catch up with wheel TF delivery.
        minimum_travel_distance=.10, minimum_travel_heading=.12,
    )
    write(output, "v66_slam.yaml", slam)

    nav = read("nav2_bringup", "params/nav2_params.yaml")
    nav["amcl"]["ros__parameters"].update(
        use_sim_time=True, base_frame_id="base_link", odom_frame_id="odom",
        global_frame_id="map", scan_topic="/scan", set_initial_pose=False,
    )
    nav["map_server"]["ros__parameters"]["use_sim_time"] = True
    planner = nav["planner_server"]["ros__parameters"]
    planner["planner_plugins"] = ["GridBased"]
    planner["GridBased"] = {
        "plugin": "nav2_smac_planner/SmacPlanner2D",
        "tolerance": .05, "allow_unknown": False, "use_final_approach_orientation": False,
    }
    max_v = min(.18, float(vehicle["max_v"])) if vehicle else .18
    max_w = min(.45, float(vehicle["max_w"])) if vehicle else .45
    controller = nav["controller_server"]["ros__parameters"]
    controller.update(controller_frequency=10., odom_topic="/odom")
    controller["progress_checker"].update(required_movement_radius=.10, movement_time_allowance=18.)
    controller["general_goal_checker"].update(
        xy_goal_tolerance=NAV2_GOAL_XY_TOLERANCE_M,
        yaw_goal_tolerance=NAV2_GOAL_YAW_TOLERANCE_RAD,
    )
    controller["FollowPath"] = {
        "plugin": "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
        "desired_linear_vel": min(.15, max_v),
        "lookahead_dist": .45,
        "use_velocity_scaled_lookahead_dist": False,
        "min_approach_linear_velocity": min(.04, max_v),
        "rotate_to_heading_angular_vel": min(.35, max_w),
        "max_angular_accel": .8,
        "use_rotate_to_heading": True,
        "allow_reversing": False,
        "use_collision_detection": True,
        "transform_tolerance": .25,
    }
    footprint = vehicle["footprint_xy_m"] if vehicle else [
        [.449, .2849], [.449, -.2849], [-.449, -.2849], [-.449, .2849],
    ]
    for name, frame in (("local_costmap", "odom"), ("global_costmap", "map")):
        costmap = nav[name][name]["ros__parameters"]
        # Humble's controller uses the local costmap tolerance for the path endpoint TF.
        costmap.update(global_frame=frame, robot_base_frame="base_link",
                       transform_tolerance=.50 if name == "local_costmap" else .35)
        costmap.pop("robot_radius", None)
        costmap["footprint"] = json.dumps(footprint, allow_nan=False)
        costmap["footprint_padding"] = .04
    nav["velocity_smoother"]["ros__parameters"].update(
        max_velocity=[max_v, 0., max_w], min_velocity=[-max_v, 0., -max_w],
        max_accel=[.30, 0., .8], max_decel=[-.50, 0., -.8],
    )
    nav["behavior_server"]["ros__parameters"].update(
        max_rotational_vel=min(.40, max_w),
        min_rotational_vel=min(.20, max_w), rotational_acc_lim=.8,
    )
    write(output, "v66_nav2.yaml", nav)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--vehicle-profile", type=Path)
    parser.add_argument("--output", type=Path, default=BUNDLE)
    args = parser.parse_args()
    vehicle = json.loads(args.vehicle_profile.read_text(encoding="utf-8-sig")) if args.vehicle_profile else None
    args.output.mkdir(parents=True, exist_ok=True)
    prepare(args.output, vehicle)


if __name__ == "__main__":
    main()
