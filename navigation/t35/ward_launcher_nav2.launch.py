"""Launch Humble Nav2 with its velocity output isolated from the motor topic."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import RewrittenYaml


def generate_launch_description():
    configured = ParameterFile(RewrittenYaml(
        source_file=LaunchConfiguration("params_file"),
        param_rewrites={"use_sim_time": "true"},
        convert_types=True,
    ), allow_substs=True)
    nav_command = "/ward/cmd_vel/nav2"
    nav_nodes = (
        ("nav2_controller", "controller_server", [("cmd_vel", "cmd_vel_nav")]),
        ("nav2_smoother", "smoother_server", []),
        ("nav2_planner", "planner_server", []),
        ("nav2_behaviors", "behavior_server", [("cmd_vel", nav_command)]),
        ("nav2_bt_navigator", "bt_navigator", []),
        ("nav2_waypoint_follower", "waypoint_follower", []),
        ("nav2_velocity_smoother", "velocity_smoother",
         [("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", nav_command)]),
    )
    nodes = [
        Node(package=package, executable=name, name=name, output="screen",
             parameters=[configured], remappings=remappings)
        for package, name, remappings in nav_nodes
    ]
    lifecycle = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", output="screen",
        parameters=[{"use_sim_time": True, "autostart": True,
                     "node_names": [name for _, name, _ in nav_nodes]}],
    )
    return LaunchDescription([DeclareLaunchArgument("params_file"), *nodes, lifecycle])
