"""Launch FAST-LIO + live SLAM + Nav2 for the real G1 (no prebuilt map).

RViz waypoint (2D Nav Goal) -> Nav2 plans against the live slam_toolbox map
-> velocity_smoother publishes /cmd_vel -> nav2_loco_bridge.py on the Jetson
turns that into real loco_client.Move() calls.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("g1_isaac_nav")
    default_nav_params = os.path.join(package_share, "config", "nav2_real.yaml")
    default_mapping_launch = os.path.join(package_share, "launch", "mapping_real.launch.py")

    nav_params = LaunchConfiguration("nav_params_file")
    common_parameters = [nav_params, {"use_sim_time": False}]

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(default_mapping_launch),
        launch_arguments={"rviz": "true"}.items(),
    )
    planner = Node(
        package="nav2_planner",
        executable="planner_server",
        name="planner_server",
        output="screen",
        parameters=common_parameters,
    )
    controller = Node(
        package="nav2_controller",
        executable="controller_server",
        name="controller_server",
        output="screen",
        parameters=common_parameters,
        remappings=[("cmd_vel", "cmd_vel_nav")],
    )
    smoother = Node(
        package="nav2_smoother",
        executable="smoother_server",
        name="smoother_server",
        output="screen",
        parameters=common_parameters,
    )
    behaviors = Node(
        package="nav2_behaviors",
        executable="behavior_server",
        name="behavior_server",
        output="screen",
        parameters=common_parameters,
        remappings=[("cmd_vel", "cmd_vel_nav")],
    )
    navigator = Node(
        package="nav2_bt_navigator",
        executable="bt_navigator",
        name="bt_navigator",
        output="screen",
        parameters=common_parameters,
    )
    velocity_smoother = Node(
        package="nav2_velocity_smoother",
        executable="velocity_smoother",
        name="velocity_smoother",
        output="screen",
        parameters=common_parameters,
        remappings=[("cmd_vel", "cmd_vel_nav"), ("cmd_vel_smoothed", "cmd_vel")],
    )
    navigation_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_navigation",
        output="screen",
        parameters=[
            {
                "use_sim_time": False,
                "autostart": True,
                "node_names": [
                    "controller_server",
                    "smoother_server",
                    "planner_server",
                    "behavior_server",
                    "velocity_smoother",
                    "bt_navigator",
                ],
            }
        ],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("nav_params_file", default_value=default_nav_params),
            mapping,
            planner,
            controller,
            smoother,
            behaviors,
            navigator,
            velocity_smoother,
            TimerAction(period=5.0, actions=[navigation_manager]),
        ]
    )
