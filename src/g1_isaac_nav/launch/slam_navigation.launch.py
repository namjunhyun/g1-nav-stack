"""Launch FAST-LIO, live SLAM, and Nav2 without a prebuilt occupancy map."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("g1_isaac_nav")
    nav2_share = get_package_share_directory("nav2_bringup")
    default_nav_params = os.path.join(package_share, "config", "nav2.yaml")
    default_mapping_launch = os.path.join(package_share, "launch", "mapping.launch.py")
    default_rviz = os.path.join(nav2_share, "rviz", "nav2_default_view.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    nav_params = LaunchConfiguration("nav_params_file")
    use_rviz = LaunchConfiguration("rviz")
    common_parameters = [nav_params, {"use_sim_time": use_sim_time}]

    mapping = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(default_mapping_launch),
        launch_arguments={"use_sim_time": use_sim_time, "rviz": "false"}.items(),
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
                "use_sim_time": use_sim_time,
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
    rviz = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": use_sim_time}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("nav_params_file", default_value=default_nav_params),
            DeclareLaunchArgument("rviz", default_value="true"),
            mapping,
            planner,
            controller,
            smoother,
            behaviors,
            navigator,
            velocity_smoother,
            TimerAction(period=5.0, actions=[navigation_manager]),
            rviz,
        ]
    )
