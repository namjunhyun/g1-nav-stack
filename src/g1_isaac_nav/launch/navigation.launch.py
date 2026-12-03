"""Launch FAST-LIO, map localization, and the Nav2 stack for G1."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("g1_isaac_nav")
    nav2_share = get_package_share_directory("nav2_bringup")
    default_params = os.path.join(package_share, "config", "nav2.yaml")
    default_fast_lio_params = os.path.join(package_share, "config", "fast_lio.yaml")
    default_map = os.path.join(package_share, "maps", "g1_factory.yaml")
    default_rviz = os.path.join(nav2_share, "rviz", "nav2_default_view.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    fast_lio_params_file = LaunchConfiguration("fast_lio_params_file")
    map_file = LaunchConfiguration("map")
    use_rviz = LaunchConfiguration("rviz")
    common_parameters = [params_file, {"use_sim_time": use_sim_time}]

    lidar_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_lidar_static_tf",
        output="screen",
        arguments=[
            "--x", "0.0", "--y", "0.0", "--z", "0.4602",
            "--roll", "0.0", "--pitch", "0.0", "--yaw", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "lidar_link",
        ],
    )
    fast_lio = Node(
        package="spark_fast_lio",
        executable="spark_lio_mapping",
        name="fast_lio",
        output="screen",
        parameters=[fast_lio_params_file, {"use_sim_time": use_sim_time}],
        remappings=[
            ("lidar", "/lidar/points"),
            ("imu", "/imu/data"),
            ("odometry", "/odom"),
        ],
    )
    map_server = Node(
        package="nav2_map_server",
        executable="map_server",
        name="map_server",
        output="screen",
        parameters=[params_file, {"use_sim_time": use_sim_time, "yaml_filename": map_file}],
    )
    amcl = Node(
        package="nav2_amcl",
        executable="amcl",
        name="amcl",
        output="screen",
        parameters=common_parameters,
    )
    localization_manager = Node(
        package="nav2_lifecycle_manager",
        executable="lifecycle_manager",
        name="lifecycle_manager_localization",
        output="screen",
        parameters=[{"use_sim_time": use_sim_time, "autostart": True, "node_names": ["map_server", "amcl"]}],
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
            DeclareLaunchArgument("params_file", default_value=default_params),
            DeclareLaunchArgument("fast_lio_params_file", default_value=default_fast_lio_params),
            DeclareLaunchArgument("map", default_value=default_map),
            DeclareLaunchArgument("rviz", default_value="true"),
            lidar_static_tf,
            fast_lio,
            map_server,
            amcl,
            localization_manager,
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
