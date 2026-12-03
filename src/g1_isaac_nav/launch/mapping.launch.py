"""Launch FAST-LIO odometry and slam_toolbox occupancy mapping for G1."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    package_share = get_package_share_directory("g1_isaac_nav")
    slam_share = get_package_share_directory("slam_toolbox")
    nav2_share = get_package_share_directory("nav2_bringup")
    default_params = os.path.join(package_share, "config", "slam_toolbox.yaml")
    default_fast_lio_params = os.path.join(package_share, "config", "fast_lio.yaml")
    default_rviz = os.path.join(nav2_share, "rviz", "nav2_default_view.rviz")

    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    fast_lio_params_file = LaunchConfiguration("fast_lio_params_file")
    use_rviz = LaunchConfiguration("rviz")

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
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "online_async_launch.py")),
        launch_arguments={
            "use_sim_time": use_sim_time,
            "slam_params_file": params_file,
            "autostart": "true",
        }.items(),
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
            DeclareLaunchArgument("rviz", default_value="true"),
            lidar_static_tf,
            fast_lio,
            slam,
            rviz,
        ]
    )
