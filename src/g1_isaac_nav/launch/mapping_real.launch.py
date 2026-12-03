"""Launch FAST-LIO odometry and slam_toolbox occupancy mapping for the real G1 + Livox MID360."""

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
    default_params = os.path.join(package_share, "config", "slam_toolbox.yaml")
    default_fast_lio_params = os.path.join(package_share, "config", "fast_lio_real.yaml")
    default_rviz = os.path.join(package_share, "config", "g1_real_mapping.rviz")

    params_file = LaunchConfiguration("params_file")
    fast_lio_params_file = LaunchConfiguration("fast_lio_params_file")
    use_rviz = LaunchConfiguration("rviz")
    lidar_topic = LaunchConfiguration("lidar_topic")
    imu_topic = LaunchConfiguration("imu_topic")

    # Real G1 mounting: pelvis(base_link) -> mid360, from g1_29dof.urdf
    # (waist chain + mid360_joint composed, all waist joints at neutral 0).
    # pitch = 0.04014257 rad (~2.3 deg forward tilt). Roll assumed 0 per URDF;
    # verify visually in RViz on first live capture (walls should render vertical).
    lidar_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_lidar_static_tf",
        output="screen",
        # roll=pi: real MID360 is mounted upside-down on this G1 (per prior
        # sim-config author's note + empirical evidence: with roll=0, FAST-LIO
        # heading was consistently offset from true robot-frame heading,
        # observed as Nav2 turning to face the wrong way before walking).
        arguments=[
            "--x", "-0.00368", "--y", "0.00003", "--z", "0.46018",
            # Re-measured 2026-09-01 after the head was tilted so the camera
            # looks forward instead of at the floor. The lidar rides on the
            # same head, so the old figures (roll 3.14159265, pitch 0.04014257,
            # yaw 0.0) no longer described where it points: a standing robot
            # on flat floor came out at roll -23.25 deg, pitch -39.40 deg, and
            # that error is what tilted the map and stopped walls squaring up.
            # Read straight off the robot -- stationary on level ground, the
            # residual in base_link IS the mount error (variation across eight
            # samples was 0.15 deg, so it is a fixed offset, not motion).
            # ONLY VALID FOR THIS HEAD POSITION. Move the head and redo it.
            "--roll", "3.14159265", "--pitch", "0.04014257", "--yaw", "0.0",
            "--frame-id", "base_link",
            "--child-frame-id", "livox_frame",
        ],
    )
    fast_lio = Node(
        package="spark_fast_lio",
        executable="spark_lio_mapping",
        name="fast_lio",
        output="screen",
        parameters=[fast_lio_params_file, {"use_sim_time": False}],
        remappings=[
            ("lidar", lidar_topic),
            ("imu", imu_topic),
            ("odometry", "/odom"),
        ],
    )
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(slam_share, "launch", "online_async_launch.py")),
        launch_arguments={
            "use_sim_time": "false",
            "slam_params_file": params_file,
            "autostart": "true",
        }.items(),
    )
    # Real MID360 is 3D-only; slam_toolbox needs a 2D /scan. Slice the FAST-LIO
    # per-scan cloud (base_link frame) into a laserscan. Height band around
    # base_link (pelvis) is a first guess -- tune live in RViz against real
    # obstacles before trusting it for navigation.
    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[("cloud_in", "/cloud_registered_base"), ("scan", "/scan")],
        parameters=[{
            "target_frame": "base_link",
            "transform_tolerance": 0.02,
            # Height band, in base_link (pelvis) coordinates. The pelvis sits
            # ~0.75 m off the floor, so:
            #     floor        -> about -0.75
            #     chair seat   -> about -0.30
            #     desk top     -> about -0.05
            #     table/pelvis ->  0.00
            #     lidar itself -> +0.46
            # The previous 0.35..0.50 band only saw a thin slice near lidar
            # height, which is why desks and other low furniture were
            # invisible to the costmap. Widened down to -0.35 so seat- and
            # desk-height obstacles register, while staying above the floor
            # so the ground plane isn't marked as an obstacle.
            #
            # The robot's own swinging legs fall inside this band, so they
            # are excluded by range instead of by height: range_min 0.55 is
            # outside the footprint (largest cross-section ~0.45 m) but well
            # inside useful sensing distance. That is the trade that lets us
            # see furniture without self-detecting.
            "min_height": -0.35,
            "max_height": 0.50,
            "angle_min": -3.14159,
            "angle_max": 3.14159,
            "angle_increment": 0.0058,
            "scan_time": 0.1,
            "range_min": 0.55,
            "range_max": 30.0,
            "use_inf": True,
            "inf_epsilon": 1.0,
            "use_sim_time": False,
        }],
    )
    rviz = Node(
        condition=IfCondition(use_rviz),
        package="rviz2",
        executable="rviz2",
        name="rviz2",
        output="screen",
        arguments=["-d", default_rviz],
        parameters=[{"use_sim_time": False}],
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("params_file", default_value=default_params),
            DeclareLaunchArgument("fast_lio_params_file", default_value=default_fast_lio_params),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("lidar_topic", default_value="/livox/lidar"),
            DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
            lidar_static_tf,
            fast_lio,
            pointcloud_to_laserscan,
            slam,
            rviz,
        ]
    )
