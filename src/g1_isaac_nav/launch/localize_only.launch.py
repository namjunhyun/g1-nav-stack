"""Show the SAVED map and where the robot is standing on it. No Nav2.

For checking region coordinates against a frozen map, drawing or adjusting
zones, and generally looking at the room while the robot is powered.
navigation_frozen.launch.py does the same localisation but also brings up
Nav2, which means a stray goal moves a 35 kg humanoid; there is nothing in
this file that can command a velocity.

`map` is the base path of a serialized slam_toolbox map, without extension
(<map>.posegraph + <map>.data must both exist).

START THE ROBOT ON THE TAPED MARK. slam_toolbox runs with map_start_at_dock,
so it assumes the robot begins at the map origin. Starting somewhere else
forces a global relocalisation, and in this near-rectangular room that has
locked onto the 180-degree-flipped pose -- measured 163 deg off on 2026-09-03,
while the walls lined up perfectly on screen and nothing looked wrong.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    package_share = get_package_share_directory("g1_isaac_nav")
    default_slam_params = os.path.join(package_share, "config", "slam_toolbox_localization.yaml")
    default_fast_lio_params = os.path.join(package_share, "config", "fast_lio_real.yaml")
    default_rviz = os.path.join(package_share, "config", "g1_real_mapping.rviz")

    map_file = LaunchConfiguration("map")
    slam_params = LaunchConfiguration("slam_params_file")
    fast_lio_params_file = LaunchConfiguration("fast_lio_params_file")
    use_rviz = LaunchConfiguration("rviz")
    use_show_rooms = LaunchConfiguration("show_rooms")
    use_objects = LaunchConfiguration("objects")
    lidar_topic = LaunchConfiguration("lidar_topic")
    imu_topic = LaunchConfiguration("imu_topic")

    # Mount calibration -- keep in step with mapping_real.launch.py and
    # navigation_frozen.launch.py. roll=pi because the MID360 is mounted
    # upside-down on this robot.
    lidar_static_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="base_to_lidar_static_tf",
        output="screen",
        arguments=[
            "--x", "-0.00368", "--y", "0.00003", "--z", "0.46018",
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
    # The MID360 is 3D-only and slam_toolbox needs a 2D /scan. Band and
    # range_min copied from mapping_real.launch.py -- the long explanation
    # lives there. range_min 0.55 keeps the robot's own swinging legs out.
    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[("cloud_in", "/cloud_registered_base"), ("scan", "/scan")],
        parameters=[{
            "target_frame": "base_link",
            "transform_tolerance": 0.02,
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

    # Localization mode: publishes map->odom and republishes the FROZEN /map.
    # The map itself is never modified.
    slam_localization = LifecycleNode(
        package="slam_toolbox",
        executable="localization_slam_toolbox_node",
        name="slam_toolbox",
        namespace="",
        output="screen",
        parameters=[
            slam_params,
            {
                "map_file_name": map_file,
                "map_start_at_dock": True,
                "use_sim_time": False,
            },
        ],
    )
    slam_configure = EmitEvent(
        event=ChangeState(
            lifecycle_node_matcher=matches_action(slam_localization),
            transition_id=Transition.TRANSITION_CONFIGURE,
        )
    )
    slam_activate = RegisterEventHandler(
        OnStateTransition(
            target_lifecycle_node=slam_localization,
            start_state="configuring",
            goal_state="inactive",
            entities=[
                EmitEvent(
                    event=ChangeState(
                        lifecycle_node_matcher=matches_action(slam_localization),
                        transition_id=Transition.TRANSITION_ACTIVATE,
                    )
                ),
            ],
        )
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

    # Draws rooms.yaml on /g1_nav/room_markers, which the RViz config's
    # "Rooms" display is already pointed at. Re-reads the file on change, so
    # editing zones with draw_rooms.py updates the picture without a restart.
    #
    # Turn it OFF when running room_manager_gui: that publishes the same topic
    # from its own in-memory table, and two publishers on one MarkerArray means
    # the picture flickers between saved and unsaved state -- which looks
    # exactly like edits not taking effect.
    show_rooms = Node(
        condition=IfCondition(use_show_rooms),
        package="g1_isaac_nav",
        executable="show_rooms",
        name="show_rooms",
        output="screen",
    )

    # base_link -> camera_color_optical_frame. Detections are stamped with that
    # frame but nothing published a transform for it, so an object could never
    # be placed on the map. Reads camera_mount.yaml, which says whether its
    # numbers were measured.
    camera_tf = Node(
        condition=IfCondition(use_objects),
        package="g1_isaac_nav", executable="camera_tf",
        name="camera_tf", output="screen",
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "map",
                default_value="/home/junhyun/g1_isaac_nav_ws/maps/lab2",
                description="Serialized slam_toolbox map, without extension.",
            ),
            DeclareLaunchArgument("slam_params_file", default_value=default_slam_params),
            DeclareLaunchArgument("fast_lio_params_file", default_value=default_fast_lio_params),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument(
                "show_rooms", default_value="true",
                description="Draw rooms.yaml in RViz. Set false when using "
                            "room_manager_gui, which publishes the same topic."),
            DeclareLaunchArgument(
                "objects", default_value="true",
                description="Publish the camera transform and place detected "
                            "objects on the map. Needs object_verifier and the "
                            "Jetson depth grid; harmless without them."),
            DeclareLaunchArgument("lidar_topic", default_value="/livox/lidar"),
            DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
            lidar_static_tf,
            fast_lio,
            pointcloud_to_laserscan,
            slam_localization,
            slam_configure,
            slam_activate,
            rviz,
            show_rooms,
            camera_tf,
        ]
    )
