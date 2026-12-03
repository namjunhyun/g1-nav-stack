"""Frozen-map navigation for the real G1: FAST-LIO odom + slam_toolbox
LOCALIZATION mode + Nav2 (MPPI).

The proven reference workflow (trcp/g1_ws): never live-map while navigating.
Prerequisite: a map serialized with scripts/save_map.sh during a prior
mapping_real.launch.py session, e.g.

    ./save_map.sh /home/junhyun/g1_isaac_nav_ws/maps/office

Pipeline:
    FAST-LIO (odom->base_link) -> pointcloud_to_laserscan (/scan)
    -> slam_toolbox localization (map->odom against the FROZEN .posegraph map,
       also publishes /map for the global costmap static layer)
    -> Nav2 with nav2_real_mppi.yaml -> velocity_smoother -> /cmd_vel
    -> nav2_loco_bridge.py on the Jetson.

`map` launch arg = base path of the serialized map WITHOUT extension
(<map>.posegraph + <map>.data must both exist).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import LifecycleNode, Node
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    package_share = get_package_share_directory("g1_isaac_nav")
    # nav2_real.yaml, not nav2_real_mppi.yaml: this path defaults to the exact
    # configuration that has actually driven the robot. The MPPI file was
    # written earlier, never run on hardware, and had silently drifted -- it
    # still carried SmacPlanner2D (the planner whose "no valid path" refusals
    # cost a whole session), inflation_radius 0.55 (which walls off indoor
    # passages), and a global costmap with no obstacle_layer. Keeping two
    # configurations in step by hand is what produced that drift, so the
    # frozen path now shares the live one.
    #
    # MPPI is still available and is a genuinely better fit for the gait dead
    # zone (its VelocityDeadbandCritic stops the controller from ever
    # *emitting* a sub-0.22 m/s command, rather than correcting it at the
    # bridge). To try it:
    #   ros2 launch g1_isaac_nav navigation_frozen.launch.py map:=... \
    #       nav_params_file:=<share>/config/nav2_real_mppi.yaml
    default_nav_params = os.path.join(package_share, "config", "nav2_real.yaml")
    default_slam_params = os.path.join(package_share, "config", "slam_toolbox_localization.yaml")
    default_fast_lio_params = os.path.join(package_share, "config", "fast_lio_real.yaml")
    default_rviz = os.path.join(package_share, "config", "g1_real_mapping.rviz")

    map_file = LaunchConfiguration("map")
    nav_params = LaunchConfiguration("nav_params_file")
    slam_params = LaunchConfiguration("slam_params_file")
    fast_lio_params_file = LaunchConfiguration("fast_lio_params_file")
    use_rviz = LaunchConfiguration("rviz")
    lidar_topic = LaunchConfiguration("lidar_topic")
    imu_topic = LaunchConfiguration("imu_topic")

    # ------------------------------------------------------------------
    # Odometry: FAST-LIO + static lidar TF (copied from mapping_real.launch.py
    # -- keep both files in sync if the mount calibration changes).
    # ------------------------------------------------------------------
    # Real G1 mounting: pelvis(base_link) -> mid360, from g1_29dof.urdf
    # (waist chain + mid360_joint composed, all waist joints at neutral 0).
    # pitch = 0.04014257 rad (~2.3 deg forward tilt).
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
    # Real MID360 is 3D-only; slam_toolbox needs a 2D /scan. Slice the FAST-LIO
    # per-scan cloud (base_link frame) into a laserscan. Height band around
    # base_link (pelvis) is a first guess -- tune live in RViz against real
    # obstacles before trusting it for navigation. (Copied verbatim from
    # mapping_real.launch.py; /scan is published with default sensor-data QoS
    # -- slam_toolbox and the costmap obstacle layer both accept it.)
    pointcloud_to_laserscan = Node(
        package="pointcloud_to_laserscan",
        executable="pointcloud_to_laserscan_node",
        name="pointcloud_to_laserscan",
        output="screen",
        remappings=[("cloud_in", "/cloud_registered_base"), ("scan", "/scan")],
        parameters=[{
            "target_frame": "base_link",
            "transform_tolerance": 0.02,
            # Keep in sync with mapping_real.launch.py -- see the long note
            # there. base_link is the pelvis, ~0.75 m off the floor, so in
            # base_link z: floor ~ -0.75, seat ~ -0.30, desk top ~ -0.05,
            # lidar +0.46.
            #
            # The old 0.35..0.50 band here was a thin slice at lidar height,
            # chosen to keep the swinging legs out of /scan. It made desks and
            # other low furniture invisible to the costmap, and still left the
            # robot marking its own cell occupied. The legs are now excluded
            # by range instead: range_min 0.55 is outside the robot's largest
            # cross-section (~0.45 m) but well inside useful sensing distance.
            # Measured after the change: ~90% of beams valid, nearest return
            # ~0.84 m.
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

    # ------------------------------------------------------------------
    # Localization: slam_toolbox in localization mode against the FROZEN map.
    # Publishes map->odom and /map; the map is never modified. Lifecycle
    # configure/activate events mirror slam_toolbox's own
    # localization_launch.py (autostart, no lifecycle manager).
    # ------------------------------------------------------------------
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

    # ------------------------------------------------------------------
    # Nav2 stack (same node set as slam_navigation_real.launch.py, but with
    # the MPPI params file).
    # ------------------------------------------------------------------
    common_parameters = [nav_params, {"use_sim_time": False}]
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
            DeclareLaunchArgument(
                "map",
                default_value="/home/junhyun/g1_isaac_nav_ws/maps/office",
                description="Base path of the serialized slam_toolbox map "
                            "(without extension; .posegraph/.data pair).",
            ),
            DeclareLaunchArgument("nav_params_file", default_value=default_nav_params),
            DeclareLaunchArgument("slam_params_file", default_value=default_slam_params),
            DeclareLaunchArgument("fast_lio_params_file", default_value=default_fast_lio_params),
            DeclareLaunchArgument("rviz", default_value="true"),
            DeclareLaunchArgument("lidar_topic", default_value="/livox/lidar"),
            DeclareLaunchArgument("imu_topic", default_value="/livox/imu"),
            lidar_static_tf,
            fast_lio,
            pointcloud_to_laserscan,
            slam_localization,
            slam_configure,
            slam_activate,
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
