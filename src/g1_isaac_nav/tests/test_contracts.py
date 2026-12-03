"""Focused tests for the simulator, FAST-LIO, SLAM, and Nav2 contract."""

from pathlib import Path

import yaml


PACKAGE_ROOT = Path(__file__).resolve().parents[1]


def load_parameters(filename, node_name):
    with (PACKAGE_ROOT / "config" / filename).open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)[node_name]["ros__parameters"]


def test_fast_lio_frames_and_sensor_contract():
    params = load_parameters("fast_lio.yaml", "/**")
    assert params["common"]["map_frame"] == "odom"
    assert params["common"]["lidar_frame"] == "lidar_link"
    assert params["common"]["base_frame"] == "base_link"
    assert params["common"]["imu_frame"] == "base_link"
    assert params["preprocess"]["lidar_type"] == 2
    assert params["preprocess"]["scan_line"] == 32
    assert params["preprocess"]["timestamp_unit"] == 0


def test_slam_frames_and_scan_topic_match_simulator():
    params = load_parameters("slam_toolbox.yaml", "slam_toolbox")
    assert params["map_frame"] == "map"
    assert params["odom_frame"] == "odom"
    assert params["base_frame"] == "base_link"
    assert params["scan_topic"] == "/scan"
    assert params["use_sim_time"] is True


def test_nav2_frames_and_sensor_topics_are_consistent():
    amcl = load_parameters("nav2.yaml", "amcl")
    assert amcl["global_frame_id"] == "map"
    assert amcl["odom_frame_id"] == "odom"
    assert amcl["base_frame_id"] == "base_link"
    assert amcl["scan_topic"] == "scan"

    with (PACKAGE_ROOT / "config" / "nav2.yaml").open(encoding="utf-8") as stream:
        nav = yaml.safe_load(stream)
    local = nav["local_costmap"]["local_costmap"]["ros__parameters"]
    global_costmap = nav["global_costmap"]["global_costmap"]["ros__parameters"]
    assert local["robot_base_frame"] == "base_link"
    assert global_costmap["robot_base_frame"] == "base_link"
    assert local["obstacle_layer"]["scan"]["topic"] == "/scan"
    assert global_costmap["obstacle_layer"]["scan"]["topic"] == "/scan"


def test_nav2_velocity_limits_do_not_exceed_simulator_limits():
    smoother = load_parameters("nav2.yaml", "velocity_smoother")
    assert smoother["max_velocity"] == [0.80, 0.45, 0.80]
    assert smoother["min_velocity"] == [-0.20, -0.45, -0.80]
    assert smoother["max_accel"] == [1.20, 0.80, 1.20]
    assert smoother["max_decel"] == [-1.60, -1.00, -1.50]
    assert smoother["deadband_velocity"] == [0.040, 0.040, 0.080]
    assert all(value > 0.0 for value in smoother["max_accel"])
    assert all(value < 0.0 for value in smoother["max_decel"])

    controller = load_parameters("nav2.yaml", "controller_server")
    assert controller["FollowPath"]["desired_linear_vel"] == 0.80
    assert controller["FollowPath"]["desired_linear_vel"] <= smoother["max_velocity"][0]
    assert controller["FollowPath"]["rotate_to_heading_angular_vel"] <= smoother["max_velocity"][2]
    assert controller["FollowPath"]["use_cost_regulated_linear_velocity_scaling"] is False


def test_simulator_uses_compatible_g1_policy_by_default():
    source = (PACKAGE_ROOT / "sim" / "g1_lidar_nav.py").read_text(encoding="utf-8")
    assert "unitree_rl_gym/deploy/pre_train/g1/motion.pt" in source
    assert 'default="unitree"' in source
    assert "UnitreeDeployPolicy" in source
    assert "UNITREE_GAIT_PERIOD = 0.8" in source
    assert "g1_flat/2026-06-04_19-47-38/exported/policy.pt" in source
    assert 'parser.add_argument("--max_linear", type=float, default=0.80)' in source
    assert 'parser.add_argument("--max_angular", type=float, default=0.80)' in source
    assert 'parser.add_argument("--angular_deadband", type=float, default=0.080)' in source
    assert "standing_policy_command" in source
    assert "stand_anchor_position" in source
    assert "stand_max_reverse_correction" in source
    assert "stand_action_blend" in source
    assert "canonical_stand_action" in source
    assert "stand_action_transition" in source
    assert "stand_pose_locked" in source
    assert "cfg.sim.render_interval = cfg.decimation * max(1, args.render_decimation)" in source
    assert "env.unwrapped.sim.render()" not in source


def test_simulator_exposes_required_ros_contract():
    source = (PACKAGE_ROOT / "sim" / "g1_lidar_nav.py").read_text(encoding="utf-8")
    for contract_item in (
        "/cmd_vel",
        "/lidar/points",
        "/imu/data",
        "/scan",
        "/ground_truth/odom",
        "/clock",
        "base_link",
        "lidar_link",
        "HESAI_XT32_SD10",
        "full_warehouse.usd",
    ):
        assert contract_item in source
    assert "cmd_timeout" in source
    assert "np.clip" in source
    assert 'policy_input = policy_input["policy"]' in source
    assert "IsaacCreateRTXLidarScanBuffer" in source
    assert "create_publisher(LaserScan, args.scan_topic, qos)" in source
    assert "shape_velocity_command" in source
    assert "PointCloud2" in source
    assert "transformPoints=False" in source
    assert "from tf2_ros import TransformBroadcaster" not in source


def test_navigation_assets_and_startup_guard_are_installed():
    assert (PACKAGE_ROOT / "maps" / "g1_factory.yaml").is_file()
    assert (PACKAGE_ROOT / "maps" / "g1_factory.pgm").is_file()
    launch_source = (PACKAGE_ROOT / "launch" / "navigation.launch.py").read_text(encoding="utf-8")
    mapping_source = (PACKAGE_ROOT / "launch" / "mapping.launch.py").read_text(encoding="utf-8")
    slam_navigation_source = (PACKAGE_ROOT / "launch" / "slam_navigation.launch.py").read_text(encoding="utf-8")
    assert 'executable="static_transform_publisher"' in launch_source
    assert 'executable="static_transform_publisher"' in mapping_source
    assert 'package="spark_fast_lio"' in launch_source
    assert 'package="spark_fast_lio"' in mapping_source
    assert 'mapping.launch.py' in slam_navigation_source
    assert 'package="nav2_amcl"' not in slam_navigation_source
    assert 'package="nav2_map_server"' not in slam_navigation_source
    assert '"/lidar/points"' in launch_source
    assert '"/imu/data"' in launch_source
    assert "g1_factory.yaml" in launch_source
    assert "TimerAction(period=5.0" in launch_source
    amcl = load_parameters("nav2.yaml", "amcl")
    assert amcl["transform_tolerance"] >= 1.0
    assert amcl["update_min_d"] <= 0.01


def test_static_map_excludes_clear_overhead_colliders():
    source = (PACKAGE_ROOT / "scripts" / "generate_factory_map.py").read_text(encoding="utf-8")
    assert 'parser.add_argument("--zmin", type=float, default=0.12)' in source
    assert "default=1.40" in source
    assert "overhead_excluded" in source
