#!/usr/bin/env python3
"""Run Unitree G1 in Isaac Lab and bridge a 3D RTX LiDAR/IMU to ROS 2.

ROS contract:
    subscriptions: geometry_msgs/Twist ``/cmd_vel``
    publications:  sensor_msgs/PointCloud2 ``/lidar/points``,
                   sensor_msgs/Imu ``/imu/data``,
                   sensor_msgs/LaserScan ``/scan``,
                   nav_msgs/Odometry ``/ground_truth/odom``, and ``/clock``
    TF:            static base_link -> lidar_link

FAST-LIO owns the live ``odom -> base_link`` transform. Ground truth is published
only as a diagnostic topic so it cannot accidentally mask or fight the estimator.
The LiDAR is rigidly attached to the robot, allowing its IMU to remove gait motion
from the cloud. ``/scan`` is a horizontal slice of the same 3D scan for Nav2.
"""

import argparse
import math
import os
import time

from isaaclab.app import AppLauncher


parser = argparse.ArgumentParser(description="G1 3D RTX LiDAR + FAST-LIO/Nav2 simulator")
parser.add_argument(
    "--checkpoint",
    default="/home/junhyun/unitree_rl_gym/deploy/pre_train/g1/motion.pt",
    help=(
        "TorchScript locomotion policy. Default is Unitree's pre-trained gait "
        "shipped with unitree_rl_gym. For --policy_format rsl_rl pass e.g. "
        "/home/junhyun/IsaacLab/logs/rsl_rl/g1_flat/2026-06-04_19-47-38/exported/policy.pt"
    ),
)
parser.add_argument(
    "--policy_format",
    choices=("unitree", "rsl_rl"),
    default="unitree",
    help=(
        "unitree: unitree_rl_gym deploy convention (47 observations, 12 leg "
        "actions, builds observations internally, keeps stepping in place at "
        "zero command). rsl_rl: Isaac Lab velocity-task policy that uses the "
        "env observation manager and the standing-hold machinery."
    ),
)
parser.add_argument("--steps", type=int, default=0, help="Stop after N control steps; 0 runs until closed.")
parser.add_argument("--cmd_vel_topic", default="/cmd_vel")
parser.add_argument("--scan_topic", default="/scan")
parser.add_argument("--cloud_topic", default="/lidar/points")
parser.add_argument("--imu_topic", default="/imu/data")
parser.add_argument("--truth_odom_topic", default="/ground_truth/odom")
parser.add_argument("--truth_odom_frame", default="ground_truth")
parser.add_argument("--base_frame", default="base_link")
parser.add_argument("--lidar_frame", default="lidar_link")
parser.add_argument(
    "--lidar_height",
    type=float,
    default=0.4602,
    help=(
        "Rigid LiDAR height above the robot root/base_link in metres. "
        "Default matches the real G1 mid360_link: pelvis->torso 0.044 m plus "
        "torso->mid360 0.41618 m from g1_29dof.urdf."
    ),
)
parser.add_argument("--lidar_config", default="HESAI_XT32_SD10")
parser.add_argument("--lidar_scan_rate", type=float, default=10.0)
parser.add_argument("--scan_decimation", type=int, default=5, help="Read LiDAR every N control steps.")
parser.add_argument(
    "--render_decimation",
    type=int,
    default=1,
    help=(
        "Render every N control steps. Must stay at 1 for FAST-LIO: the RTX "
        "LiDAR sweeps across rendered frames, so rendering once per scan "
        "collapses the sweep into a snapshot with fabricated point times."
    ),
)
parser.add_argument("--scan_bins", type=int, default=720)
parser.add_argument("--scan_slice_half_height", type=float, default=0.18)
parser.add_argument("--max_linear", type=float, default=0.80)
parser.add_argument("--max_lateral", type=float, default=0.45)
parser.add_argument("--max_angular", type=float, default=0.80)
parser.add_argument("--max_linear_accel", type=float, default=1.20)
parser.add_argument("--max_lateral_accel", type=float, default=0.80)
parser.add_argument("--max_angular_accel", type=float, default=1.20)
parser.add_argument("--max_linear_decel", type=float, default=1.60)
parser.add_argument("--max_lateral_decel", type=float, default=1.00)
parser.add_argument("--max_angular_decel", type=float, default=1.50)
parser.add_argument("--linear_deadband", type=float, default=0.040)
parser.add_argument("--angular_deadband", type=float, default=0.080)
parser.add_argument("--stand_position_gain", type=float, default=1.00)
parser.add_argument("--stand_velocity_gain", type=float, default=0.80)
parser.add_argument("--stand_yaw_gain", type=float, default=1.20)
parser.add_argument("--stand_yaw_rate_gain", type=float, default=0.60)
parser.add_argument("--stand_max_linear_correction", type=float, default=0.14)
parser.add_argument("--stand_max_reverse_correction", type=float, default=0.10)
parser.add_argument("--stand_max_lateral_correction", type=float, default=0.12)
parser.add_argument("--stand_max_angular_correction", type=float, default=0.20)
parser.add_argument("--stand_action_warmup", type=float, default=2.00)
parser.add_argument("--stand_action_transition", type=float, default=1.00)
parser.add_argument(
    "--stand_action_blend",
    type=float,
    default=0.70,
    help="Fraction of live balance action retained after the stationary pose is learned.",
)
parser.add_argument("--cmd_timeout", type=float, default=0.5)
parser.add_argument("--fast", action="store_true", help="Do not throttle simulation to wall-clock time.")
AppLauncher.add_app_launcher_args(parser)
args = parser.parse_args()
args.enable_cameras = True

app_launcher = AppLauncher(args)
simulation_app = app_launcher.app


import carb
import gymnasium as gym
import numpy as np
import omni.timeline
import torch

import isaaclab.sim as sim_utils
import isaaclab_tasks  # noqa: F401
from isaaclab_rl.rsl_rl import RslRlVecEnvWrapper
from isaaclab_tasks.manager_based.locomotion.velocity.config.g1.flat_env_cfg import G1FlatEnvCfg_PLAY
from isaacsim.core.simulation_manager import SimulationManager
from isaacsim.core.utils.extensions import enable_extension
from isaacsim.sensors.physx import RotatingLidarPhysX


FACTORY_USD = "/home/junhyun/Downloads/isaac_env/Simple_Warehouse/full_warehouse.usd"


def configure_environment():
    """Create a deterministic G1 task in Isaac Sim's full warehouse."""
    cfg = G1FlatEnvCfg_PLAY()
    cfg.scene.num_envs = 1
    cfg.scene.env_spacing = 0.0
    cfg.episode_length_s = 1.0e6
    cfg.scene.terrain.terrain_type = "usd"
    cfg.scene.terrain.usd_path = FACTORY_USD
    cfg.scene.terrain.env_spacing = 0.0
    # The RTX LiDAR sweeps across rendered frames: each render contributes the
    # sector swept since the previous one, and the scan buffer accumulates a
    # full revolution with real per-sector timestamps. Rendering only once per
    # scan collapses the sweep into a snapshot, which breaks FAST-LIO's motion
    # undistortion, so default to rendering every control step even headless.
    cfg.sim.render_interval = cfg.decimation * max(1, args.render_decimation)

    command_cfg = cfg.commands.base_velocity
    command_cfg.heading_command = False
    command_cfg.resampling_time_range = (1.0e9, 1.0e9)
    command_cfg.rel_standing_envs = 0.0
    command_cfg.ranges.lin_vel_x = (0.0, 0.0)
    command_cfg.ranges.lin_vel_y = (0.0, 0.0)
    command_cfg.ranges.ang_vel_z = (0.0, 0.0)
    command_cfg.ranges.heading = None

    pose_range = cfg.events.reset_base.params["pose_range"]
    for key in list(pose_range):
        pose_range[key] = (0.0, 0.0)
    velocity_range = cfg.events.reset_base.params.get("velocity_range", {})
    for key in list(velocity_range):
        velocity_range[key] = (0.0, 0.0)

    if args.policy_format == "unitree":
        # Match unitree_rl_gym's deploy stance and PD gains
        # (deploy_real/configs/g1.yaml) so the pre-trained gait behaves the
        # same as on the real robot.
        joint_pos = cfg.scene.robot.init_state.joint_pos
        joint_pos[".*_hip_pitch_joint"] = -0.10
        joint_pos[".*_knee_joint"] = 0.30
        joint_pos[".*_ankle_pitch_joint"] = -0.20
        legs = cfg.scene.robot.actuators["legs"]
        legs.stiffness = {
            ".*_hip_yaw_joint": 100.0,
            ".*_hip_roll_joint": 100.0,
            ".*_hip_pitch_joint": 100.0,
            ".*_knee_joint": 150.0,
            "torso_joint": 200.0,
        }
        legs.damping = {
            ".*_hip_yaw_joint": 2.0,
            ".*_hip_roll_joint": 2.0,
            ".*_hip_pitch_joint": 2.0,
            ".*_knee_joint": 4.0,
            "torso_joint": 5.0,
        }
        feet = cfg.scene.robot.actuators["feet"]
        feet.stiffness = 40.0
        feet.damping = 2.0
        feet.effort_limit_sim = 50

    return cfg


class RosInterface:
    """ROS publishers/subscriber backed by Isaac Sim's bundled Jazzy rclpy."""

    def __init__(self):
        import rclpy
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu, LaserScan, PointCloud2
        from tf2_ros import StaticTransformBroadcaster

        self.rclpy = rclpy
        rclpy.init(args=None)
        self.node = rclpy.create_node("g1_isaac_bridge")
        qos = QoSProfile(depth=10)
        self.clock_pub = self.node.create_publisher(Clock, "/clock", qos)
        self.truth_odom_pub = self.node.create_publisher(Odometry, args.truth_odom_topic, qos)
        self.cloud_pub = self.node.create_publisher(PointCloud2, args.cloud_topic, qos)
        self.imu_pub = self.node.create_publisher(Imu, args.imu_topic, qos_profile_sensor_data)
        # Nav2's LaserScan consumers request reliable delivery. A reliable
        # publisher remains compatible with both reliable and best-effort readers.
        self.scan_pub = self.node.create_publisher(LaserScan, args.scan_topic, qos)
        self._scan_logged = False
        self._last_scan_timestamp_ns = None
        self.lidar_attempts = 0
        self.lidar_publishes = 0
        self.lidar_last_fail = "none"
        self.static_tf_broadcaster = StaticTransformBroadcaster(self.node)
        self.node.create_subscription(Twist, args.cmd_vel_topic, self._on_cmd_vel, qos)
        self.command = np.zeros(3, dtype=np.float64)
        self.last_command_wall_time = time.monotonic()
        self._publish_static_lidar_tf()
        self.node.get_logger().info(
            f"Listening on {args.cmd_vel_topic}; publishing {args.cloud_topic}, "
            f"{args.imu_topic}, {args.scan_topic}, and {args.truth_odom_topic}"
        )

    def _on_cmd_vel(self, message):
        self.command[:] = (message.linear.x, message.linear.y, message.angular.z)
        self.last_command_wall_time = time.monotonic()

    def get_command(self):
        self.rclpy.spin_once(self.node, timeout_sec=0.0)
        if time.monotonic() - self.last_command_wall_time > args.cmd_timeout:
            return np.zeros(3, dtype=np.float64)
        return np.array(
            [
                np.clip(self.command[0], -args.max_linear, args.max_linear),
                np.clip(self.command[1], -args.max_lateral, args.max_lateral),
                np.clip(self.command[2], -args.max_angular, args.max_angular),
            ],
            dtype=np.float64,
        )

    @staticmethod
    def _stamp(seconds):
        from builtin_interfaces.msg import Time

        sec = int(seconds)
        nanosec = int(round((seconds - sec) * 1.0e9))
        if nanosec >= 1_000_000_000:
            sec += 1
            nanosec -= 1_000_000_000
        return Time(sec=sec, nanosec=nanosec)

    def _publish_static_lidar_tf(self):
        from geometry_msgs.msg import TransformStamped

        transform = TransformStamped()
        transform.header.stamp = self._stamp(0.0)
        transform.header.frame_id = args.base_frame
        transform.child_frame_id = args.lidar_frame
        transform.transform.translation.z = args.lidar_height
        transform.transform.rotation.w = 1.0
        self.static_tf_broadcaster.sendTransform(transform)

    def publish_state(
        self,
        sim_time,
        position,
        quaternion_wxyz,
        linear_velocity_body,
        angular_velocity_body,
        specific_force_body,
    ):
        from nav_msgs.msg import Odometry
        from rosgraph_msgs.msg import Clock
        from sensor_msgs.msg import Imu

        stamp = self._stamp(sim_time)
        qw, qx, qy, qz = [float(value) for value in quaternion_wxyz]

        clock = Clock()
        clock.clock = stamp
        self.clock_pub.publish(clock)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = args.truth_odom_frame
        odom.child_frame_id = args.base_frame
        odom.pose.pose.position.x = float(position[0])
        odom.pose.pose.position.y = float(position[1])
        odom.pose.pose.position.z = float(position[2])
        odom.pose.pose.orientation.x = qx
        odom.pose.pose.orientation.y = qy
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = float(linear_velocity_body[0])
        odom.twist.twist.linear.y = float(linear_velocity_body[1])
        odom.twist.twist.linear.z = float(linear_velocity_body[2])
        odom.twist.twist.angular.x = float(angular_velocity_body[0])
        odom.twist.twist.angular.y = float(angular_velocity_body[1])
        odom.twist.twist.angular.z = float(angular_velocity_body[2])
        self.truth_odom_pub.publish(odom)

        imu = Imu()
        imu.header.stamp = stamp
        imu.header.frame_id = args.base_frame
        imu.orientation_covariance[0] = -1.0
        imu.angular_velocity.x = float(angular_velocity_body[0])
        imu.angular_velocity.y = float(angular_velocity_body[1])
        imu.angular_velocity.z = float(angular_velocity_body[2])
        imu.linear_acceleration.x = float(specific_force_body[0])
        imu.linear_acceleration.y = float(specific_force_body[1])
        imu.linear_acceleration.z = float(specific_force_body[2])
        for index in (0, 4, 8):
            imu.angular_velocity_covariance[index] = 1.0e-5
            imu.linear_acceleration_covariance[index] = 1.0e-4
        self.imu_pub.publish(imu)

    @staticmethod
    def _point_fields():
        from sensor_msgs.msg import PointField

        return [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="time", offset=16, datatype=PointField.FLOAT32, count=1),
            PointField(name="ring", offset=20, datatype=PointField.UINT16, count=1),
        ]

    def publish_lidar(self, sim_time, scan_data):
        """Publish a complete Velodyne-layout cloud plus its planar Nav2 slice."""
        from sensor_msgs.msg import LaserScan, PointCloud2

        self.lidar_attempts += 1
        if self.lidar_attempts <= 3:
            info = scan_data.get("info") if scan_data else None
            self.node.get_logger().warn(
                f"[lidar-debug attempt {self.lidar_attempts}] keys={list(scan_data.keys()) if scan_data else None} "
                f"data_shape={getattr(scan_data.get('data'), 'shape', None) if scan_data else None} "
                f"info={info}"
            )
        if not scan_data or "data" not in scan_data:
            self.lidar_last_fail = f"no-data-key keys={list(scan_data.keys()) if scan_data else None}"
            return False
        points = np.asarray(scan_data["data"], dtype=np.float32)
        if points.size == 0:
            self.lidar_last_fail = "empty-points"
            return False
        points = points.reshape(-1, 3)

        count = points.shape[0]
        intensity = np.asarray(scan_data.get("intensity", np.zeros(count)), dtype=np.float32).reshape(-1)
        emitter_id = np.asarray(scan_data.get("emitterId", np.zeros(count)), dtype=np.uint16).reshape(-1)
        timestamps = np.asarray(scan_data.get("timestamp", []), dtype=np.uint64).reshape(-1)
        if intensity.size != count:
            intensity = np.zeros(count, dtype=np.float32)
        if emitter_id.size != count:
            emitter_id = np.zeros(count, dtype=np.uint16)

        # FAST-LIO's velodyne pipeline requires genuine sweep offsets spanning
        # the scan period (it warns and misbehaves when the last offset is not
        # ~100 ms). The RTX LiDAR only produces a genuine sweep when rendering
        # runs faster than the scan rate, so keep --render_decimation at 1.
        scan_period = 1.0 / max(args.lidar_scan_rate, 1.0e-6)
        if timestamps.size == count:
            scan_signature = int(timestamps.max())
            if self._last_scan_timestamp_ns is not None and scan_signature <= self._last_scan_timestamp_ns:
                self.lidar_last_fail = f"duplicate-timestamp sig={scan_signature} last={self._last_scan_timestamp_ns}"
                return False
            self._last_scan_timestamp_ns = scan_signature
            raw_offsets = timestamps.astype(np.float64) - float(timestamps.min())
            raw_span = float(raw_offsets.max())
            if raw_span > 0.0:
                point_times = (raw_offsets / raw_span * scan_period).astype(np.float32)
            else:
                point_times = np.linspace(0.0, scan_period, count, dtype=np.float32)
        else:
            point_times = np.linspace(0.0, scan_period, count, dtype=np.float32)

        ranges = np.linalg.norm(points, axis=1)
        valid = np.isfinite(points).all(axis=1) & (ranges >= 0.10) & (ranges <= 30.0)
        points = points[valid]
        intensity = intensity[valid]
        emitter_id = emitter_id[valid]
        point_times = point_times[valid]
        if points.shape[0] < 10:
            self.lidar_last_fail = f"too-few-valid-points n={points.shape[0]} raw={count}"
            return False

        order = np.argsort(point_times, kind="stable")
        points = points[order]
        intensity = intensity[order]
        emitter_id = emitter_id[order]
        point_times = point_times[order]
        time_span = float(point_times[-1] - point_times[0])
        if time_span > 0.0:
            point_times = ((point_times - point_times[0]) / time_span * scan_period).astype(np.float32)

        point_dtype = np.dtype(
            [
                ("x", "<f4"),
                ("y", "<f4"),
                ("z", "<f4"),
                ("intensity", "<f4"),
                ("time", "<f4"),
                ("ring", "<u2"),
            ]
        )
        packed = np.empty(points.shape[0], dtype=point_dtype)
        packed["x"], packed["y"], packed["z"] = points.T
        packed["intensity"] = intensity
        packed["time"] = point_times
        packed["ring"] = emitter_id

        cloud = PointCloud2()
        cloud.header.stamp = self._stamp(max(0.0, sim_time - scan_period))
        cloud.header.frame_id = args.lidar_frame
        cloud.height = 1
        cloud.width = points.shape[0]
        cloud.fields = self._point_fields()
        cloud.is_bigendian = False
        cloud.point_step = point_dtype.itemsize
        cloud.row_step = cloud.point_step * cloud.width
        cloud.data = packed.tobytes()
        cloud.is_dense = True
        self.cloud_pub.publish(cloud)

        planar = np.abs(points[:, 2]) <= args.scan_slice_half_height
        planar_points = points[planar]
        planar_ranges = np.linalg.norm(planar_points[:, :2], axis=1)
        azimuth = np.arctan2(planar_points[:, 1], planar_points[:, 0])
        bin_count = max(90, args.scan_bins)
        angle_min = -math.pi
        angle_increment = 2.0 * math.pi / float(bin_count)
        indices = np.floor((azimuth - angle_min) / angle_increment).astype(np.int64)
        indices = np.clip(indices, 0, bin_count - 1)
        laser_ranges = np.full(bin_count, np.inf, dtype=np.float32)
        np.minimum.at(laser_ranges, indices, planar_ranges.astype(np.float32))

        message = LaserScan()
        message.header.stamp = self._stamp(sim_time)
        message.header.frame_id = args.lidar_frame
        message.angle_min = angle_min
        message.angle_increment = angle_increment
        message.angle_max = angle_min + angle_increment * float(bin_count - 1)
        message.scan_time = scan_period
        message.time_increment = scan_period / float(bin_count)
        message.range_min = 0.10
        message.range_max = 30.0
        message.ranges = laser_ranges.tolist()
        self.scan_pub.publish(message)
        if not self._scan_logged:
            self.node.get_logger().info(
                f"Publishing {points.shape[0]} 3D points on {args.cloud_topic} and "
                f"{bin_count} planar bins on {args.scan_topic} at {args.lidar_scan_rate:.1f} Hz"
            )
            self._scan_logged = True
        self.lidar_publishes += 1
        self.lidar_last_fail = "ok"
        return True


    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def yaw_from_wxyz(quaternion):
    """Return planar yaw from an Isaac quaternion ordered as (w, x, y, z)."""
    w, x, y, z = [float(value) for value in quaternion]
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def rotation_matrix_from_wxyz(quaternion):
    """Return the 3x3 body-to-world rotation matrix for an Isaac quaternion."""
    w, x, y, z = [float(value) for value in quaternion]
    return np.array(
        [
            [1.0 - 2.0 * (y * y + z * z), 2.0 * (x * y - w * z), 2.0 * (x * z + w * y)],
            [2.0 * (x * y + w * z), 1.0 - 2.0 * (x * x + z * z), 2.0 * (y * z - w * x)],
            [2.0 * (x * z - w * y), 2.0 * (y * z + w * x), 1.0 - 2.0 * (x * x + y * y)],
        ],
        dtype=np.float64,
    )


def shape_velocity_command(current, target, step_dt):
    """Deadband and slew-limit a velocity command for natural policy transitions."""
    target = np.asarray(target, dtype=np.float64).copy()
    deadband = np.array([args.linear_deadband, args.linear_deadband, args.angular_deadband])
    target[np.abs(target) < deadband] = 0.0
    accel = np.array([args.max_linear_accel, args.max_lateral_accel, args.max_angular_accel])
    decel = np.array([args.max_linear_decel, args.max_lateral_decel, args.max_angular_decel])
    speeding_up = (np.sign(target) == np.sign(current)) & (np.abs(target) > np.abs(current))
    rates = np.where(speeding_up, accel, decel)
    return current + np.clip(target - current, -rates * step_dt, rates * step_dt)


def is_stop_command(command):
    """Return whether a requested command is inside the explicit stop deadband."""
    command = np.asarray(command, dtype=np.float64)
    deadband = np.array([args.linear_deadband, args.linear_deadband, args.angular_deadband])
    return bool(np.all(np.abs(command) < deadband))


def standing_policy_command(anchor_position, anchor_yaw, position, yaw, linear_velocity_body, yaw_rate):
    """Generate small policy commands that hold the base at its stop pose.

    The locomotion policy must remain active to balance the humanoid. This outer
    position/velocity loop cancels the policy's small zero-command drift without
    replacing its learned joint-level balance action.
    """
    position_error_world = np.asarray(anchor_position[:2]) - np.asarray(position[:2])
    cos_yaw = math.cos(yaw)
    sin_yaw = math.sin(yaw)
    position_error_body = np.array(
        [
            cos_yaw * position_error_world[0] + sin_yaw * position_error_world[1],
            -sin_yaw * position_error_world[0] + cos_yaw * position_error_world[1],
        ],
        dtype=np.float64,
    )
    linear_velocity_body = np.asarray(linear_velocity_body, dtype=np.float64)
    correction_xy = (
        args.stand_position_gain * position_error_body
        - args.stand_velocity_gain * linear_velocity_body[:2]
    )
    yaw_error = math.atan2(math.sin(anchor_yaw - yaw), math.cos(anchor_yaw - yaw))
    correction_yaw = args.stand_yaw_gain * yaw_error - args.stand_yaw_rate_gain * yaw_rate

    # Keep corrections small: this policy saw forward x commands during
    # training, so reverse is permitted only as a narrow stationary trim.
    return np.array(
        [
            np.clip(
                correction_xy[0],
                -args.stand_max_reverse_correction,
                args.stand_max_linear_correction,
            ),
            np.clip(
                correction_xy[1],
                -args.stand_max_lateral_correction,
                args.stand_max_lateral_correction,
            ),
            np.clip(
                correction_yaw,
                -args.stand_max_angular_correction,
                args.stand_max_angular_correction,
            ),
        ],
        dtype=np.float64,
    )


UNITREE_LEG_JOINT_NAMES = [
    "left_hip_pitch_joint",
    "left_hip_roll_joint",
    "left_hip_yaw_joint",
    "left_knee_joint",
    "left_ankle_pitch_joint",
    "left_ankle_roll_joint",
    "right_hip_pitch_joint",
    "right_hip_roll_joint",
    "right_hip_yaw_joint",
    "right_knee_joint",
    "right_ankle_pitch_joint",
    "right_ankle_roll_joint",
]
UNITREE_DEFAULT_ANGLES = [-0.1, 0.0, 0.0, 0.3, -0.2, 0.0, -0.1, 0.0, 0.0, 0.3, -0.2, 0.0]
UNITREE_GAIT_PERIOD = 0.8
UNITREE_ANG_VEL_SCALE = 0.25
UNITREE_DOF_VEL_SCALE = 0.05
UNITREE_ACTION_SCALE = 0.25
UNITREE_CMD_SCALE = (2.0, 2.0, 0.25)


class UnitreeDeployPolicy:
    """Drive the env with unitree_rl_gym's pre-trained G1 gait.

    Mirrors deploy_mujoco/deploy_real: a 47-dim observation
    [ang_vel*0.25, projected_gravity, cmd*(2,2,0.25), (q-q_def), qd*0.05,
    last_action, sin/cos gait phase], 12 leg actions with
    target = q_def + 0.25*action, and a free-running 0.8 s gait phase, so the
    robot steps in place at zero command instead of freezing.
    """

    def __init__(self, robot, checkpoint, device, env_action_scale):
        self.robot = robot
        self.device = device
        self.policy = torch.jit.load(checkpoint, map_location=device).eval()
        joint_ids, joint_names = robot.find_joints(UNITREE_LEG_JOINT_NAMES, preserve_order=True)
        if list(joint_names) != UNITREE_LEG_JOINT_NAMES:
            raise RuntimeError(f"Unexpected G1 leg joint mapping: {joint_names}")
        self.leg_ids = torch.tensor(joint_ids, dtype=torch.long, device=device)
        self.default_angles = torch.tensor(UNITREE_DEFAULT_ANGLES, dtype=torch.float32, device=device)
        self.cmd_scale = torch.tensor(UNITREE_CMD_SCALE, dtype=torch.float32, device=device)
        self.env_action_scale = float(env_action_scale)
        self.num_env_actions = self.robot.data.default_joint_pos.shape[1]
        self.last_action = torch.zeros(len(UNITREE_LEG_JOINT_NAMES), dtype=torch.float32, device=device)

    def act(self, command, sim_time):
        data = self.robot.data
        ang_vel = data.root_ang_vel_b[0] * UNITREE_ANG_VEL_SCALE
        gravity = data.projected_gravity_b[0]
        cmd = torch.tensor(command, dtype=torch.float32, device=self.device) * self.cmd_scale
        joint_pos = data.joint_pos[0, self.leg_ids] - self.default_angles
        joint_vel = data.joint_vel[0, self.leg_ids] * UNITREE_DOF_VEL_SCALE
        phase = (sim_time % UNITREE_GAIT_PERIOD) / UNITREE_GAIT_PERIOD
        phase_features = torch.tensor(
            [math.sin(2.0 * math.pi * phase), math.cos(2.0 * math.pi * phase)],
            dtype=torch.float32,
            device=self.device,
        )
        observation = torch.cat(
            (ang_vel, gravity, cmd, joint_pos, joint_vel, self.last_action, phase_features)
        ).unsqueeze(0)
        action = self.policy(observation)[0]
        self.last_action = action.clone()
        leg_targets = self.default_angles + UNITREE_ACTION_SCALE * action
        env_actions = torch.zeros((1, self.num_env_actions), dtype=torch.float32, device=self.device)
        env_actions[0, self.leg_ids] = (
            leg_targets - data.default_joint_pos[0, self.leg_ids]
        ) / self.env_action_scale
        return env_actions


def policy_observation(observations, device):
    """Extract the actor tensor from the TensorDict returned by Isaac Lab 2.3."""
    policy_input = observations
    if not torch.is_tensor(policy_input):
        policy_input = policy_input["policy"]
    if torch.is_tensor(policy_input) and type(policy_input) is not torch.Tensor:
        policy_input = policy_input.as_subclass(torch.Tensor)
    return policy_input.contiguous().to(device=device, dtype=torch.float32)


def create_lidar():
    """Create a body-fixed rotating PhysX LiDAR (raycast-based, not RTX).

    Isaac Sim's RTX Lidar pipeline (omni.sensors.nv.lidar) returns
    numChannels=0 / an empty scan on this machine for every config tried
    (HESAI_XT32_SD10 and NVIDIA's own Example_Rotary both fail identically),
    consistent with the documented RTX-sensor-SDK gaps on Blackwell (RTX
    50-series) GPUs -- the main RTX renderer works fine, but the separate
    lidar raytracing backend never populates real channel data. PhysX
    raycasting is a completely different, GPU-generation-independent code
    path that has worked across Isaac Sim releases for years, so it sidesteps
    that gap entirely. Real returns per revolution, but no per-point
    timestamps -- publish_lidar()'s linspace fallback already covers that.
    """
    lidar_path = "/World/G1NavLidar"

    lidar = RotatingLidarPhysX(
        prim_path=lidar_path,
        name="g1_nav_lidar",
        rotation_frequency=args.lidar_scan_rate,
        translation=np.array([0.0, 0.0, float(args.lidar_height)]),
        orientation=np.array([1.0, 0.0, 0.0, 0.0]),
        fov=(360.0, 31.0),
        resolution=(1.0, 1.0),
        valid_range=(0.10, 30.0),
    )
    lidar.initialize()
    lidar.add_point_cloud_data_to_frame()
    lidar.add_intensity_data_to_frame()

    print(f"[LIDAR] PhysX rotating lidar created at {lidar_path}", flush=True)

    return lidar


def main():
    if not os.path.isfile(args.checkpoint):
        raise FileNotFoundError(f"G1 policy not found: {args.checkpoint}")
    if not os.path.isfile(FACTORY_USD):
        raise FileNotFoundError(f"Full warehouse USD not found: {FACTORY_USD}")

    enable_extension("isaacsim.ros2.bridge")
    enable_extension("isaacsim.sensors.physx")

    simulation_app.update()

    env_cfg = configure_environment()
    env = gym.make("Isaac-Velocity-Flat-G1-Play-v0", cfg=env_cfg)
    env = RslRlVecEnvWrapper(env, clip_actions=None)
    print(
        "[SIM DEBUG]",
        "sim_time=",
        SimulationManager.get_simulation_time(),
        "physics_steps=",
        SimulationManager.get_num_physics_steps(),
        "step_dt=",
        env.unwrapped.step_dt,
        flush=True,
    )
    device = env.unwrapped.device
    robot = env.unwrapped.scene["robot"]
    if args.policy_format == "unitree":
        controller = UnitreeDeployPolicy(robot, args.checkpoint, device, env_cfg.actions.joint_pos.scale)
        policy = None
    else:
        controller = None
        policy = torch.jit.load(args.checkpoint, map_location=device).eval()
    command_term = env.unwrapped.command_manager.get_term("base_velocity")

    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(10):
        simulation_app.update()

    lidar = create_lidar()

    # Let the physics-step callback accumulate a few frames before the main
    # loop starts reading it.
    for _ in range(20):
        simulation_app.update()

    ros = RosInterface()

    observations = env.get_observations()
    if isinstance(observations, tuple):
        observations = observations[0]
    step_dt = float(env.unwrapped.step_dt)
    sim_time = 0.0
    step_count = 0
    command = np.zeros(3, dtype=np.float64)
    stand_anchor_position = None
    stand_anchor_yaw = None
    stand_action_sum = None
    stand_action_samples = 0
    stand_action_steps = 0
    stand_pose_locked = False
    canonical_stand_action = None
    previous_action = None
    previous_world_velocity = robot.data.root_lin_vel_w[0].detach().cpu().numpy().copy()
    print(
        f"[G1 NAV] ready in full warehouse: dt={step_dt:.3f}s cloud={args.cloud_topic} "
        f"imu={args.imu_topic} scan={args.scan_topic} cmd={args.cmd_vel_topic}",
        flush=True,
    )

    try:
        while simulation_app.is_running() and (args.steps <= 0 or step_count < args.steps):
            wall_start = time.monotonic()
            requested_command = ros.get_command()

            position_before = robot.data.root_pos_w[0].detach().cpu().numpy()
            quaternion_before = robot.data.root_quat_w[0].detach().cpu().numpy()
            yaw_before = yaw_from_wxyz(quaternion_before)
            linear_velocity_before = robot.data.root_lin_vel_b[0].detach().cpu().numpy()
            angular_velocity_before = robot.data.root_ang_vel_b[0].detach().cpu().numpy()
            command = shape_velocity_command(command, requested_command, step_dt)
            # The standing anchor loop also serves the Unitree gait: it steps in
            # place at zero command but drifts slowly (sim2sim mass mismatch),
            # so the anchor feeds small corrective velocity commands to hold
            # pose. Only the rsl_rl action-blending below is policy-specific.
            stopping = is_stop_command(requested_command) and np.all(
                np.abs(command) < np.array([0.02, 0.02, 0.03])
            )
            if stopping:
                command[:] = 0.0
                if stand_anchor_position is None:
                    stand_anchor_position = position_before.copy()
                    stand_anchor_yaw = yaw_before
                policy_command = standing_policy_command(
                    stand_anchor_position,
                    stand_anchor_yaw,
                    position_before,
                    yaw_before,
                    linear_velocity_before,
                    angular_velocity_before[2],
                )
            else:
                stand_anchor_position = None
                stand_anchor_yaw = None
                stand_action_steps = 0
                stand_pose_locked = False
                if canonical_stand_action is None:
                    stand_action_sum = None
                    stand_action_samples = 0
                policy_command = command
            command_term.vel_command_b[0, 0] = float(policy_command[0])
            command_term.vel_command_b[0, 1] = float(policy_command[1])
            command_term.vel_command_b[0, 2] = float(policy_command[2])
            rotation_before = rotation_matrix_from_wxyz(quaternion_before)
            lidar_position = position_before + rotation_before @ np.array([0.0, 0.0, args.lidar_height])
            lidar.set_world_pose(
                position=lidar_position,
                orientation=np.asarray(quaternion_before, dtype=np.float64),
            )

            with torch.inference_mode():
                pose_mix = 0.0
                if controller is not None:
                    actions = controller.act(policy_command, sim_time)
                else:
                    policy_actions = policy(policy_observation(observations, device))
                    if stopping:
                        stand_action_steps += 1
                        warmup_steps = max(1, int(round(args.stand_action_warmup / step_dt)))
                        transition_steps = max(1, int(round(args.stand_action_transition / step_dt)))
                        if canonical_stand_action is None:
                            if stand_action_sum is None:
                                stand_action_sum = torch.zeros_like(policy_actions)
                            if stand_action_samples < warmup_steps:
                                stand_action_sum += policy_actions
                                stand_action_samples += 1
                            else:
                                canonical_stand_action = stand_action_sum / float(stand_action_samples)
                        if canonical_stand_action is None or stand_action_steps <= warmup_steps:
                            actions = policy_actions
                        else:
                            transition_progress = min(
                                1.0,
                                (stand_action_steps - warmup_steps) / float(transition_steps),
                            )
                            pose_mix = (1.0 - args.stand_action_blend) * transition_progress
                            actions = (1.0 - pose_mix) * policy_actions + pose_mix * canonical_stand_action
                            if transition_progress >= 1.0 and not stand_pose_locked:
                                # Braking shifts the base slightly. Once both feet
                                # settle, hold this position instead of taking a
                                # recovery step.
                                stand_anchor_position = position_before.copy()
                                stand_anchor_yaw = yaw_before
                                stand_pose_locked = True
                    else:
                        actions = policy_actions
                if previous_action is None:
                    action_delta = 0.0
                else:
                    action_delta = float(torch.mean(torch.abs(actions - previous_action)).item())
                previous_action = actions.clone()
                observations, _, _, _ = env.step(actions)

            sim_time += step_dt
            step_count += 1
            if step_count % max(1, args.scan_decimation) == 0:
                lidar_frame = lidar.get_current_frame()
                points = lidar_frame.get("point_cloud")
                if points is not None:
                    scan_data = {"data": np.asarray(points)}
                    intensity = lidar_frame.get("intensity")
                    if intensity is not None:
                        scan_data["intensity"] = np.asarray(intensity)
                else:
                    scan_data = None
                published = ros.publish_lidar(sim_time, scan_data)

                # Keep startup failures visible instead of silently exposing a
                # ROS publisher that never emits messages.
                if not published and ros.lidar_attempts <= 20:
                    keys = list(scan_data.keys()) if isinstance(scan_data, dict) else None
                    data = scan_data.get("data") if isinstance(scan_data, dict) else None
                    print(
                        f"[LIDAR DEBUG] attempt={ros.lidar_attempts} "
                        f"keys={keys} data_shape={getattr(data, 'shape', None)} "
                        f"last_fail={ros.lidar_last_fail}",
                        flush=True,
                    )
            position = robot.data.root_pos_w[0].detach().cpu().numpy()
            quaternion = robot.data.root_quat_w[0].detach().cpu().numpy()
            yaw = yaw_from_wxyz(quaternion)
            linear_velocity_body = robot.data.root_lin_vel_b[0].detach().cpu().numpy()
            linear_velocity_world = robot.data.root_lin_vel_w[0].detach().cpu().numpy()
            angular_velocity_body = robot.data.root_ang_vel_b[0].detach().cpu().numpy()
            acceleration_world = (linear_velocity_world - previous_world_velocity) / step_dt
            previous_world_velocity = linear_velocity_world.copy()
            specific_force_world = acceleration_world + np.array([0.0, 0.0, 9.80665])
            specific_force_body = rotation_matrix_from_wxyz(quaternion).T @ specific_force_world
            ros.publish_state(
                sim_time,
                position,
                quaternion,
                linear_velocity_body,
                angular_velocity_body,
                specific_force_body,
            )

            if step_count % 100 == 0:
                print(
                    f"[G1 NAV] t={sim_time:7.2f}s pose=({position[0]:+.2f}, {position[1]:+.2f}, "
                    f"{yaw:+.2f}) cmd=({command[0]:+.2f}, {command[1]:+.2f}, {command[2]:+.2f}) "
                    f"policy=({policy_command[0]:+.2f}, {policy_command[1]:+.2f}, "
                    f"{policy_command[2]:+.2f}) stand={stopping} pose_mix={pose_mix:.2f} "
                    f"action_delta={action_delta:.4f} "
                    f"lidar={ros.lidar_publishes}/{ros.lidar_attempts} last_fail={ros.lidar_last_fail}",
                    flush=True,
                )

            if not args.fast:
                remaining = step_dt - (time.monotonic() - wall_start)
                if remaining > 0.0:
                    time.sleep(remaining)
    finally:
        try:
            lidar.pause()
        except Exception:
            pass
        try:
            timeline.stop()
        except Exception:
            pass
        ros.close()
        env.close()
        simulation_app.close()


if __name__ == "__main__":
    main()
