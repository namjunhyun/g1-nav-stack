# Unitree G1 Full Warehouse FAST-LIO + Nav2

Isaac Sim 5.1의 G1 보행 정책을 Full Warehouse에서 실행하고, 32채널 RTX
LiDAR와 IMU를 spark_fast_lio에 연결해 odometry를 추정한다. slam_toolbox는
Nav2가 사용하는 2D 점유맵을 만들고, Nav2는 경로 계획과 장애물 회피를 담당한다.
/ground_truth/odom은 비교·진단용일 뿐 SLAM이나 Nav2 입력으로 사용하지 않는다.

LiDAR 장착 높이는 실제 G1의 Mid-360 위치에 맞춰 base_link(pelvis) 위
0.4602 m로 고정한다(`g1_29dof.urdf`: pelvis→torso 0.044 m + torso→mid360
0.41618 m). 직립 시 지면 기준 약 1.20 m이며, 시뮬레이터 `--lidar_height`,
FAST-LIO `extrinsic_T`, 런치의 base_link→lidar_link static TF가 모두 이 값을
공유해야 한다. 실기 이전 시 참고: 실제 로봇의 Mid-360은 pitch 2.3°로 앞으로
기울고 상하반전(livox_frame roll π) 장착이지만, 시뮬에서는 수평 정립 장착으로
단순화했다.

## 데이터 흐름

    Isaac Sim G1 + Hesai XT32
      ├─ /lidar/points + /imu/data ──> FAST-LIO ──> /odom + odom->base_link
      ├─ /scan ──────────────────────> slam_toolbox / Nav2 costmaps
      └─ /ground_truth/odom ─────────> diagnostics only

    slam_toolbox: map->odom + /map
    Nav2: map path -> smoothed /cmd_vel -> G1 locomotion policy

## 빌드

spark-fast-lio가 이 패키지와 같은 src 아래에 있어야 한다.

    cd /home/junhyun/g1_isaac_nav_ws
    source /opt/ros/jazzy/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    colcon build --symlink-install
    source install/setup.bash

Isaac Sim은 번들 ROS 라이브러리를 사용하므로 항상 아래 스크립트로 시작한다.

    cd /home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav
    ./scripts/run_sim.sh

GUI가 필요 없으면 --headless, 짧은 확인은 --headless --steps 300을 붙인다.

## 매핑

시뮬레이터를 먼저 띄운 다음 별도 터미널에서 실행한다.

    source /opt/ros/jazzy/setup.bash
    source /home/junhyun/g1_isaac_nav_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    ros2 launch g1_isaac_nav mapping.launch.py

FAST-LIO 초기화가 끝난 뒤 teleop으로 창고를 돌고 루프를 닫는다.

    ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
      -p stamped:=false -r cmd_vel:=/cmd_vel
    ros2 run nav2_map_server map_saver_cli -f \
      /home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/maps/g1_factory

저장된 SLAM 맵 대신 USD 충돌 형상에서 전체 창고 기준맵을 다시 만들려면 다음을
실행한다.
기본 2D 맵은 G1 모델 높이에 맞춰 z=0.12~1.40 m의 충돌체만 투영하므로,
로봇 위로 통과 가능한 천장 보·배관은 Nav2 경로를 막지 않는다.
/scan은 AMCL과 Nav2 obstacle layer가 모두 수신할 수 있게 reliable QoS로 발행한다.
물리·보행 제어 주기는 그대로 유지하고, 무거운 RTX 렌더링만 LiDAR 스캔 주기인
10 Hz에 맞춰 실행해 시뮬레이션 속도가 불필요하게 떨어지지 않게 했다.

    env -u CONDA_PREFIX -u CONDA_DEFAULT_ENV -u PYTHONPATH \
      /home/junhyun/IsaacLab/isaaclab.sh -p \
      /home/junhyun/g1_isaac_nav_ws/src/g1_isaac_nav/scripts/generate_factory_map.py

## 내비게이션

시뮬레이터를 같은 시작 위치로 재시작하고 다음을 실행한 뒤 RViz에서
2D Pose Estimate, 이어서 Nav2 Goal을 지정한다.

    source /opt/ros/jazzy/setup.bash
    source /home/junhyun/g1_isaac_nav_ws/install/setup.bash
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    ros2 launch g1_isaac_nav navigation.launch.py

기본 보행기는 Unitree가 unitree_rl_gym에 공개한 사전학습 G1 보행 정책
(`~/unitree_rl_gym/deploy/pre_train/g1/motion.pt`)이다. 실기 배포와 동일한
규약(47관측·12액션, 0.8 s 보행 위상, deploy kp/kd·기본자세)을 시뮬 안에서
재현했고, 정지 명령에서도 위상이 계속 돌아 제자리걸음으로 균형을 잡는다
(실기와 동일한 거동). 예전 자가학습 flat 정책은 `--policy_format rsl_rl
--checkpoint <경로>`로 그대로 쓸 수 있다.
순항 속도와 시뮬레이터 상한은 Unitree 정책의 학습 범위(max_cmd)에 맞춰 전진
0.80 m/s로 제한했다. 횡이동 제한은 0.45 m/s, 회전 제한은 0.80 rad/s로 설정했다.
가속·감속 slew limiter와 Nav2 velocity smoother를 함께 사용해 명령 급변을
줄였다. /cmd_vel이 0.5초 이상 끊기면 정지한다. 정지 구간에서는 보행
정책의 균형 출력은 유지하면서 시작 시 검증한 양발 평균 자세로 천천히 수렴시켜
발 구름을 줄인다.

저장 지도와 AMCL 대신 현재 LiDAR로 SLAM 지도를 만들면서 바로 주행하려면
다음을 실행한다. 이 모드에서는 2D Pose Estimate가 필요 없다.

    ros2 launch g1_isaac_nav slam_navigation.launch.py

## 확인

    ros2 topic hz /lidar/points
    ros2 topic hz /imu/data
    ros2 topic hz /scan
    ros2 topic hz /odom
    ros2 topic echo /ground_truth/odom --once
    ros2 run tf2_ros tf2_echo odom base_link
    ros2 run tf2_ros tf2_echo base_link lidar_link
