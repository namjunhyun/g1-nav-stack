*(English version: [README.md](README.md))*

# G1 실기체 내비게이션 (Real-Hardware Navigation)

실제 Unitree G1 휴머노이드 + Livox MID360 라이다로 FAST-LIO 매핑을 수행하고,
Nav2로 웨이포인트 자율주행을 시키며, UDP 속도 브릿지로 Nav2의 `/cmd_vel`을
실제 로봇의 걸음으로 변환하는 스택입니다.
매핑, 로컬라이제이션, 웨이포인트/방 단위 내비게이션, 그리고 상위 판단
모듈이 붙어 쓸 수 있는 상태 인터페이스까지를 담은 저수준 실행 스택입니다.


## 데모

### 로봇 실물

<img src="docs/media/g1_walking.gif" width="300" alt="G1이 실험실 바닥을 걸어가는 모습" />

G1이 자기 다리로 실험실을 걸어가는 모습입니다 -- 뒤로 끌리는 흰 UTP 선이
데스크탑과의 직결 랜선입니다. SLAM과 Nav2는 데스크탑에서 돌기 때문에
(젯슨 혼자서는 감당이 안 됩니다) 이 선으로 라이다 데이터가 올라가고 속도
명령이 내려옵니다. 자세한 구성은 [아키텍처](#아키텍처)를 보세요.

아래의 모든 내용이 바로 이 로봇 위에서 돌아갑니다. 화면 녹화보다 이걸 먼저
보는 편이 낫습니다. [내비게이션 튜닝](#내비게이션-튜닝-현재-값)에 나오는
숫자들이 결국 무엇에 대한 이야기인지가 여기 있기 때문입니다 -- 최소 보행
속도가 존재하고, 한 걸음보다 좁게 제동할 수 없으며, 잘못 다루면 넘어지는
실물 기계입니다.

### 방 단위 자율주행

![방 좌표 등록 및 자율주행 데모](docs/media/room_navigation_demo.gif)

실기 G1으로 촬영한 화면입니다 (2026-08-10).

<img src="docs/media/room_zones_abcd.png" width="360" alt="실험실 지도를 A~D 네 방으로 나눈 그림" /> <img src="docs/media/rviz_rooms_live.png" width="440" alt="실기 G1의 RViz 화면에 표시된 A~D 방" />

실험실 지도를 A~D 네 방으로 나눈 그림입니다. 점은 방마다 정한 목표 위치, 화살표는 도착했을 때 로봇이 바라보는 방향입니다. 빨간 X는 바닥에 테이프로 표시한 출발점(지도 원점)이고, 빨간 막대는 장애물 위치입니다. 오른쪽은 같은 네 방을 실기 로봇의 RViz에서 본 화면입니다(2026-09-05). 실시간 코스트맵과 라이다 스캔 위에 방 경계와 목표 화살표가 그려져 있고, 로봇은 D방에 서 있습니다.

- **좌표 설정**: 왼쪽 RViz는 FAST-LIO + slam_toolbox가 실시간으로 만드는
  지도이고, 오른쪽 창이 Room Manager GUI(`scripts/start_room_gui.sh`, 또는
  `ros2 run g1_isaac_nav room_manager_gui`)입니다. 로봇을 원하는 위치까지
  보낸 뒤 **Use robot pose**를 누르면 현재 좌표(x, y, yaw)가 그대로
  입력되므로 좌표를 손으로 옮겨 적을 필요가 없습니다. 이름을 지어
  **Add / Update** 하면 `/g1_nav/room_markers` 토픽을 통해 RViz에 화살표와
  `이름 (x, y)` 라벨로 즉시 표시되고, **Save to rooms.yaml**로
  `config/rooms.yaml`에 저장됩니다.
- **이동**: 표에서 방을 고르고 **Go to selected**를 누르면 그 좌표로
  자율주행합니다. 창 아래쪽에 로봇의 현재 위치와 주행 상태
  (`NAVIGATING` / `REACHED` / `BLOCKED_UNREACHABLE`)가 실시간으로 표시되며,
  이 상태값이 곧 상위 판단 모듈에 넘겨줄 인터페이스입니다. RViz에서 직접
  **Publish Point**로 한 번 클릭해 목표를 주는 것도 가능합니다.
- **정지 (2단계)**: 상황에 따라 골라 쓰도록 두 가지를 둡니다.
  - **Stop here** (주황): `/g1_nav/cancel`에 `Bool true`를 퍼블리시합니다.
    `nav_feedback_server`가 진행 중인 Nav2 목표를 취소하고 로봇은
    **선 자세를 유지**합니다 -- Nav2가 `/cmd_vel` 발행을 멈추면 브릿지의
    0.5초 stale 워치독이 속도를 0으로 만들고, 로봇은 걷던 걸음을 마치고
    제자리에 섭니다. Running Mode가 유지되므로 곧바로 다음 목표를 줄 수
    있습니다. 터미널에서는 `bridge/desktop/stop.sh`.
  - **E-STOP** (빨강): 로봇을 **댐프**시켜 힘을 뺍니다. 위험 상황용이며,
    복구하려면 리모컨으로 다시 기립시키고 브릿지를 재시작해야 합니다.
    터미널에서는 `bridge/desktop/estop.sh`.

### 온보드 카메라 물체 인식

![세 종류를 동시에 검출한 화면](docs/media/object_detection_multiclass.png)

2026-08-10 촬영 -- 실기체에서 인식 경로를 처음으로 end-to-end로 돌린
결과입니다. G1에 달린 RealSense D435i의 컬러 영상을 Jetson에서 인코딩해
데스크탑에서 디코딩하고, 거기에 YOLO-World의 검출 결과를
`bridge/desktop/object_view.py`가 다시 그려 넣은 화면입니다.

한 번의 요청에 세 종류를 함께 넣었습니다 -- `person, chair, laptop` -- 그리고
검출기는 이 셋을 **한 번의 추론으로 동시에** 찾습니다. 클래스마다 처음
등장한 순서대로 고유한 색이 배정되고, 위쪽 검은 배너의 색 칩이 박스 색과
같기 때문에 "저 박스가 무슨 클래스지?"를 눈으로 바로 알 수 있습니다. 왼쪽의
초록색 **FOUND**가 `/g1_perception/verify_object_found` 값이며, 요청한
클래스 중 **하나라도** 현재 프레임에 있으면 true입니다.

이 프레임에서는 사람 2명(0.84, 0.81)과 의자 3개(0.32, 0.29, 0.27)를
찾았습니다. 성공 사진으로만 보지 말고, 두 가지는 있는 그대로 읽어야 합니다.

- **`laptop`은 요청했는데 검출되지 않았습니다.** 화면에 노트북이 분명히
  보이는데도 그렇습니다. 그런데도 `FOUND`가 true인 이유는 사람이 잡혔기
  때문입니다 -- 이 플래그는 요청한 클래스들에 대한 프레임 단위 OR이지
  "전부 다 있다"는 뜻이 아닙니다. *어떤* 클래스가 보였는지 알아야 한다면
  `/g1_perception/verify_object_result`의 `class_id`를 확인하세요.
- **의자 점수는 임계값(`CONF_THRESHOLD` 0.25) 바로 위에 걸쳐 있습니다.**
  사람이 0.8대인 것과 대조적이고, 가장 큰 "chair 0.27" 박스는 의자가 아니라
  앉아 있는 사람을 감싸고 있습니다. 오픈보캐뷸러리 검출은 충분히 학습되지
  않은 클래스 이름에 대해 눈에 띄게 약합니다 -- 0.27짜리 검출은 사실이
  아니라 힌트로 취급하세요. 임계값을 올리면 의자가 통째로 사라지기 때문에
  아직 0.25로 두고 있습니다.

학습이나 파인튜닝은 전혀 하지 않았습니다. YOLO-World는 오픈보캐뷸러리
모델이라, 요청 시점에 CLIP 텍스트 인코더가 클래스 이름을 인코딩합니다.
즉 문자열만 퍼블리시하면 어떤 명사든 찾게 시킬 수 있습니다. 실행 방법은
[물체 인식](#물체-인식-온보드-카메라) 절을 보세요.

> 방 좌표는 **저장된 지도(frozen map)** 기준일 때만 세션 간 유지됩니다.
> 라이브 SLAM 상태에서는 매번 원점이 달라지므로,
> `src/g1_isaac_nav/scripts/save_map.sh`로 지도를 저장한 뒤
> `navigation_frozen.launch.py`로 주행하세요.


> **안전: 반드시 감시자(spotter)를 둔 상태에서만 운용하세요.** 다만 이제
> 그 이유가 "아무것도 장애물을 못 피해서"는 아닙니다. 2026-08-10부로
> 장애물 회피는 켜져 있고 동작합니다. 대신 spin/backup 복구가 없고 무인
> 주행을 해본 적이 없습니다 -- [안전](#안전) 절 참고.

## 아키텍처

```
Jetson (로봇 온보드 컴퓨트, eth1로 데스크탑과 직결)
  - livox_ros_driver2      -> /livox/lidar, /livox/imu (실제 MID360 데이터)
  - bridge/jetson/udp_to_loco.py -- ROS를 전혀 쓰지 않음: 순수 파이썬 +
    unitree_sdk2py. 9870 포트로 들어오는 JSON UDP 속도 패킷을 받아
    20 Hz loco_client.SetVelocity() 제어 루프를 돌린다.
  - bridge/jetson/realsense_rgb_stream.py -- RealSense 컬러 영상만 H.264
    RTP로 인코딩해, 데스크탑의 UDP 5600(검출기)과 5601(뷰어)로 동시 전송

Desktop (연산이 더 무거운 쪽, 로봇 내부 스위치에 직결)
  - spark_fast_lio (src/spark-fast-lio, 패치 적용 -- 아래 참고)
  - slam_toolbox    -> /map            (라이브 매핑, 또는 저장된 맵에 대한
                                        로컬라이제이션)
  - pointcloud_to_laserscan -> /scan   (3D 포인트클라우드에서 만든 가짜 2D 스캔)
  - Nav2 (planner/controller/bt_navigator/velocity_smoother)
  - RViz (커스텀 설정: 탑다운 뷰, 클릭 한 번으로 목표점 지정)
  - bridge/desktop/cmd_vel_udp_sender.py -- 로컬에서 /cmd_vel을 구독해
    20 Hz로 Jetson에 UDP 전달
  - bridge/desktop/click_to_goal.py -- "Publish Point" 한 번 클릭으로
    Nav2 목표 지정
  - src/g1_isaac_nav/g1_isaac_nav/nav_feedback_server.py -- 외부 호출자용
    표준 NAVIGATING / REACHED / BLOCKED_UNREACHABLE 인터페이스
  - src/g1_isaac_nav/g1_isaac_nav/room_goal_server.py -- 위 인터페이스 위에
    올린 방 이름("room_b") 단위 목표 지정
  - src/g1_isaac_nav/g1_isaac_nav/room_manager_gui.py -- 방을 정의·시각화·
    주행시키는 운영자용 GUI
  - src/g1_isaac_nav/g1_isaac_nav/object_verifier.py -- RTP 스트림(UDP 5600)
    위에서 도는 YOLO-World 오픈보캐뷸러리 검출기
  - bridge/desktop/object_view.py -- 운영자용 창: 같은 영상(UDP 5601)에
    검출기의 박스를 그려서 보여줌
```

네트워크: 두 장비 모두 `ROS_DOMAIN_ID=1`을 쓰고, CycloneDDS를
`eth1`/`enp3s0` 직결 인터페이스로 고정합니다(`bridge/cyclonedds/`
참고). 두 장비 모두 다른 네트워크 인터페이스(집 wifi 등)도 갖고 있어서
DDS 자동탐색이 헷갈려하기 때문에 필요한 조치입니다.

### 모션 경로를 ROS가 아니라 UDP로 바꾼 이유

예전의 `bridge/jetson/cmd_vel_passthrough.py`(지금은 삭제됨)는 Jetson의
**ROS 2 Foxy**에서 rclpy 노드를 띄워, **Jazzy** 데스크탑이 퍼블리시하는
`/cmd_vel`을 구독하는 구조였습니다. 이 버전 교차 DDS 링크가 주행 도중
조용히 죽는 일이 반복됐습니다(`rmw_cyclonedds`의 `serdata.cpp`
역직렬화 에러가 계속 뜨고, 퍼블리셔는 멀쩡히 계속 보내는데 구독 쪽으로만
메시지가 안 들어옴). 증상은 "로봇이 갑자기 명령을 안 듣는다"로 보였지만,
SDK RPC 자체는 실제로 호출되기만 하면 매번 정상 동작했습니다.

교체된 구조는 이 구간을 둘로 나눕니다.

- **`bridge/desktop/cmd_vel_udp_sender.py`** -- ROS 구독이 이제 같은 장비,
  같은 ROS 버전 안에서만 일어납니다. 최신 목표값을 작은 JSON 데이터그램으로
  `192.168.123.174:9870`에 보내는데, `/cmd_vel`이 올 때마다 즉시 한 번,
  그리고 고정 20 Hz 타이머(`SEND_PERIOD` 0.05)로 한 번씩 보냅니다.
  `CMD_STALE_TIMEOUT`(0.3초)보다 오래된 목표값은 재전송하지 않고 대신
  명시적으로 0을 보냅니다 -- Nav2가 죽었을 때 "로봇이 멈춘다"가 되지,
  "마지막 명령대로 계속 걸어간다"가 되지 않게 하기 위함.
- **`bridge/jetson/udp_to_loco.py`** -- ROS를 아예 안 쓰므로 조용히 구독이
  끊길 여지 자체가 없습니다. 20 Hz 제어 루프(`CONTROL_PERIOD` 0.05)가
  `SetVelocity`를 호출하고, 값이 안 바뀌어도 0.2초(`HEARTBEAT_PERIOD`)마다
  하트비트로 재전송하며, 0.5초(`STALE_TIMEOUT`) 동안 패킷이 없으면 속도를
  0으로 만듭니다. `SETVELOCITY_DURATION`은 1.0초 -- 하트비트가 있으니
  걷는 도중 만료될 일이 없을 만큼은 길고, 프로세스가 강제 종료됐을 때
  폭주 거리가 최고속도 기준 약 1 duration(현재 `MAX_VX` 기준 **약 0.35 m**)
  으로 묶일 만큼은 짧습니다. (코드 주석에는 아직 "~0.25 m"라고 적혀
  있는데, 이는 상한이 0.25였던 시절의 값입니다. 주석이 낡은 것이고, 여기
  숫자는 현재 상수로 다시 계산한 값입니다.)
  상한값: `MAX_VX 0.35`, `MAX_VY 0.20`, `MAX_VYAW 0.60`. 2026-08-10에
  0.25/0.15/0.35에서 올렸는데, 실측된 최소 보행속도가 ~0.20 m/s라 0.25
  상한으로는 Nav2가 쓸 수 있는 구간이 거의 남지 않았기 때문입니다.

`udp_to_loco.py`에는 안전장치 두 개가 들어 있습니다.

- **FSM 워치독(1 Hz).** 로봇이 아무 명령 없이도 Running Mode에서 조용히
  빠져나올 수 있습니다(실측: 801 -> 706/스쿼트). 그 뒤로는 모든
  `SetVelocity`가 `code=0`을 반환하면서 무시됩니다. 브릿지는 1초에 한 번
  `GET_FSM_ID`를 조회해 801이 아닌 순간 크게 경고를 찍습니다.
  **로봇이 안 움직이면 이 로그 줄부터 확인하세요.**
- **`snap_to_gait_min()`** 은 "0이거나 `MIN_LIN` 이상" 불변식을 SDK 직전
  마지막 지점에서 강제합니다. 그래서 Nav2의 어떤 컨트롤러/스무더가 명령을
  만들었든 상관없이 성립합니다. `ZERO_EPS`(0.03) 미만이면 진짜 정지 명령을
  보내고, 그 사이 ~ `MIN_LIN`(**0.22**) 구간이면 `(vx, vy)` 벡터를 0.22까지
  방향 유지한 채 키우면서 **`vyaw`도 같은 배율로 함께 키웁니다.** 명령된
  경로 곡률(omega/v)을 보존하기 위해서입니다 -- 병진속도만 올리면 모든
  곡선이 완만해지면서 코너를 잘라먹게 됩니다. 제자리 회전만 있는 경우에는
  `MIN_ANG`(**0.50**)까지 올립니다. 0.50이 왜 튜닝 가능한 값이 아니라
  하한선인지는 아래 "실전에서 얻은 교훈"을 보세요.

## 실행 방법

장비당 명령 한 줄이면 됩니다. 두 스크립트 모두 기존 프로세스를 먼저
정리합니다 -- RViz 중복 실행, 남아있는 `static_transform_publisher` 6개,
SDK 리스를 아직 쥐고 있는 예전 브릿지 때문에 디버깅 시간을 크게 낭비했었습니다.

**Jetson** (데스크탑에서 실행; 먼저 현재 브릿지를 `scp`로 배포하므로 Jetson이
낡은 사본을 돌릴 수가 없습니다):
```
scripts/start_jetson.sh
```
Livox 드라이버와 `udp_to_loco.py`를 띄운 뒤, 실행 중인 프로세스와 브릿지
기동 로그를 출력합니다 -- **FSM 라인이 801인지 꼭 확인하세요.**

**로봇**: 브릿지 실행 전(또는 실행 중)에 물리 리모컨으로 기립시킵니다.
L2+B(Damp) → L2+UP(Ready) → 발이 바닥에 완전히 닿게 → **R2+A(Running Mode)**.
브릿지는 설계상 FSM 명령을 전혀 보내지 않습니다. 그 뒤에는 리모컨을 켜둔
채로 둬도 됩니다 -- 간섭하지 않습니다(2026-08-10 검증, 아래 교훈 참고).

**Desktop**:
```
scripts/start_desktop_nav.sh              # 라이브 SLAM + Nav2 (RegulatedPurePursuit)
scripts/start_desktop_nav.sh mppi         # 라이브 SLAM + Nav2 (MPPI, 미검증)
scripts/start_desktop_nav.sh frozen ~/g1_isaac_nav_ws/maps/office   # 저장된 맵
```
선택한 Nav2 스택과 함께 `cmd_vel_udp_sender.py`, `nav_feedback_server`,
`room_goal_server`, `click_to_goal.py`를 띄우고 모든 로그를 `logs/`에
남깁니다.

**방 관리 GUI** (일부러 분리해 뒀습니다 -- 운영자 도구라서 스택을
재시작해도 살아있는 편이 편합니다):
```
scripts/start_room_gui.sh
```

그다음 RViz에서 **Publish Point** 툴로 맵 위 로봇 근처를 한 번 클릭하면
됩니다(`click_to_goal.py`가 클릭 지점과 현재 로봇 위치로 목표 yaw를 계산).
2D Goal Pose를 써도 됩니다.

정지는 언제든 두 가지 중 하나: `bridge/desktop/stop.sh`(목표만 취소, 선 자세
유지) 또는 `bridge/desktop/estop.sh`(댐프).

주행 중 유용한 명령:
```
ssh unitree@192.168.123.174 "tail -f /tmp/udp_loco.log"   # 로봇에 실제로 나가는 명령
ros2 topic echo /g1_nav/status                            # NAVIGATING / REACHED / BLOCKED_UNREACHABLE
```

앞으로 코드를 고칠 사람을 위한 메모: `scripts/start_desktop_nav.sh`,
`scripts/start_room_gui.sh`, `bridge/desktop/stop.sh`,
`src/g1_isaac_nav/scripts/save_map.sh`는 **의도적으로** `set -u`를 쓰지
않습니다 -- ROS의 `setup.bash`가 설정되지 않은 변수
(`AMENT_TRACE_SETUP_FILES`)를 읽기 때문에, `set -u`가 있으면 스크립트가 첫
줄에서 그대로 죽습니다. 되돌려 "고치지" 마세요.

<details>
<summary>수동 실행 명령 (스크립트가 안 될 때의 대안)</summary>

**Jetson** (라이다 드라이버):
```
ssh unitree@192.168.123.174
source /opt/ros/foxy/setup.bash && source ~/cyclonedds_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=~/cyclonedds_eth1.xml
export LD_LIBRARY_PATH=/usr/local/lib:$LD_LIBRARY_PATH
export ROS_DOMAIN_ID=1
ros2 launch livox_ros_driver2 msg_MID360_launch.py
```

**Jetson** (모션 브릿지 -- ROS 환경이 전혀 필요 없습니다):
```
scp bridge/jetson/udp_to_loco.py unitree@192.168.123.174:~/
ssh unitree@192.168.123.174 "export LD_LIBRARY_PATH=/usr/local/lib:\$LD_LIBRARY_PATH; python3 ~/udp_to_loco.py eth1"
```

**Desktop** (매핑 + Nav2 + RViz):
```
source /opt/ros/jazzy/setup.bash && source ~/ros2_ws/install/setup.bash && source install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI=file://$(pwd)/bridge/cyclonedds/cyclonedds_eth1_desktop.xml
export ROS_DOMAIN_ID=1
ros2 launch g1_isaac_nav slam_navigation_real.launch.py
python3 bridge/desktop/cmd_vel_udp_sender.py   # 이게 없으면 로봇은 절대 안 움직임
python3 bridge/desktop/click_to_goal.py        # 단일 클릭 웨이포인트 지원
```
</details>

## 내비게이션 튜닝 (현재 값)

전부 실제로 돌아가는 설정 파일인 `src/g1_isaac_nav/config/nav2_real.yaml`에서
가져온 값입니다. 기억에 남은 숫자를 믿지 말고 파일을 직접 읽으세요 --
2026-08-10 하루 동안만 해도 여러 번 바뀌었습니다.

| 항목 | 값 | 이유 |
|---|---|---|
| 플래너 | `nav2_navfn_planner::NavfnPlanner`, `tolerance: 0.5`, `use_astar: false`, `allow_unknown: true` | SmacPlanner2D에서 교체, 아래 교훈 참고 |
| 컨트롤러 | `RegulatedPurePursuitController`, `controller_frequency: 10.0` | 0.2 m/s로 걷는 로봇에 20 Hz는 오도메트리 노이즈만 증폭 |
| 순항 속도 | `desired_linear_vel: 0.28` | 실제로 걷는 것 확인됨 |
| 속도 하한 | `min_approach_linear_velocity: 0.22`, `regulated_linear_scaling_min_speed: 0.22` | 둘 다 실측 데드존 위 |
| 회전 명령 속도 | `rotate_to_heading_angular_vel: 0.50` | 브릿지의 `MIN_ANG` 이상이어야 회전이 무시되지 않음 |
| 도착 허용오차 | `xy_goal_tolerance: 0.10`, `yaw_goal_tolerance: 0.175` (10도) | 운영자 요청으로 타이트하게 |
| 골 체커 | `SimpleGoalChecker`, `stateful: true` | StoppedGoalChecker **아님**, 아래 교훈 참고 |
| 진행 체커 | `SimpleProgressChecker`, 0.30 m / 30.0 s | 데드존 스냅이 생긴 뒤로 "진행 없음"은 다시 진짜 정체를 뜻함 |
| 충돌 검사 | `use_collision_detection: true`, `max_allowed_time_to_collision_up_to_carrot: 1.2` | 2026-08-10 재활성화 |
| 풋프린트 | `[[0.28,0.30],[0.28,-0.30],[-0.24,-0.30],[-0.24,0.30]]`, padding 0.03 | 내접반경 약 0.27 m, 외접반경 0.4528 m |
| 인플레이션 (양쪽 코스트맵) | `inflation_radius: 0.30`, `cost_scaling_factor: 2.5` | 내접반경 바로 위. 0.55는 실내 통로를 막아버렸음 |
| 글로벌 코스트맵 | `plugins: [static_layer, obstacle_layer, inflation_layer]`, `track_unknown_space: false` | obstacle_layer 2026-08-10 복구 |
| 로컬 코스트맵 | 10x10 m rolling, 해상도 0.05, `plugins: [obstacle_layer, inflation_layer]` | |
| 복구 동작 | `behavior_plugins: [wait]` 뿐 | spin/backup은 의도적으로 제거 |
| BT | `config/navigate_to_pose_no_spin.xml`, 재계획 `RateController hz="3.0"` | 기본 BT에서 Spin/BackUp만 제거. 복구는 양쪽 코스트맵 클리어 후 `Wait 3.0` |
| 네비게이터 | `[navigate_to_pose]` 뿐 | `navigate_through_poses`의 기본 BT가 로드 시점에 spin 서버를 강제로 요구함 |
| 속도 스무더 | `max_velocity: [0.35, 0.20, 0.60]`, `min_velocity: [0.0, -0.20, -0.60]`, `deadband_velocity: [0,0,0]` | `allow_reversing`이 false라 vx 하한 0.0. 데드밴드는 브릿지 스냅에 위임 |

허용오차는 취향이 아니라 물리로 정해집니다. **로봇은 한 걸음보다 좁은
창 안으로 제동할 수 없고**(~0.22 m/s로 걷는 한 보행 주기),
**자기 회전 권한이 허용하는 것보다 미세한 yaw 창 안으로 정렬할 수도
없습니다**(0.5 rad/s 미만의 제자리 회전은 아예 무시됨). 0.10 m / 10도는
이미 한 걸음보다 좁으므로, 목표 근처에서 보정 걸음이 한두 번 더 나오는 것은
정상입니다. *허용오차*를 조이는 것은 안전하지만, 거기에 맞춰 *명령 속도*까지
조이는 것은 안전하지 않습니다 -- 실제로 시도했다가 제자리 회전이 완전히
망가졌습니다.

## Frozen map + MPPI (대안 경로, 실기 미검증)

방(room) 좌표는 저장된 맵에 대해서만 안정적입니다(라이브 SLAM은 로봇이
부팅한 자리가 곧 맵 원점이라 재시작마다 달라짐). frozen map 경로가 존재하는
가장 큰 이유가 이것입니다.

- `src/g1_isaac_nav/scripts/save_map.sh <저장경로>` -- 매핑 세션이 돌고 있는
  동안 포즈그래프를 직렬화하고(`<name>.posegraph` + `<name>.data`,
  slam_toolbox 로컬라이제이션이 필요로 하는 형식) **동시에**
  `nav2_map_server`용 점유격자(`.pgm`/`.yaml`)도 저장합니다.
- `src/g1_isaac_nav/config/slam_toolbox_localization.yaml` -- frozen
  포즈그래프에 대해 slam_toolbox를 `mode: localization`으로 돌립니다.
  스캔 매칭은 그대로 수행되고 `map->odom`도 계속 퍼블리시되지만, 맵 자체는
  절대 바뀌지 않습니다.
- `src/g1_isaac_nav/launch/navigation_frozen.launch.py` -- FAST-LIO +
  `pointcloud_to_laserscan` + slam_toolbox 로컬라이제이션 + MPPI 파라미터의
  Nav2. `map:=`에는 확장자를 뺀 기준 경로를 줍니다.
- `src/g1_isaac_nav/config/nav2_real_mppi.yaml` -- RegulatedPurePursuit
  대신 MPPI. `VelocityDeadbandCritic`
  (`deadband_velocities: [0.22, 0.0, 0.0]`)이 있어서, 데드존 속도를 브릿지에서
  뒤늦게 보정하는 게 아니라 컨트롤러가 애초에 *만들어내지 않도록* 합니다.
  vy 데드밴드를 일부러 0.0으로 둔 이유: 이 크리틱은 속도가 데드밴드 안쪽으로
  얼마나 깊이 들어갔는지에 벌점을 주기 때문에, 가중치 5000에서 횡방향
  데드밴드를 주면 항상 옆으로 치우치는 편향이 생깁니다. 각속도 데드밴드도
  0.0인데, 제자리 회전은 브릿지의 스냅에 맡기기 위해서입니다. Jazzy에서는
  파라미터 이름이 `deadband_velocities`(복수형)이고 Humble에서는
  `deadband_velocity`였다는 점에 주의하세요.

**frozen 경로는 이제 기본으로 `nav2_real.yaml`을 씁니다** -- 실제로 로봇을
움직여본 그 설정입니다. MPPI 파일을 기본값에서 뺀 이유는, 설정 두 벌을 손으로
맞춰 유지하려던 것이 바로 frozen 경로를 썩게 만든 원인이기 때문입니다.
2026-08-11까지 frozen 경로는 `SmacPlanner2D`, `inflation_radius: 0.55`,
`obstacle_layer` 없는 글로벌 코스트맵, 예전의 좁은 스캔 밴드 -- 즉 08-10에
고친 버그를 전부 그대로 갖고 있었습니다. 지금은 두 파일 모두 수정됐고 스캔
밴드는 `mapping_real.launch.py`와 공유합니다.

MPPI는 원리상 보행 데드존에 더 잘 맞으므로 그대로 남겨뒀지만, 명시적으로
선택해야 합니다.

```
ros2 launch g1_isaac_nav navigation_frozen.launch.py map:=<경로> \
  nav_params_file:=<share>/config/nav2_real_mppi.yaml
```

**MPPI도 frozen map도 실기에서는 한 번도 돌려본 적이 없습니다.** 설정이
서로 일치하고 로드된다는 것까지만 확인했습니다. 좁지 않은 공간에서 저속으로
시작하고, 재튜닝을 예상하세요.

## 외부 모듈에서 이 스택을 구동하기

외부 상위 판단 모듈은 ROS도, 같은 DDS 도메인도 필요 없이 JSON-over-TCP
API로 이 스택을 쓸 수 있습니다.

```
python3 bridge/desktop/nav_api.py            # 기본 localhost, LAN 개방은 --host 0.0.0.0
```

| 답하는 질문 | 명령 | 내부 토픽 |
|---|---|---|
| 어떤 방들이 있나 | `{"cmd":"list_rooms"}` | `/g1_nav/rooms` |
| 지금 어느 방인가 | `{"cmd":"where"}` | `/g1_nav/current_room` |
| **안 움직이고, 지금 어디까지 갈 수 있나** | `{"cmd":"reachable"}` | `/g1_nav/check_reachable` → `/g1_nav/reachable` |
| 거기로 가라 | `{"cmd":"goto","room":"office","wait":true}` | `/g1_nav/goto_room`, `/g1_nav/status` |
| 멈춰라 | `{"cmd":"cancel"}` | `/g1_nav/cancel` |
| 이 물체가 여기 있나, 없어졌나 | `{"cmd":"check_object","objects":["pen"]}` | `/g1_perception/check_object` |

의도적으로 설계한 세 가지가 이 인터페이스의 핵심입니다.

- **실패를 하나로 뭉개지 않습니다.** `BLOCKED_UNREACHABLE`(플래너가 경로
  없음이라고 답함)와 `BLOCKED_EN_ROUTE`(경로는 있었는데 따라가지 못함),
  `FAILED`(우리 스택이 고장남), `CANCELLED`은 전부 다른 값입니다. 이 중
  앞의 둘만이 세계에 대한 정보입니다. 2026-08-11 전까지는 이 모든 것이 —
  **호출자가 스스로 보낸 취소까지 포함해서** — `BLOCKED_UNREACHABLE`로
  보고됐고, 그래서 도달가능성을 추론하는 쪽이 자기 정지 명령을 보고
  "그 방은 못 간다"는 잘못된 결론을 낼 수 있었습니다.
- **걷지 않고 도달가능성만 물을 수 있습니다.** `check_reachable`은
  `ComputePathToPose`(`use_start: false`)로 Nav2의 **플래너만** 돌려서
  후보별로 도달 가능 여부와 `path_length_m`을 돌려줍니다. 즉 "요청을
  만족하는 장소 중 갈 수 있는 곳이 하나도 없다"가, 후보마다 직접 걸어가
  실패해봐야 아는 게 아니라 하나의 질의가 됩니다.
- **"못 봤다"를 "없다"로 보고하지 않습니다.** 질의 자체가 실패하면 판정
  없이 `{"ok": false, "error": ...}`를 주고, 물체 확인도 관측 프레임이
  부족하면 `absent`가 아니라 `inconclusive`를 냅니다.

가짜 Nav2 상대로 검증했습니다(`test/interface/`, 로봇 불필요).
**아직 실기에서는 돌려보지 않았습니다** —
`test/interface/run_tests.sh`로 재현할 수 있습니다.

## 방 이름으로 목표 지정

`room_goal_server`는 외부 상위 판단 모듈이 좌표 대신 의미론적 목표를 쓸 수
있게 해주는 얇은 변환 계층이며, 기존 피드백 인터페이스 위에 그대로 얹힙니다.

```
ros2 run g1_isaac_nav room_goal_server
ros2 topic pub -1 /g1_nav/goto_room std_msgs/msg/String "{data: 'room_b'}"
ros2 topic echo /g1_nav/status     # NAVIGATING -> REACHED (또는 BLOCKED_UNREACHABLE)
```

방 이름을 `src/g1_isaac_nav/config/rooms.yaml`에서 찾아(파일 mtime이 바뀌면
다시 읽으므로 GUI의 **Save to rooms.yaml**이 재시작 없이 즉시 반영됩니다)
`map` 프레임 `PoseStamped`로 만들어 `/g1_nav/goal`에 퍼블리시하고, 그것을
`nav_feedback_server`가 그대로 받아 처리합니다. 모르는 이름이 오면 같은
`/g1_nav/status` 채널로 `UNKNOWN_ROOM:<이름>`을 보고합니다.

`/g1_nav/status`에 실제로 나오는 값 전체: `NAVIGATING`, `REACHED`,
`BLOCKED_UNREACHABLE`, `CANCELLED`(`/g1_nav/cancel`에 대한 응답),
`UNKNOWN_ROOM:<이름>`. 참고로 목표를 취소하면 `CANCELLED` 뒤에
`BLOCKED_UNREACHABLE`도 따라 나옵니다 -- `nav_feedback_server`가 SUCCEEDED가
아닌 모든 액션 결과(ABORTED와 CANCELED 모두)를 그 한 값으로 뭉뚱그리기
때문입니다.

방 항목에는 **모양이 다른 두 가지**가 들어갑니다. 이 둘을 섞는 게 흔한
실수입니다.

```yaml
office:
  x: 1.0            # 목표 지점 -- "office로 가"가 실제로 걸어가는 곳
  y: 1.0
  yaw: 0.0          # 도착 후 바라볼 방향
  polygon:          # 영역 -- 어디까지가 "office 안"인가
    - [0.0, 0.0]
    - [4.0, 0.0]
    - [4.0, 3.0]
    - [0.0, 3.0]
```

영역은 `/g1_nav/current_room`, 즉 관측을 어느 장소에 귀속시킬지를 정하는 데
쓰이고 목표로는 절대 쓰이지 않습니다. 대안인 `radius`(원)보다 다각형을
권장하는 이유는 실제 방이 사각형이기 때문입니다 -- 4x3 m 방의 모서리까지
닿는 원은 복도까지 먹고, 방 안에 얌전히 들어가는 원은 모서리를 놓칩니다.

가장 빠른 방법은 Room Manager GUI의 **Draw rectangle in RViz**입니다. 한쪽
벽을 따라 두 점을 찍고, 방을 가로질러 아무 데나 한 점을 더 찍으면 됩니다.
앞의 두 점이 길이와 **각도**를 함께 정하고 세 번째 점은 깊이만 주므로,
맵에 대해 비스듬한 방도 그대로 됩니다(맵 원점이 로봇이 부팅한 자리라 축에
정렬된 방은 거의 없습니다). 세 번째 클릭이 모서리에 정확히 안 닿아도 되는데,
먼 쪽 모서리가 벽 안에 있을 때 이게 중요합니다. 이상한 모양의 방은
**Add corner here**로 로봇을 모서리마다 걸어가며 찍으면 됩니다.

드로잉은 RViz 커스텀 플러그인을 만드는 대신 기본 Publish Point 툴을 빌려
씁니다. 그런데 그 툴은 `click_to_goal`과 공유되므로, GUI가 그리는 동안
`/g1_nav/region_capture`를 발행하고 `click_to_goal`이 클릭을 무시합니다 --
안 그러면 모서리를 찍을 때마다 로봇이 걸어갑니다.

외곽선은 찍는 즉시 RViz에 그려지므로, 복도를 삼키거나 옆방과 겹치는 걸 그
자리에서 볼 수 있습니다 -- 나중에 관측이 엉뚱한 방에 기록되는 형태로
드러나는 대신에요. 경계 판정은 `room_geometry.py` 한 곳에 있고 모든 소비자가
이를 공유하므로 서로 어긋날 수 없습니다.

**현재 `rooms.yaml`의 좌표는 자리표시자(PLACEHOLDER)입니다**(`N`은 원점,
`room_b`는 `x: -2.0`). 맵을 저장하고 frozen 모드로 재기동한 뒤, 로봇을 각 방
중앙으로 보내 GUI에서 **Use robot pose**를 눌러 채워 넣어야 합니다.

## 물체 인식 (온보드 카메라)

프로세스 세 개를 이 순서로 띄웁니다.

```
# 1. Jetson: RealSense 컬러 -> H.264 RTP, UDP 5600과 5601로 동시 송출
scp bridge/jetson/realsense_rgb_stream.py unitree@192.168.123.174:~/
ssh unitree@192.168.123.174 "python3 ~/realsense_rgb_stream.py --client-ip 192.168.123.222"

# 2. 데스크탑: 검출기 (5600을 읽음)
scripts/start_object_verifier.sh

# 3. 데스크탑: 운영자용 화면 (5601을 읽음)
scripts/start_object_view.sh
```

그다음 찾고 싶은 것을 요청합니다. 하나만 줘도 되고, 쉼표로 여러 개를 줘도
됩니다.

```
ros2 topic pub -1 /g1_perception/verify_object_request std_msgs/msg/String \
  "{data: 'person, chair, laptop'}"
ros2 topic echo /g1_perception/verify_object_found     # Bool, 프레임 단위
ros2 topic echo /g1_perception/verify_object_result    # Detection2DArray
```

요청이 오기 전까지는 아무것도 검출하지 않습니다 -- 쿼리가 없으면 검출기는
아무도 요구하지 않은 클래스에 CPU를 쓰는 대신 가만히 있습니다.

코드만 봐서는 잘 안 보이는 설계 포인트들:

- **UDP 포트를 하나가 아니라 두 개 씁니다.** 스트리머가 *같은 인코딩 결과*를
  5600과 5601로 tee 하는 이유는, 두 로컬 프로세스가 하나의 유니캐스트 UDP
  포트를 함께 읽을 수 없기 때문입니다 -- 커널이 각 데이터그램을 소켓 하나에만
  건네줍니다. 검출기와 뷰어를 같은 포트에 두었더니, 검출기는 멀쩡히 도는데
  뷰어만 "waiting for video"에 멈춰 있었습니다.
- **뷰어는 YOLO를 돌리지 않습니다.** `/g1_perception/verify_object_result`를
  구독할 뿐입니다. 즉 화면에 보이는 것이 곧 검출기가 판단한 결과 그 자체
  입니다 -- 뷰어에서 추론을 한 번 더 돌리면 두 결과가 어긋날 수 있고, 그러면
  디버깅이 무의미해집니다.
- **영상은 1080p지만 추론은 아닙니다.** 운영자에게는 넓고 잘 보이는 화면이
  필요하지만, CPU에서 YOLO-World를 1080p로 돌리면 한 프레임 간격 안에 절대
  못 끝냅니다. `object_verifier.py`는 추론용으로 긴 변 기준
  `INFER_LONG_SIDE` 640으로 축소한 뒤 박스 좌표를 원본 해상도로 되돌리고,
  스트림의 15 fps가 아니라 `FPS` 4로 돕니다 -- 스트림 속도로 프레임을 당기면
  일감만 쌓여서 오히려 검출기가 굶습니다.
- **검출기는 한쪽 장치에 고정합니다** (`device` 파라미터, 기본 `cpu`).
  `set_classes()`가 실행하는 CLIP 텍스트 인코더를 ultralytics가 CPU에
  남겨두기 때문에, 검출기가 GPU에 있으면 클래스 변경 직후 첫 `predict()`가
  "Expected all tensors to be on the same device"로 죽습니다. 그래서 노드는
  `set_classes()` 때마다 `.to(device)`로 다시 고정합니다. GPU를 쓰고 싶으면
  `-p device:=cuda:0`.

## 안전

**반드시 감시자를 둔 상태에서만 운용하세요** -- 다만 그 이유가 더 이상
"아무것도 장애물을 못 피한다"는 아닙니다. 2026-08-10부로, 예전에 꺼놨던 세
가지 안전장치가 모두 다시 켜졌습니다. 그것들을 끄게 만들었던 근본 원인
(로봇 자기 다리가 `/scan`에 잡히는 문제, 아래 교훈 참고)을 고쳤기
때문입니다.

지금 실제로 로봇을 지키고 있는 것들:

1. **글로벌 코스트맵 `obstacle_layer`** -- `plugins: [static_layer,
   obstacle_layer, inflation_layer]`. 플래너가 정적 SLAM 맵뿐 아니라 실시간
   장애물도 피해서 경로를 냅니다.
2. **로컬 코스트맵 `obstacle_layer`** -- 그대로 유지, `plugins:
   [obstacle_layer, inflation_layer]`.
3. **컨트롤러 충돌 검사** -- `use_collision_detection: true`,
   `max_allowed_time_to_collision_up_to_carrot: 1.2`. 1.2초 이내에 충돌하게
   될 명령은 컨트롤러가 거부합니다.
4. **양쪽 코스트맵의 인플레이션** -- `inflation_radius: 0.30`,
   `cost_scaling_factor: 2.5`. 로봇 내접반경(약 0.27 m) 바로 위 값이라,
   플래너가 로봇이 못 들어가는 틈으로 경로를 내지 않습니다. Nav2가 0.30은
   외접반경 0.4528 m보다 작다고 경고하는데, 이는 충돌 검사가 더 느린
   전체 풋프린트 방식으로 수행된다는 뜻일 뿐이고 이 속도대에서는 문제
   없습니다.
5. **2단계 정지** (위 데모 절 참고). GUI에서도, 셸에서도 가능합니다.
6. **폭주 거리 제한** -- `SETVELOCITY_DURATION` 1.0초와 데스크탑 송신기의
   0.3초 stale 제로화 덕분에, Nav2가 죽거나 브릿지가 죽으면 로봇은 계속
   걷는 게 아니라 멈춥니다.

그럼에도 아직 없는 것들, 그래서 감시자가 여전히 원칙인 이유:

- **spin/backup 복구가 없습니다.** `behavior_plugins: [wait]`이고, 커스텀 BT
  `config/navigate_to_pose_no_spin.xml`에서 Spin·BackUp 액션을 제거했습니다.
  실기 휴머노이드에서 예고 없는 제자리 회전이나 후진은 "로봇이 제멋대로
  움직인다"로 읽히고, BackUp의 0.025 m/s 명령은 최소 보행속도보다 한참
  아래라 어차피 아무 일도 안 일어났습니다. 복구는 양쪽 코스트맵 클리어와
  3초 대기로 한정됩니다. 진짜로 막히면 로봇은 꿈틀대는 대신
  `BLOCKED_UNREACHABLE`을 보고합니다.
- **장애물 회피를 스트레스 테스트하지 않았습니다.** 오늘 다시 켜고 목표
  주행이 완료되는 것까지는 확인했지만, 사람이 일부러 경로에 끼어드는
  상황을 시험해보지는 않았습니다.
- **의자 좌석 높이보다 낮은 장애물과, 골반에서 `range_min` 0.55 m 이내의
  물체는 구조적으로 `/scan`에 안 보입니다.**
- **무인 주행을 해본 적이 없습니다.** `bridge/desktop/estop.sh`를 즉시 누를
  수 있는 사람을 항상 옆에 두세요.

비상정지는 **양쪽 모두 래치(latch)** 됩니다. 데스크탑 송신기는 20 Hz 매 틱마다
속도 0과 함께 `{"estop": true}`를 반복해서 보냅니다 -- UDP 데이터그램 한 개는
유실될 수 있고, 패킷 하나가 도착하는 데 의존하는 비상정지는 비상정지가 아니기
때문입니다. Jetson 브릿지는 이를 받으면 `SetVelocity(0,0,0)` +
`SetFsmId(1)`(Damp)을 호출한 뒤 모든 모션을 거부합니다 -- 이후에는 일부러
로봇을 건드리지 않는데, 작업자가 리모컨으로 다시 세우는 중일 수 있어서 서로
싸우지 않게 하기 위함입니다. **비상정지 해제 = 브릿지 재시작**
(`scripts/start_jetson.sh`, `scripts/start_desktop_nav.sh` 재실행).

단순히 "이건 내가 원한 동작이 아닌데" 수준의 상황이라면 E-STOP 대신
`stop.sh` / **Stop here**를 쓰세요 -- 로봇이 선 채로 남아 바로 다시 쓸 수
있고, 괜히 댐프시켰다가 복구하는 데 몇 분이 날아갑니다.

## 실전에서 얻은 교훈 (2026-08-07, 2026-08-10)

실기체로 직접 붙어가며 얻은, 문서 어디에도 안 나오는 값진 디버깅
결과들입니다. 대부분 다음에 또 같은 함정에 빠지지 않기 위한 기록이니 코드를
건드리기 전에 꼭 읽어보세요.

- **`unitree_sdk2py`의 `LocoClient` 편의 메서드(`Damp()`, `StandUp()`,
  `Squat2StandUp()`, `Move()` 등)는 RPC 반환 코드를 전부 조용히
  버립니다.** `SetFsmId()`/`SetVelocity()`를 직접 호출해서 코드를
  확인하지 않으면 실패(`LEASE_DENIED` 포함)가 눈에 안 보입니다. 그리고
  **`code=0`은 "로봇이 실행했다"가 아니라 "패킷이 받아들여졌다"** 일 뿐입니다
  -- 실제로 움직였는지는 눈이나 `/odom`으로만 확인할 수 있습니다.
- **FSM ID 체계가 파이썬 래퍼와 실제 펌웨어에서 서로 다릅니다.**
  래퍼의 `Start()`/`Squat2StandUp()`은 이 로봇에 존재하지 않는 ID
  (200/706)를 사용합니다 (`SetFsmId`가 `code=0`을 반환하지만 실제로는
  아무 일도 안 일어남). 이 G1(3자유도 허리)에서 실제로 동작하는 ID는
  `1`=Damp, `4`=StandUp, `801`=Running Mode (`501`은 3자유도 허리
  로봇용 Regular Mode, `500`은 1자유도 허리 로봇용이고 잘 떨리는 걸로
  알려져 있음). 출처: `unitree_sdk2/include/.../g1_loco_client.hpp`
  (C++ SDK — 파이썬 래퍼보다 더 신뢰할 수 있는 소스) +
  roboticsknowledgebase.com/wiki/common-platforms/unitree-g1/.
  참고로 이 자동전환 시도의 흔적은 `bridge/jetson/nav2_loco_bridge.py`의
  `enter_balancing()`에 그대로 남아있습니다 (현재는 미사용 -- 실제
  실행에는 `udp_to_loco.py`를 씁니다).
- **SDK만으로 Running Mode(801)로 전환하는 게 이 로봇에서는 안착하지
  않습니다** -- ID도 맞고 응답도 `code=0`인데 `GetFsmId()`를 찍어보면
  계속 4에 머물러 있음을 확인했습니다. **반면 물리 리모컨의 R2+A는
  안정적으로 동작합니다.** 근본 원인은 아직 완전히 못 찾았음
  (확인한 것: 리스(lease) 모드, 앱으로 확인한 `ai_sport` 서비스 상태 --
  둘 다 정상; 지면 접촉 -- 로봇이 체중을 완전히 싣고 서 있었음).
  **현재 우회책: 물리 리모컨으로 먼저 로봇을 Running Mode까지 세운 뒤,
  `udp_to_loco.py`(FSM 명령은 전혀 안 보내고 `SetVelocity`만 보냄)가
  이어받는다.**
- **리모컨 간섭 가설은 반증됐습니다(DISPROVED).** 2026-08-10에
  `bridge/jetson/remote_interference_test.py`로 검증했습니다. 예전에는
  "로봇이 명령을 무시한다"의 유력 용의자였는데, SDK로 확실히 움직였던
  순간이 전부 리모컨이 꺼져 있을 때였다는 정황 때문이었습니다. 통제된
  A/B 테스트 -- 동일한 전진 시행과 제자리 회전 시행을, 리모컨을 켜고 스틱
  중립으로 1회, 완전히 끄고 1회 -- 결과 **양쪽 조건에서 동작이 동일**했습니다.
  또한 리모컨을 꺼도 로봇이 Running Mode에서 빠지지 않습니다. 따라서:
  리모컨은 최초 기립과 R2+A(FSM 801) 진입에는 여전히 필요하고, 그 이후에는
  켜두든 꺼두든 편한 대로 하면 됩니다. 예전의 "오락가락"의 진짜 원인은
  보행 데드존과 버전 교차 DDS 링크였고, 둘 다 이미 고쳐졌습니다.
- **보행 데드존은 처음 측정한 것보다 높습니다: ~0.15가 아니라 ~0.20 m/s.**
  2026-08-10에 로봇을 바닥에 세워 놓고 각 명령을 3~5초씩 유지하며 실측:
  **0.18 m/s는 전혀 안 움직였고, 0.20 / 0.24 / 0.28은 모두 걸었으며,
  0.24는 명령한 5초를 끝까지 유지**했습니다(중간에 멈추지 않음). 08-07의
  ~0.15 추정치는 로봇이 갠트리에 일부 매달려 있던 세션에서 나온 값이고,
  그 때문에 문턱값이 낮게 보였던 것입니다. 이에 맞춰 스택의 모든 하한값을
  올렸습니다: 브릿지의 `MIN_LIN`은 **0.22**(0.20 + 여유), RPP의
  `min_approach_linear_velocity`와 `regulated_linear_scaling_min_speed`는
  둘 다 **0.22**, MPPI의 `VelocityDeadbandCritic`은 `[0.22, 0.0, 0.0]`.
  **브릿지 로그에서 0과 0.22 사이의 명령 속도를 봤다면 그게 바로
  원인입니다.**
- **회전 권한은 하드웨어 하한선입니다: `MIN_ANG` 0.50 rad/s, 낮추면 회전이
  아예 죽습니다.** 실측: 0.30 rad/s는 3초 명령 중 약 1.2초만 움직였고,
  0.50 rad/s는 약 2초 움직였습니다. 목표 근처에서 더 미세한 헤딩 보정을
  하려고 `MIN_ANG`을 **0.25**로 낮춰봤더니, 로봇이 **제자리 회전에 아예
  반응하지 않게** 됐습니다 -- 브릿지는 `vyaw=-0.25`를 무한정 보내고 있는데
  로봇은 가만히 서 있었습니다. 미세한 최종 헤딩은 yaw *허용오차*에서 얻어야
  하고, 절대로 더 작은 회전 *명령*에서 얻으려 하면 안 됩니다. 같은 이유로
  `nav2_real.yaml`의 `rotate_to_heading_angular_vel: 0.50`도 `MIN_ANG`
  이상을 유지해야 합니다.
- **`SetVelocity(..., duration=...)`는 만료됩니다** -- 명령이 `duration`초
  동안만 유지되고 갱신되지 않으면 끊깁니다. 0.2초 하트비트와, 명령이
  stale해지면 명시적으로 속도를 0으로 만드는 워치독이 둘 다 필요합니다.
  하트비트 없이 duration만 짧으면 "로봇이 걷다가 갑자기 랜덤하게 멈춘다"처럼
  보입니다.
- **플래너는 SmacPlanner2D가 아니라 NavFn입니다.** Smac2D는 인플레이션된
  셀을 통과 불가로 취급하는데, 인플레이션을 켜면 실내에서 벽이나 책상
  근처는 전부 99~100이 됩니다 -- 그래서 명백히 도달 가능한 목표에도
  "no valid path found"를 반환했습니다. 한 번의 실패 상황에서 실측한 값:
  로봇이 서 있는 셀의 코스트는 0, 목표 셀은 99, 그 사이 직선의 후반부
  전체가 99~100. NavFn은 인플레이션을 벽이 아니라 "가능하면 피할 코스트
  기울기"로 다루는데, 이게 우리가 원하는 동작입니다 -- 여유 공간을
  선호하되, 좁은 곳이라도 아예 안 움직이는 대신 지나가기. 로그 증거도
  명확합니다: `logs/`의 SmacPlanner2D 실행 4건에는 "no valid path" 줄이
  179개 있고, NavFn 실행 6건에는 0개입니다.
- **NavFn도 실패할 수는 있습니다. 다만 구조적으로 실패하지는 않습니다.**
  `logs/nav_190601.log`에서 1.2 m 거리 목표에 대해
  `GridBased plugin failed to plan from (0.12, 1.93) to (-1.11, 2.10):
  "Failed to create plan with tolerance of: 0.500000"`가 나왔습니다.
  목표 셀 자체가 치명(lethal)이거나 플래너의 0.5 m 허용범위를 넘게
  인플레이션되어 있으면 어떤 플래너도 구해주지 못합니다 -- 목표를
  옮기세요.
- **골 체커는 `SimpleGoalChecker`(현재 xy 0.10, yaw 0.175)이며,
  `StoppedGoalChecker`가 아닙니다.** StoppedGoalChecker는 측정 속도가
  `trans_stopped_velocity` 미만일 것까지 요구하는데, 이 로봇은 0과
  최소 보행속도(~0.20 m/s) 사이에 도달 가능한 속도가 없습니다 -- 스택의
  모든 하한이 0.22라, 움직이는 동안 보고되는 속도는 항상 ~0.22이고,
  속도 게이트가 영원히 만족되지 않아 로봇이 목표 주위를 계속 맴돌게 됩니다.
  `xy` 허용오차 0.06 m도 시도해봤지만 물리적으로 불가능합니다. 이 허용오차는
  오늘 하루에만 여러 번 바뀌었으니(0.25 → 0.10) 이 문장의 이력이 아니라
  설정 파일을 읽으세요.
- **실제 MID360 마운트는 roll=pi(뒤집힌 상태)** 입니다 -- URDF에서
  단순 유도한 static transform과 다릅니다. 이걸 반영 안 하면
  FAST-LIO의 heading이 로봇의 실제 heading과 어긋나서, self-localization
  자체는 잘 되는데도 Nav2가 로봇을 일관되게 *엉뚱한 방향*으로 걷게
  만듭니다(프레임이 뒤집혀 있을 뿐 자기위치추정 자체는 정상).
  `mapping_real.launch.py`의 `lidar_static_tf` 현재 값:
  `x -0.00368, y 0.00003, z 0.46018, roll 3.14159265, pitch 0.04014257,
  yaw 0.0`, `base_link -> livox_frame`. 같은 내용이
  `navigation_frozen.launch.py`에도 복사되어 있으니 두 파일을 함께 고쳐야
  합니다.
- **로봇 자기 다리 오탐지는 해결됐고, 해결책은 높이 컷이 아니라 거리
  컷입니다.** 예전 `pointcloud_to_laserscan` 밴드는
  `min_height: 0.35 .. max_height: 0.50`이었습니다 -- 라이다 높이 근처의
  얇은 한 겹으로, 흔들리는 다리를 `/scan`에서 빼려고 고른 값이었습니다.
  다리는 빠졌지만, 그 대가로 **책상을 비롯한 낮은 가구가 코스트맵에서
  완전히 안 보이게** 됐고, 심지어 문제도 다 해결하지 못했습니다 -- 라이브
  `/scan`이 여전히 로봇이 서 있는 셀 자체를 점유로 마킹해서 플래너가 방금
  클리어했는데도 "Start occupied"로 계획을 거부했으니까요.
  프레임 기준은 `base_link` = 골반이고 바닥에서 **약 0.75 m** 위에
  있으므로, base_link의 z 좌표로 보면: 바닥 ≈ -0.75, 의자 좌석 ≈ -0.30,
  책상 상판 ≈ -0.05, 골반 0.00, 라이다 자체 +0.46입니다.
  `mapping_real.launch.py`의 밴드는 이제 **`min_height: -0.35`,
  `max_height: 0.50`** -- 좌석 높이부터 라이다 위쪽까지, 그러면서도 바닥면이
  장애물로 마킹되지 않도록 바닥보다는 위 -- 이고, 다리는 **거리로**
  제외합니다: **`range_min: 0.55`**, 로봇 최대 단면(약 0.45 m) 바깥이면서
  유효 감지 거리 안쪽인 값입니다. 변경 후 실측 결과: **빔의 약 90%가 유효,
  가장 가까운 리턴이 약 0.84 m**(즉 로봇 자신에게서 오는 리턴 없음).
  이 덕분에 글로벌 `obstacle_layer`와 컨트롤러 충돌 검사를 다시 켤 수
  있었습니다. `navigation_frozen.launch.py`는 2026-08-11까지 예전의 좁은
  밴드를 갖고 있었고, 지금은 같은 값을 씁니다.
- **Jetson의 하드웨어 H.264 인코더는 `appsrc`로 먹이면 아무것도 안
  내보냅니다.** 이것 하나에 세션의 대부분을 썼고, 증상은 "스트리머는 돌고
  프레임을 밀어넣는다고 로그도 찍히는데 데스크탑에 패킷이 안 온다"였습니다.
  파이프라인은 에러를 전혀 내지 않습니다. 소거법으로 범인을 찾았습니다:
  `videotestsrc + nvv4l2h264enc`는 정상 송출, `appsrc + x264enc`도 정상
  송출, `appsrc + nvv4l2h264enc`만 조용히 아무것도 안 보냄. 그래서
  `realsense_rgb_stream.py`는 **소프트웨어 인코더를 기본값으로** 씁니다
  (`x264enc tune=zerolatency speed-preset=ultrafast`). 이 해상도에서는
  비용이 충분히 쌉니다. 나중에 JetPack 업데이트로 고쳐졌는지 확인하려면
  `--hardware-encoder`를 주면 됩니다.
- **두 프로세스가 하나의 유니캐스트 UDP 포트를 나눠 읽을 수 없습니다.**
  모든 리스너가 `SO_REUSEPORT`를 설정하지 않는 한 커널은 각 데이터그램을
  정확히 한 소켓에만 전달하는데, GStreamer의 `udpsrc`는 이걸 설정하지
  않습니다. 검출기와 뷰어를 둘 다 5600에 두었더니 검출기는 잘 도는데 뷰어만
  "waiting for video"에 앉아 있었습니다. 스트리머에서 tee 하는 것으로
  해결했습니다 -- 인코딩 한 번, `udpsink` 두 개, 포트 5600과 5601.
- **프로세스 중복이 조용히 망칩니다.** 기동 스크립트가 매번 정리하지만,
  뭔가 이상하면 직접 확인하세요(`pgrep -af rviz2`, `pgrep -af udp_to_loco`).
- **TF 외삽(extrapolation) 오류는 목표를 그냥 실패시킵니다.** 오늘 한 번
  발생했습니다(`logs/nav_185905.log`): FAST-LIO가 `No point, skip this
  scan!`을 찍고, `odom -> map` 변환이 약 2.6초 밀리자 RPP가 `Unable to
  transform robot pose into global plan's frame`으로 중단했습니다. BT에는
  이에 대한 복구가 없어서 목표가 그대로 실패합니다. 목표를 다시 보내니
  정상 동작했습니다.
- `spark_fast_lio`(`src/spark-fast-lio`, 업스트림은 MIT-SPARK)의
  Livox 코드 경로는 한 번도 컴파일된 적이 없었던 상태라 버그가 여러 개
  있었습니다(CMake의 패키지명 오류, ROS1 헤더 경로, 함수명/타입 불일치
  등) -- 여기서 수정했고, 업스트림에 PR로 올릴 가치가 있습니다.

## 기능 구현 현황

- [x] SLAM + 로컬라이제이션 (FAST-LIO + slam_toolbox; frozen map
      로컬라이제이션 모드도 추가했으나 실기 미검증)
- [x] Nav2 웨이포인트 내비게이션 -- 2026-08-07에 첫 실기체 end-to-end
      성공, 2026-08-10에 NavFn + 장애물 회피 재활성화 상태로 재검증.
      `logs/`의 NavFn 실행 6건에서 **목표 16건이 나갔고 13건이 "Goal succeeded"**
를 기록했습니다. 나머지 3건은 하나하나 짚을 가치가 있는데, **어느 것도 로봇이
걸어가다 도착에 실패한 경우가 아니기 때문**입니다. 하나는 종료 중 SIGKILL
(`exit code -9`, 목표가 살아있는 상태에서 플래너·컨트롤러가 죽음), 하나는 TF
외삽 정지(FAST-LIO가 `No point, skip this scan!`을 찍고 `odom -> map`이 밀림),
하나는 플래너가 경로 계산 자체를 거부한 목표(`GridBased plugin failed to plan
... to (-1.11, 2.10)` — 목표 셀이 계획 불가)입니다. **로봇이 실제로 출발한
목표는 13건 중 13건 도착했습니다.**

여기서 "81%"를 인용하지 마세요. 그 숫자는 프로세스 강제종료와 잘못 찍은 목표를
보행 실패로 센 값입니다. 정직한 요약은, 좌표를 보내는 지점간 주행은 시도한
모든 경우에 성공했다는 것입니다 — 표본은 작고, 라이브 SLAM 기준입니다. **반복 목표에 대한 안정성은 아직 검증
      중**입니다.
- [x] `NAVIGATING`/`REACHED`/`BLOCKED_UNREACHABLE` 피드백
      (`src/g1_isaac_nav/g1_isaac_nav/nav_feedback_server.py`, Nav2의
      `navigate_to_pose` 액션을 감싸서 `/g1_nav/goal`
      →`/g1_nav/status`로 단순화). 여기에 방 이름 목표
      (`room_goal_server.py`, `/g1_nav/goto_room`)와 Room Manager GUI를
      같은 인터페이스 위에 추가함 -- 단 `rooms.yaml`은 맵 저장 전까지
      자리표시자 좌표 상태.
- [x] 장애물 회피 재활성화 (글로벌·로컬 `obstacle_layer`, 컨트롤러 충돌
      검사, 양쪽 코스트맵 인플레이션). 자기 감지 문제를 고친 뒤 복구했으며,
      움직이는 사람을 상대로 한 스트레스 테스트는 아직 안 했습니다.
- [x] **데스크탑으로의 카메라 스트리밍 -- 2026-08-10부로 동작합니다.**
      `bridge/jetson/realsense_rgb_stream.py`: RealSense D435i의 컬러
      영상만 H.264 RTP로 보내는 스트리머(`appsrc -> x264enc ->
      rtph264pay pt=96 -> tee -> udpsink` 5600·5601), 기본 1920x1080 @
      15 fps. 컬러 단독인 이유는 `unitree_g1_vibes`에 있던 기존
      depth+colour 2브랜치 스트리머가 이 로봇에서
      `libv4l2: error getting capabilities` 이후 조용히 멈춰버리기
      때문입니다(프레임도, 패킷도, 에러도 없음). 낮에 막혀 있던 "패킷이 안
      온다" 문제는 네트워크가 아니라 Jetson의 **하드웨어 인코더**가
      원인이었습니다 -- 위 "실전에서 얻은 교훈" 참고.
- [x] 온보드 카메라 물체 검증 -- **2026-08-10에 실기 end-to-end 검증 완료**
      (위 데모 참고). `object_verifier.py`는 YOLO-World 기반 오픈보캐뷸러리
      탐지기로(`CONF_THRESHOLD` 0.25, `FPS` 4, 추론은 긴 변 640으로 축소),
      UDP 5600의 RTP 스트림을 소비하고
      `/g1_perception/verify_object_request`(요청)
      → `/g1_perception/verify_object_result`(`vision_msgs/Detection2DArray`),
      `/g1_perception/verify_object_found`(`std_msgs/Bool`) 인터페이스를
      제공합니다. 쉼표로 구분해 여러 클래스를 한 번에 요청할 수 있고,
      결과 렌더링은 `bridge/desktop/object_view.py`가 담당합니다.
      `person`·`chair`·`laptop`을 각각 단독으로, 그리고
      `person, chair, laptop`을 한 번의 추론으로 동시에 검출하는 것을
      확인했으며, `bottle`·`monitor`는 올바르게 미검출로 보고했습니다.
      **정확도는 아직 정량화하지 않았습니다** -- 데모 절의 주의사항 참고.
      또한 검출 결과는 2D 이미지 좌표뿐이고 이를 맵으로 투영하는 코드가
      없으므로, "그 의자가 `map` 기준 어디에 있는가"는 아직 답할 수
      없습니다.
- [ ] SDK만으로 기립·Running Mode 진입 -- 현재는 물리 리모컨을 1단계로
      거쳐야 함 (위 "실전에서 얻은 교훈" 참고)

---
*(English version: [README.md](README.md))*
