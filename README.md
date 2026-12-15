# Duckiebot · Isaac Sim 물류 프로젝트

Isaac Sim에서 Duckiebot이 카메라로 라인을 따라가 정지선에 도킹하면 SO-101이 경로점으로 큐브를 적재함에 싣는 통합 물류 미션과, 실물 SO-101 ACT 모방학습을 담은 5조 기말 프로젝트 저장소다.

시연 영상(1분): 영상 파일 `5조_시연영상_1분.mp4`로 별도 제출

Duckiebot이 전방 카메라로 검은 라인을 따라가고 빨간 정지선에서 정지한다. `dribble` 모드에서는 범퍼와 가이드로 빨간 박스를 밀고 간다. `dock` 모드에서는 빈 적재함으로 도킹한다. `load` 모드는 프로젝트 안내 1.4절의 통합 미션이다: 적재 구역 작업대의 정해진 위치에 빨간 큐브와 SO-101이 있고, Duckiebot이 빈 적재함으로 도킹하면 SO-101이 경로점으로 큐브를 집어 적재함에 싣는다.

## 시스템 구성

| 구분 | 내용 |
|---|---|
| 시뮬레이터 | Isaac Sim 6.2.0 (Windows standalone), PhysX, 물리·렌더 60 Hz |
| ROS 2 | Isaac Sim 내장 ROS 2 Jazzy, Fast DDS (`RMW_IMPLEMENTATION=rmw_fastrtps_cpp`) |
| 실행 PC | 개발: RTX 4060 Ti 8 GB / 시험·시연: Windows 11 노트북, RTX 3060 Laptop 6 GB (headless·GUI 모두 동작 확인) |
| 실물 장비 | SO-101 leader(`leader_g5`) / follower(`follower_g5`), Jetson(container `lerobot`), 손목 카메라 1대 640×480 25 fps (추가 카메라 없음) |
| 원격조작(R4) | leader arm을 Isaac Sim 노트북에 USB로 연결(COM4), `.venv-lerobot`(Python 3.12, lerobot 0.7.1) |

## 디렉터리 구조

```
robotics-26-2/
├── README.md
├── run.ps1, start-gui.ps1, start-gui.bat, isaac-install.ps1   # 실행·설치 스크립트
├── duckiebot/          # Isaac Sim 시뮬레이션 (run.py, scene.py, follower.py, arm_control.py,
│                       #   make_waypoints.py, so101_ros.py, ros_io.py, panel.py, route.py, station_geometry.py)
├── scenes/             # duckiebot_dribble.usda, duckiebot_slalom.usda, duckiebot_slalom_load.usda(통합 미션)
├── assets/so101/       # SO-101 USD·URDF
├── so101_r4_teleop/    # Part B-1 R4 원격조작 (run_teleop.ps1, so101_teleop_node.py, calib.yaml 등)
└── lerobot_so101/      # Part B-2 실물 ACT (ACT_명령.md, Colab 학습 노트북)
```

## 실행

GUI에서 실행하려면 `start-gui.bat`를 더블클릭하거나 PowerShell에서 `./start-gui.ps1`을 실행한다. 사용할 경로가 없으면 설치 폴더를 고르는 창이 열리고, 선택한 경로는 Git에서 제외되는 저장소 루트의 `.isaac-sim-dir`에 저장된다. 다음 실행은 저장된 경로를 사용한다. 설치 경로를 바꾸려면 터미널에서 `./start-gui.bat -ChoosePath`를 실행한다. Isaac Sim의 **Duckiebot control** 패널에서 다음 기능을 사용할 수 있다.

| 버튼 | 동작 |
|---|---|
| Basic / Slalom / Load USD | 기본·슬라럼 코스 선택 또는 경로 입력란에 지정한 USD 열기. 열린 씬은 일시정지 상태로 시작한다. |
| Reset | 현재 씬의 로봇·박스·제어 상태를 초기화한다. |
| Play / Pause / Step | 재생·일시정지·한 물리 스텝 진행. |
| 1× / 2× / 4× | 목표 재생 속도 선택. 물리 시간 간격은 고정하며 실제 배속은 렌더링 성능에 따라 달라진다. |

패널은 Duckiebot 전방과 인계 구역 카메라 영상, 주행 상태, 휠 명령, SO-101 작업 상태를 갱신한다. 기존 PowerShell 실행기에서는 `--gui`를 붙여 같은 패널을 열 수 있다.

Isaac Sim 6.2.0 Windows에서 저장소 루트의 PowerShell을 연다. 명령행에서도 `python.bat`가 있는 설치 폴더를 `-IsaacSimDir`로 한 번 지정하면 같은 파일에 저장된다.

```powershell
.\run.ps1 -IsaacSimDir 'D:\NVIDIA\Isaac Sim' --headless --no-ros --verify
```

경로는 `-IsaacSimDir`, 유효한 `$env:ISAAC_SIM_DIR`, 저장된 경로 순으로 확인한다. 경로를 저장한 뒤에는 다음과 같이 실행한다.

```powershell
.\run.ps1                     # 박스 드리블
.\run.ps1 --route slalom      # 세 굽이를 통과하는 박스 드리블
.\run.ps1 --route slalom --gui
.\run.ps1 --route slalom --mode load        # 통합 미션: 도킹 → SO-101 경로점 적재 → LED blue
.\run.ps1 --route slalom --mode load --gui  # 같은 미션을 제어판과 함께
.\run.ps1 --mode dock         # 빈 적재함으로 도킹
.\run.ps1 --mode manual       # ROS 2로 휠·LED 직접 제어
.\run.ps1 --scene .\scenes\duckiebot_dribble.usda
.\run.ps1 --headless --no-ros --verify
```

기본 실행은 Isaac Sim에 내장된 ROS 2 Jazzy 라이브러리와 Fast DDS를 사용한다. ROS CLI를 쓰려면 별도 Jazzy 터미널에서 `RMW_IMPLEMENTATION=rmw_fastrtps_cpp`와 같은 `ROS_DOMAIN_ID`를 사용한다. 팀에서 다른 미들웨어를 쓰면 두 쪽의 환경 변수를 맞춘다. `--no-ros`는 로컬 시뮬레이션과 카메라 주행을 실행한다. 시연을 처음부터 다시 하려면 프로그램을 종료하고 같은 명령으로 실행한다.

## 팀 통합

| 토픽·서비스 | 타입 | 방향과 의미 |
|---|---|---|
| `/duckie/camera/image_raw` | `sensor_msgs/msg/Image` | Duckiebot → 구독자. `rgb8`, 320×240, Sensor Data QoS. |
| `/duckie/cmd_vel` | `geometry_msgs/msg/Twist` | 수동 주행 입력. `linear.x`는 m/s, `angular.z`는 rad/s. |
| `/duckie/wheel_cmd` | `std_msgs/msg/Float64MultiArray` | 수동 주행 입력. `[왼쪽, 오른쪽]` 순서, rad/s. |
| `/duckie_led_control` | `rcl_interfaces/srv/SetParametersAtomically` | 문자열 매개변수 `color` 한 개로 `red`, `green`, `blue` 지정. |
| `/mission/arrived` | `std_msgs/msg/Bool` | Duckiebot → 팀 미션 노드. 정지 후 `true`를 한 번 발행한다. Reliable, Transient Local, depth 1. |
| `/mission/loaded` | `std_msgs/msg/Bool` | SO-101 팔 제어 노드(`so101_sim`) → Duckiebot. 경로점 실행이 끝나면 `true`를 한 번 발행한다. Duckiebot은 도착 이후 처음 받은 `true`에 LED를 파란색으로 변경. Reliable, Volatile. |
| `/so101/joint_states` | `sensor_msgs/msg/JointState` | SO-101 → 구독자. 6관절 현재각, rad, `shoulder_pan … gripper` 순서. |
| `/so101/joint_command` | `sensor_msgs/msg/JointState` | leader arm 원격조작 노드 → SO-101. rad. `teleop` 모드에서만 적용. |
| `/so101/mode` | `std_msgs/msg/String` | `teleop`이면 원격조작, 그 외(`auto` 등)는 경로점 재생. 한 번에 하나만 팔을 명령한다. |

SO-101 팔 제어 노드(`so101_sim`)는 `/mission/arrived`를 Transient Local로 구독하고 `true`를 처음 받으면 경로점 적재를 시작한다. 두 번째 도착 신호와 `false`는 무시하고, `/mission/loaded`는 도착 신호를 받은 뒤 경로점이 끝났을 때 한 번만 발행한다. `--no-ros`에서는 토픽이 없으므로 도착 시점에 직접 시작한다. 늦게 시작하는 구독자는 `TRANSIENT_LOCAL`을 사용하면 같은 실행의 도착 메시지를 받을 수 있다. 미션 노드도 현재 실행에서 신호를 한 번만 처리해야 한다. Duckiebot은 도착 전 또는 완료 후의 `/mission/loaded`를 무시한다. 수동 모드에서는 세 LED 색을 모두 시험할 수 있다.

```text
ros2 topic info /duckie/camera/image_raw --verbose
ros2 topic bw /duckie/camera/image_raw --qos-reliability best_effort
ros2 topic echo /mission/arrived --qos-durability transient_local --once
ros2 topic pub -r 10 /duckie/cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.1}, angular: {z: 0.0}}"
ros2 topic pub -r 10 /duckie/wheel_cmd std_msgs/msg/Float64MultiArray "{data: [0.0, 3.0]}"
ros2 service call /duckie_led_control rcl_interfaces/srv/SetParametersAtomically "{parameters: [{name: color, value: {type: 4, string_value: blue}}]}"
ros2 topic pub --once /mission/loaded std_msgs/msg/Bool "{data: true}"
```

속도 명령 두 종류는 수동 모드에서만 적용하며, 둘 다 수신되면 마지막으로 수신한 명령을 사용한다. 새 명령이 0.6초 동안 없으면 바퀴를 정지시킨다. 회전 시험은 `linear.x=0.0`, `angular.z=0.5`, 정지 시험은 두 값 모두 `0.0`으로 보낸다. 왼쪽 바퀴 시험은 `[3.0, 0.0]`을 보낸다.

## 씬과 주행 방식

- 씬은 m 단위이고 +Z가 위, 출발 방향은 +X다. `scenes/duckiebot_dribble.usda`를 Isaac Sim에서 열어 `/World/Duckiebot`, `/World/DeliveryBox`, `/World/RedStopLine`을 확인할 수 있다. SO-101을 추가한 팀 씬을 `--scene <경로.usd>`로 실행하면 두 로봇이 같은 물리 장면을 쓴다. 카메라와 LED를 비롯한 Duckiebot 하위 프림 경로를 유지한다. 장면을 다시 만들거나 빈 적재함 버전을 내보내려면 `--export <경로.usda>` 또는 `--mode dock --export <경로.usda>`를 실행한다.
- `slalom`은 세 굽이에서 왼쪽·오른쪽·왼쪽으로 진행한 뒤 직선에서 도킹한다. 빨간 정지선은 `x=5.95 m`, 기준 도킹 위치는 `(5.74, 0.00) m`, 박스 인계 기준은 `(5.92, 0.00) m`다. 편집용 씬은 `scenes/duckiebot_slalom.usda`에 있으며 `--scene .\scenes\duckiebot_slalom.usda`로도 실행할 수 있다.
- 바퀴 반경 `r=0.034 m`, 윤거 `L=0.154 m`. 좌우 목표 각속도는 각각 `(v − Lω/2)/r`, `(v + Lω/2)/r`이다. 바퀴에 속도 목표를 주고 PhysX가 차체와 박스를 움직인다. 빨간 박스는 한 변 `0.042 m`, 질량 `0.038 kg`의 자유 강체다. 낮은 범퍼와 가이드는 박스를 밀면서 위쪽 집기 공간을 비워 둔다.
- 영상처리는 화면 높이 34–66%에서 어둡고 채도가 낮은 픽셀을 찾아 라인 중심을 구한다. 화면 중심 기준 정규화 오차 `e`에 `ω = −3.1e`를 적용한다. 빨간 픽셀이 행 너비의 43%를 넘는 행이 3개 이상이면 정지선 후보로 보고 감속한다. 해당 행들의 중앙값이 화면 높이의 65% 이상인 프레임을 3개 연속 확인하면 정지 상태를 유지한다. 진행 기준을 잃으면 속도를 0으로 내리고 영상에서 라인이나 정지선이 다시 검출될 때까지 기다린다. 시뮬레이터 위치는 `--verify`에서 결과를 측정할 때만 읽는다.
- 기본 코스의 도킹 위치는 `(2.29, 0.00) m`, 박스 인계 기준은 `(2.47, 0.00) m`다. 두 코스의 도킹 허용 오차는 X ±0.08 m, Y ±0.05 m, yaw ±12°다. 박스 인계 허용 오차는 X ±0.10 m, Y ±0.13 m다. 팀 씬의 SO-101 위치와 실제 작업 범위를 기준으로 최종 허용 오차를 조정한다.

## SO-101 경로점 적재 (`--mode load`)

적재 구역(정지선 기준, m): 높이 0.08 m 흰 작업대 `/World/LoadingTable`(x −0.55~−0.10, y 0.14~0.36), 그 위에 SO-101 베이스 `(−0.25, 0.21)`과 빨간 큐브 `/World/Cube`(한 변 0.042 m, 0.038 kg, 중심 `(−0.45, 0.21)`)를 둔다. 값은 `duckiebot/station_geometry.py`에 있다. 작업대는 바닥에 둔 팔로는 적재함 윗면(높이 0.109 m) 위에서 그리퍼를 아래로 향하게 할 수 없어서 넣었다. Duckiebot은 `dock`과 같은 차체(가이드 없음)로 정지선에서 멈추고, 0.3 s 뒤 LED green과 `/mission/arrived`를 낸다. 후진하지 않는다.

SO-101은 **경로점 방식**으로 큐브를 옮긴다(프로젝트 안내 1.3절, R3). 큐브 위치와 적재함 위치(도킹한 차체 x = 정지선 −0.232 m, 적재함 중심은 차체 기준 x −0.022 m)는 고정값으로 보고, 접근·파지·들어올리기·적재함 위 이동·내리기·놓기·빠지기 경로점 10개를 관절 공간 표 `WAYPOINTS`(`arm_control.py`)로 둔다. 표는 `python duckiebot/make_waypoints.py --write`가 URDF 역기구학으로 **한 번** 계산한 값이며, 실행 중에는 카메라·영상처리·역기구학을 쓰지 않는다. 같은 스크립트가 보간 경로의 관절 위치가 Duckiebot·작업대와 겹치지 않는지 대략 확인한다. 그리퍼는 적재함의 열린 앞뒤 방향(x)으로 벌어지게 해서 좌우 턱에 걸리지 않게 했다.

경로점 사이는 양 끝 속도가 0인 3차 다항식 `q(s) = q0 + (q1 − q0)(3s² − 2s³)`으로 보간하고, 구간 시간은 최대 관절 속도가 0.8 rad/s를 넘지 않게 `T = max(0.6, 1.5·max|Δq|/0.8)` s(그리퍼만 움직이면 0.8 s)로 정한다. 관절 엔코더 값은 경로점 도달 확인(관절 오차 0.055 rad, 큐브를 든 구간은 그리퍼 끝 위치 18 mm)과 시간 초과(보간 후 3 s) 판정에만 쓴다. 도달하지 못하면 그 자리에서 멈추고 `/mission/loaded`를 보내지 않는다. 작업대 카메라는 패널 화면 표시용으로만 남겨 둔다. `--arm-log <파일.csv>`를 주면 관절 명령·측정값을 10 Hz로 기록한다.

**도킹 허용 범위(적재 기준)**: 적재함 안쪽은 길이 0.137 m(앞뒤 열림), 좌우 턱 사이 0.098 m이고 큐브는 0.042 m라서, 경로점이 가정한 도킹 위치에서 차체가 X ±0.04 m, Y ±0.025 m 안에 서야 큐브가 적재함 안에 놓인다. yaw는 ±12°에서도 큐브 대각 폭이 턱 사이보다 좁다. `--verify` 출력의 `docked_vs_waypoint_design_m`(가정한 도킹 x와의 차이)가 이 범위를 넘으면 `station_geometry.DOCKED_CHASSIS_X`를 실측값으로 고치고 `make_waypoints.py --write`를 다시 실행한다. 시뮬레이터의 물체 좌표는 `--verify` 결과 측정에만 사용한다.

`scenes/*.usda`는 이전 장면(흰 통)이다. 통합 미션 장면은 `scenes/duckiebot_slalom_load.usda`에 있다(`--export`로 다시 만들 수 있다).

## 시험 명령

```powershell
.\run.ps1 --headless --no-ros --verify
.\run.ps1 --headless --no-ros --verify --start-y 0.015 --start-yaw -3
.\run.ps1 --headless --no-ros --verify --start-y -0.015 --start-yaw 3
.\run.ps1 --headless --no-ros --verify --mode dock
.\run.ps1 --headless --no-ros --verify --gap --max-seconds 5
.\run.ps1 --route slalom --headless --no-ros --verify
.\run.ps1 --route slalom --headless --no-ros --verify --start-y 0.015 --start-yaw -3
.\run.ps1 --route slalom --headless --no-ros --verify --start-y -0.015 --start-yaw 3
.\run.ps1 --scene .\scenes\duckiebot_slalom.usda --headless --verify
.\run.ps1 --route slalom --headless --no-ros --verify --gap --max-seconds 5
.\run.ps1 --route slalom --mode load --headless --no-ros --verify --arm-log B-01_arm_log.csv
.\run.ps1 --route slalom --mode load --headless --verify            # ROS 2 신호 경로 (/mission/arrived → /mission/loaded)
.\run.ps1 --route slalom --mode load --headless --no-ros --verify --start-y 0.015 --start-yaw -3
.\run.ps1 --route slalom --mode load --headless --no-ros --verify --start-y -0.015 --start-yaw 3
```

`--verify`는 카메라 프레임 수, 시뮬레이션 시간, 최종 위치·방향, 박스의 X 방향 이동량, 도착 여부를 JSON 한 줄로 출력한다. 저장소의 코스에서 주행 중 중심선과 Duckiebot의 최대 Y 편차가 0.10 m 이내인지도 확인한다. `--gap`은 검은 선 일부가 끊겼을 때 정지하고 도착 신호를 내지 않는지 확인한다.

### 시험 기록

Isaac Sim 6.2.0, Windows, GeForce RTX 4060 Ti 8GB에서 측정했다. 정지 위치와 박스 좌표의 단위는 m, 방향의 단위는 °다. A 계열은 빨간 박스·SO-101 작업대를 추가하기 전의 주행 시험 기록이다.

| 시험 | 초기 조건 | Duckiebot 정지 위치와 방향 | 박스 이동 | 결과 |
|---|---|---|---|---|
| A-T01 | 드리블, 첫 정지선 임계값 | `(2.3292, 0.0064)`, −2.09° | 2.2888 | 실패. 정지선 확인 조건을 충족하지 않아 도착 신호가 없었다. |
| A-01 | 드리블, `(y, yaw) = (0, 0°)` | `(2.2666, 0.0083)`, −1.65° | 2.2180 | 성공. |
| A-02 | 드리블, `(0.015, −3°)` | `(2.2689, 0.0077)`, −1.61° | 2.2201 | 성공. |
| A-03 | 드리블, `(−0.015, 3°)` | `(2.2676, 0.0083)`, −1.68° | 2.2191 | 성공. |
| A-04 | 빈 적재함 도킹, `(0, 0°)` | `(2.2679, 0.0071)`, −1.47° | — | 성공. |
| A-05 | 드리블, 라인 일부 제거 | `(0.1424, −0.0003)`, 0.04° | 0.1020 | 성공. 라인 유실 후 정지하고 도착 신호를 내지 않았다. |
| A-T02 | 슬라럼, 한 장으로 늘린 바닥 | `(0.0009, 0.0016)`, −0.41° | 0.0000 | 실패. 영상은 라인을 검출했지만 휠이 헛돌았다. |
| A-06 | 슬라럼, `(0, 0°)` | `(5.7149, 0.0030)`, −0.59° | 5.6662 | 성공. 중심선 기준 최대 Y 편차 0.0437 m. |
| A-07 | 슬라럼, `(0.015, −3°)` | `(5.7162, 0.0030)`, −0.59° | 5.6675 | 성공. 중심선 기준 최대 Y 편차 0.0433 m. |
| A-08 | 슬라럼, `(−0.015, 3°)` | `(5.7173, 0.0030)`, −0.60° | 5.6686 | 성공. 중심선 기준 최대 Y 편차 0.0436 m. |
| A-09 | 저장된 슬라럼 USD를 ROS 2와 함께 실행 | `(5.7151, 0.0030)`, −0.58° | 5.6664 | 성공. 씬에서 코스를 읽고 도킹했다. |
| A-10 | 슬라럼, 첫 굽이의 라인 일부 제거 | `(0.1422, −0.0002)`, 0.47° | 0.1019 | 성공. 라인 유실 후 정지하고 도착 신호를 내지 않았다. |
| A-R01 | 코스 추가 후 기본 드리블 재시험 | `(2.2679, 0.0080)`, −1.63° | 2.2193 | 성공. |

ROS 2 시험에서는 별도 구독자가 카메라 영상 211개와 도착 메시지 1개를 받았다. LED 서비스에서 `red` 요청을 처리한 뒤 도착에서 `green`, `/mission/loaded`의 첫 `true`에서 `blue`로 변경됐다. 중복 완료 메시지를 보냈을 때 파란색 전환은 한 번이었다.

저장한 USD를 열어 수동 ROS 2 명령도 시험했다. 좌·우 각속도 실측값은 왼쪽만 명령할 때 `(2.68, 0.26)`, 오른쪽만 명령할 때 `(0.36, 2.74)`, 전진 `(2.29, 2.30)`, 제자리 좌회전 `(−1.18, 0.86)`, 정지 `(−0.003, −0.001)` rad/s였다.

### 빨간 박스 인계 시험 (이전 방식: 카메라 + 흰 통, 참고용)

| 시험 | 초기 조건 | 박스 전방 이동 (m) | 통 안 최종 박스 좌표 (m) | 도착 신호부터 종료까지 Duckiebot 위치 변화 |
|---|---|---|---|---|
| H-01 | 저장된 기본 USD | 2.2006 | `(2.6370, 0.1385, 0.0290)` | 약 0.1mm |
| H-02 | 저장된 슬라럼 USD, ROS 2 활성화 | 5.6516 | `(6.0886, 0.1324, 0.0290)` | 0.1mm 미만 |
| H-03 | 슬라럼 `(y, yaw) = (0.015m, −3°)` | 5.6527 | `(6.0875, 0.1319, 0.0290)` | 0.1mm 미만 |
| H-04 | 슬라럼 `(−0.015m, 3°)` | 5.6500 | `(6.0859, 0.1311, 0.0290)` | 0.1mm 미만 |

네 시험 모두 카메라 판정과 `--verify`의 물리 위치 검사를 통과했다. 초기 시험에서는 그리퍼 하강 중 Duckiebot 간섭이 발생했다. 박스에서 후진해 정차하도록 바꾸고, 운반 말단의 도달 여부를 엔코더에서 계산한 그리퍼 위치·방향으로도 판정해 해결했다.

제어판은 단일 Isaac Sim 프로세스에서 `Basic → Slalom → Reset → Load USD`를 차례로 실행했다. 재생, 일시정지, 한 스텝 진행과 두 카메라 영상 갱신을 확인했다.

## Part B-1 원격조작 (R4)

1. Isaac Sim 창: `.\run.ps1 --route slalom --mode load --gui` 후 패널에서 Play (팔은 `load` 장면에만 있다. `manual`은 팔 없는 장면).
2. 처음 한 번 leader 보정: `lerobot-find-port`로 포트 확인 후 `lerobot-calibrate --teleop.type=so101_leader --teleop.port=COM4 --teleop.id=leader_g5`.
3. 원격조작 창(`so101_r4_teleop` 폴더): `.\run_teleop.ps1 -Source leader -LeaderPort COM4 -Mode teleop` (장비 없이 시험할 때 `-Source fake`).
4. `/so101/mode`가 `teleop`인 동안 경로점 재생은 멈추고 leader 명령만 적용된다. 다른 모드로 돌아오면 현재 자세에서 보간해 이어 간다. Duckiebot이 도착하기 전에 원격조작을 시작한다.

변환식: 팔 `q = deg2rad(SIGN·v + OFFSET)`, 그리퍼 `q = deg2rad(−10 + v/100·110)`. 보정값은 `so101_r4_teleop/calib.yaml` (팔 5관절 SIGN 1, OFFSET 0, 그리퍼 −10~100°). 측정: 약 30 Hz, 지연 약 0.125 s, 6관절 평균 오차 0.59°.

## Part B-2: 실물 SO-101 ACT

명령은 `lerobot_so101/ACT_명령.md`에 있다. 요약:

| 단계 | 장치 | 명령 |
|---|---|---|
| 보정 | Jetson | `lerobot-calibrate` (follower `follower_g5`, leader `leader_g5`) |
| 녹화 | Jetson | `lerobot-record … --dataset.repo_id=local/so101_pick_g5_v2 --dataset.num_episodes=25 --dataset.episode_time_s=20 --dataset.reset_time_s=15 --dataset.fps=25` |
| 학습 | Colab (L4) | `lerobot-train --policy.type=act --batch_size=8 --steps=30000 --save_freq=1000` (노트북 `lerobot_so101/SO101_ACT_Colab_재학습_v2_g5.ipynb`) |
| 평가 | Jetson | `lerobot-rollout --strategy.type=episodic --policy.path=…/checkpoints/last/pretrained_model --dataset.repo_id=local/rollout_act_g5_v2_final --dataset.num_episodes=10 --dataset.episode_time_s=30 --dataset.reset_time_s=20` |

데이터셋 요약: 25 에피소드 녹화, 유효 24 (학습 위치 P1~P5 각 5, P4 1개 무효), 손목 카메라 1대 25 fps.

| 자료 | 링크 |
|---|---|
| 데이터셋 `so101_pick_g5_v2` | https://drive.google.com/file/d/1ysZyiuDYcp3qBxgK946FQMr1WPYMayDL/view?usp=sharing |
| ACT 모델 `act_g5_v2` (010000~025000, 평가에 쓴 last=030000) | https://drive.google.com/file/d/1C571RFz97FiAWfwmPo8JszBEmwQrwZJo/view?usp=sharing |

받은 tar.gz는 Jetson에서 `tar xzf act_g5_v2_model.tar.gz -C ~/so101_lab/outputs/train/act_g5_v2/checkpoints`로 푼다.

## 통합 미션 실행

```powershell
.\run.ps1 --route slalom --mode load --gui
```

한 번 실행하면 사람 개입 없이 라인 추종 → 정지선 도킹 → LED green + `/mission/arrived` → SO-101 경로점 적재 → `/mission/loaded` → LED blue 순서로 진행한다. mission manager 역할은 Duckiebot 노드(도착 판정·LED·`loaded` 수신)와 SO-101 노드(`so101_sim`, 적재 시작·종료)가 나눠 맡는다. 라인을 놓치면 정지 후 영상에서 다시 검출될 때까지 기다리고, 경로점에 보간 후 3 s 안에 도달하지 못하면 팔을 멈추고 `loaded`를 보내지 않는다(LED green 유지).

## 시험 방법

| 시험 ID | 초기 조건 | 명령 | 기대 동작 |
|---|---|---|---|
| A-06~A-08 | 슬라럼 (0, 0°), (0.015 m, −3°), (−0.015 m, 3°) | `.\run.ps1 --route slalom --headless --no-ros --verify [--start-y Y --start-yaw DEG]` | 라인 이탈 0.10 m 이내, 도킹 허용 범위 안 정지 |
| A-10 | 슬라럼, 라인 일부 제거 | `.\run.ps1 --route slalom --headless --no-ros --verify --gap --max-seconds 5` | 라인 유실 시 정지, 도착 신호 없음 |
| B-01~B-03 | 슬라럼 (0, 0°), 같은 조건 3회 | `.\run.ps1 --route slalom --mode load --headless --no-ros --verify --arm-log B-0N_arm_log.csv` | 큐브 적재함 안, 그리퍼 연 뒤 유지, LED blue |
| I-01~I-03 | 슬라럼 (0, 0°), (0.015 m, −3°), (−0.015 m, 3°), ROS 2 켬 | `.\run.ps1 --route slalom --mode load --headless --verify [--start-y Y --start-yaw DEG]` | 1~5단계 자동, LED blue |
| B2-01~B2-10 | 실물, P1·N1·P2·N2·…·P5·N5 순서 | 위 평가 명령 | 30 s 안에 큐브가 상자 안, 그리퍼가 떨어짐. 실행 중 개입은 실패 |

결과: A 슬라럼 4/4, B-1 3/3, 통합 3/3, ACT 3/10 (학습 위치 2/5, 새 위치 1/5). 자세한 기록은 최종 보고서에 있다.

## 팀원 및 역할

| 팀원 | 담당 | 기여도 |
|---|---|---|
| 김규산 | Duckiebot 모델링·물리 설정(`duckiebot/scene.py`), 영상처리 주행(`duckiebot/follower.py`), 코스·정지선(`duckiebot/route.py`), ROS 2 제어(`duckiebot/ros_io.py`), 주행 시험 | 25% |
| 남궁연 | SO-101 시뮬레이션 관절 제어·경로점(`duckiebot/arm_control.py`, `duckiebot/so101_ros.py`)·원격조작(`so101_r4_teleop/`), 실물 ACT v2 데이터셋 25 에피소드 녹화(`local/so101_pick_g5_v2`, Jetson `lerobot-record`), mission manager(`duckiebot/run.py`) | 25% |
| 유진호 | SO-101 시뮬레이션 관절 제어·경로점 적재(`load` 모드, `duckiebot/arm_control.py`, `duckiebot/make_waypoints.py`, `duckiebot/so101_ros.py`), R4 원격조작 노드(`so101_r4_teleop/so101_teleop_node.py`), 실물 ACT v2 녹화 계획(P1~P5, N1~N5)·에피소드 유효성 확인·Colab 학습·평가 10회(`lerobot_so101/`), mission manager 신호 연결(`duckiebot/run.py`), B-1·통합 시험(B-01~03, I-01~03) | 25% |
| 장현서 | Duckiebot 모델링·물리 설정(`duckiebot/scene.py`), 영상처리 주행(`duckiebot/follower.py`), 코스·정지선(`duckiebot/route.py`), ROS 2 제어(`duckiebot/ros_io.py`), 주행 시험 | 25% |

참고 자료 · [프로젝트 안내](https://docs.google.com/document/d/1ka3kJ_Wc-FjlJure29fODwTKzS08tliZ1VsvKSwN7jQ/edit) · [Isaac Sim ROS 2 Python 실행 가이드](https://docs.isaacsim.omniverse.nvidia.com/latest/ros2_tutorials/bridge_configuration/tutorial_ros2_python.html)
