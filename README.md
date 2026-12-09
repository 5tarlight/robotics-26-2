# Duckiebot · Isaac Sim 물류 프로젝트

Duckiebot이 전방 카메라로 검은 라인을 따라가고 빨간 정지선에서 정지한다. 기본 `dribble` 모드에서는 차체 앞 범퍼와 가이드가 박스를 물리 접촉으로 밀고 간다. `dock` 모드에서는 과제 문서의 적재 시나리오에 맞춰 빈 적재함을 가지고 도킹한다.

## 실행

Isaac Sim 6.2.0 Windows에서 저장소 루트의 PowerShell을 연다. `python.bat`가 있는 설치 폴더를 `-IsaacSimDir`로 지정한다.

```powershell
.\run.ps1 -IsaacSimDir 'D:\NVIDIA\Isaac Sim' --headless --no-ros --verify
```

같은 PowerShell 창에서 여러 번 실행하려면 `$env:ISAAC_SIM_DIR`을 한 번 설정한다. `-IsaacSimDir`을 함께 주면 해당 실행에서 인수로 지정한 경로가 우선한다.

```powershell
$env:ISAAC_SIM_DIR = 'D:\NVIDIA\Isaac Sim'
.\run.ps1                     # 박스 드리블
.\run.ps1 --route slalom      # 세 굽이를 통과하는 박스 드리블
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
| `/mission/arrived` | `std_msgs/msg/Bool` | Duckiebot → 팀 미션 노드. 정지 명령 후 0.3초에 `true`를 한 번 발행. Reliable, Transient Local, depth 1. |
| `/mission/loaded` | `std_msgs/msg/Bool` | 팀 미션 노드 → Duckiebot. 도착 이후 처음 받은 `true`에 LED를 파란색으로 변경. Reliable, Volatile. |

팀 미션 노드는 시작할 때 `/mission/arrived`를 구독하고 `true`를 처음 받으면 박스를 인계받거나 SO-101 적재를 시작한다. 늦게 시작하는 구독자는 `TRANSIENT_LOCAL`을 사용하면 같은 실행의 도착 메시지를 받을 수 있다. 미션 노드도 현재 실행에서 신호를 한 번만 처리해야 한다. Duckiebot은 도착 전 또는 완료 후의 `/mission/loaded`를 무시한다. 수동 모드에서는 세 LED 색을 모두 시험할 수 있다.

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
- 바퀴 반경 `r=0.034 m`, 윤거 `L=0.154 m`. 좌우 목표 각속도는 각각 `(v − Lω/2)/r`, `(v + Lω/2)/r`이다. 바퀴에 속도 목표를 주고 PhysX가 차체와 박스를 움직인다. 박스는 한 변 `0.072 m`, 질량 `0.14 kg`의 자유 강체다. 전방 가이드는 곡선에서 박스가 옆으로 빠지는 것을 줄이고 위쪽을 비워 둔다.
- 영상처리는 화면 높이 34–66%에서 어둡고 채도가 낮은 픽셀을 찾아 라인 중심을 구한다. 화면 중심 기준 정규화 오차 `e`에 `ω = −3.1e`를 적용한다. 빨간 픽셀이 행 너비의 43%를 넘는 행이 3개 이상이면 정지선 후보로 보고 감속한다. 해당 행들의 중앙값이 화면 높이의 65% 이상인 프레임을 3개 연속 확인하면 정지 상태를 유지한다. 진행 기준을 잃으면 속도를 0으로 내리고 영상에서 라인이나 정지선이 다시 검출될 때까지 기다린다. 시뮬레이터 위치는 `--verify`에서 결과를 측정할 때만 읽는다.
- 기본 코스의 도킹 위치는 `(2.29, 0.00) m`, 박스 인계 기준은 `(2.47, 0.00) m`다. 두 코스의 도킹 허용 오차는 X ±0.08 m, Y ±0.05 m, yaw ±12°다. 박스 인계 허용 오차는 X ±0.10 m, Y ±0.13 m다. 팀 씬의 SO-101 위치와 실제 작업 범위를 기준으로 최종 허용 오차를 조정한다.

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
```

`--verify`는 카메라 프레임 수, 시뮬레이션 시간, 최종 위치·방향, 박스의 X 방향 이동량, 도착 여부를 JSON 한 줄로 출력한다. 저장소의 코스에서 주행 중 중심선과 Duckiebot의 최대 Y 편차가 0.10 m 이내인지도 확인한다. `--gap`은 검은 선 일부가 끊겼을 때 정지하고 도착 신호를 내지 않는지 확인한다.

### 시험 기록

Isaac Sim 6.2.0, Windows, GeForce RTX 4060 Ti 8GB에서 측정했다. 정지 위치와 박스 좌표의 단위는 m, 방향의 단위는 °다.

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

참고 자료 · [프로젝트 안내](https://docs.google.com/document/d/1ka3kJ_Wc-FjlJure29fODwTKzS08tliZ1VsvKSwN7jQ/edit) · [Isaac Sim ROS 2 Python 실행 가이드](https://docs.isaacsim.omniverse.nvidia.com/latest/ros2_tutorials/bridge_configuration/tutorial_ros2_python.html)
