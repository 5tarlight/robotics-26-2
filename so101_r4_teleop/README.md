# SO-101 leader arm 원격조작 (R4)

실물 SO-101 leader arm의 관절각을 읽어 Isaac Sim의 SO-101(follower)로 보내는 ROS 2 노드.
Isaac Sim 6.2에 들어 있는 ROS 2 Jazzy(rclpy)를 그대로 쓰므로 ROS 2를 따로 설치할 필요가 없다.

| 파일 | 역할 |
| --- | --- |
| `so101_teleop_node.py` | 원격조작 노드. `/so101/joint_command` 발행, `/so101/joint_states`·`/so101/mode` 사용 |
| `so101_core.py` | leader 값 → 시뮬레이터 관절각(rad) 변환, 보정 적용 |
| `calib.yaml` | 관절별 방향(`sign`)·오프셋(`offset_deg`)·그리퍼 범위 |
| `run_teleop.ps1` | Windows 실행 스크립트 (Isaac Sim 내장 Jazzy 환경 설정) |
| `leader_udp_sender.py` | lerobot과 rclpy를 한 파이썬에서 못 쓸 때 leader 값을 UDP로 보내는 보조 프로그램 |
| `check_leader.py` | leader arm 연결·관절값 확인용 |

## 실행

```powershell
.\run.ps1 --route slalom --mode load --gui          # 시뮬레이터 (저장소 루트)
.\so101_r4_teleop\run_teleop.ps1 -Source fake -Mode teleop      # leader 없이 시험
.\so101_r4_teleop\run_teleop.ps1 -Source leader -LeaderPort COM3 # 실물 leader
```

노드 창에서 `t` = teleop, `w` = waypoint, `i` = idle 입력 후 Enter. `/so101/mode`가 `teleop`일 때만 시뮬레이터 팔이 `/so101/joint_command`를 따르고,
그 외에는 `--mode load`의 경로점 재생이 팔을 명령한다.

`-IsaacSimDir`로 Isaac Sim 설치 경로를, `-Python`으로 사용할 파이썬을 바꿀 수 있다(기본: leader는 `.venv-lerobot`, 그 외는 Isaac Sim 파이썬).

## 시험 결과

- leader → 시뮬레이터 추종 평균 관절 오차 0.59°
