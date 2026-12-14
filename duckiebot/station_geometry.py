"""Measured dimensions of the loading station (PDF 1.4 integrated mission), in metres, relative to the red stop line.

B-1 경로점 방식: 큐브는 작업대 위 정해진 위치에 있고, SO-101이 고정 경로점으로 집어
정지선에 도킹한 Duckiebot의 적재함(Tray)에 싣는다 (PDF 1.3·1.4, R3). 카메라·영상처리는 팔에 쓰지 않는다.
"""

ARM = "/World/SO101"
ARM_ROOT = f"{ARM}/Geometry/base_link"
TABLE = "/World/LoadingTable"
CUBE = "/World/Cube"
STATION_CAMERA = "/World/HandoffCamera"   # 패널 화면 표시용 (팔 제어에 쓰지 않음)
BOX_SIZE = 0.042                          # 빨간 큐브 한 변
CUBE_MASS = 0.038

# 작업대: Duckiebot 경로 옆 (y > 0.14), 정지선 뒤쪽. 팔과 큐브를 같은 높이에 올려 적재함 높이까지 닿게 한다.
TABLE_TOP = 0.08
TABLE_CENTER = (-0.325, 0.25)             # (x, y) 정지선 기준
TABLE_SIZE = (0.45, 0.22)                 # x 길이, y 폭 → y 0.14~0.36
ARM_BASE_FROM_STOP = (-0.250, 0.210, TABLE_TOP + 0.012)
CUBE_FROM_STOP = (-0.450, 0.210, TABLE_TOP + BOX_SIZE / 2)   # 큐브 중심 (고정 위치)

# Duckiebot 적재함 (scene.make_robot 의 Tray, 차체 기준 x −0.022, 윗면 높이 0.034 + 0.067 + 0.008).
# 도킹 시 차체 x: 정지선 −0.232 m (README 시험 A-04, 빈 적재함 도킹 실측). 팀 PC에서 --verify 로 다시 확인한다.
DOCKED_CHASSIS_X = -0.232
TRAY_OFFSET_X = -0.022
TRAY_TOP = 0.109
TRAY_INNER = (0.137, 0.098)               # 길이(x, 앞뒤는 열림), 좌우 턱 사이 폭(y)
TRAY_LIP_TOP = 0.129
TRAY_FROM_STOP = (DOCKED_CHASSIS_X + TRAY_OFFSET_X, 0.0, TRAY_TOP)

CAMERA_FROM_STOP = (-0.300, 0.110, 0.90)
CAMERA_FOCAL = 0.026
CAMERA_APERTURE = 0.028
CAMERA_RESOLUTION = (304, 400)
