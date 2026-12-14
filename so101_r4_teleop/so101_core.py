"""SO-101 R4 원격조작 공통 로직 (ROS 2 없이도 import 가능).

단위 약속 (airobotics_ws/lerobot_so101/sim/common.py 와 같음)
- LeRobot leader (use_degrees): 팔 관절 = 도(deg), gripper = 0(닫힘)~100(열림)
- Isaac Sim 관절 명령: 모든 관절 rad

보정: 실습실에서 실물 leader와 Isaac Sim 팔을 나란히 움직여 보고
  - 방향이 반대인 관절  -> SIGN 을 -1
  - 자세가 일정하게 어긋나는 관절 -> OFFSET_DEG 에 차이(도)
를 적는다. 값은 이 파일 또는 calib.yaml(--calib) 로 바꿀 수 있다.
"""
import math
import time

JOINTS = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"]
SHORT = {"shoulder_pan": "pan", "shoulder_lift": "lift", "elbow_flex": "elbow",
         "wrist_flex": "wflex", "wrist_roll": "roll", "gripper": "grip"}

SIGN = {j: 1.0 for j in JOINTS}
OFFSET_DEG = {j: 0.0 for j in JOINTS}

# LeRobot gripper 0~100 을 sim gripper 각도 범위(도)로 펼친다 (so101_new_calib 모델 기준)
GRIP_LO_DEG, GRIP_HI_DEG = -10.0, 100.0

# 안전용 관절 한계(rad). SO-101 URDF(so101_new_calib) 값 근사치.
# Isaac Sim 에 임포트한 USD 의 실제 한계와 다르면 여기를 고친다.
LIMITS_RAD = {
    "shoulder_pan": (-1.920, 1.920),
    "shoulder_lift": (-1.745, 1.745),
    "elbow_flex": (-1.690, 1.690),
    "wrist_flex": (-1.658, 1.658),
    "wrist_roll": (-2.744, 2.841),
    "gripper": (-0.175, 1.745),
}

# 경로점 (LeRobot 단위: 도, gripper 0~100). common.py 의 예시와 같음.
# B-1 에서 설계한 실제 경로점으로 바꿔 쓰면 된다.
#            pan  lift  elbow wrist roll grip
WAYPOINTS = [
    [0, -60, 60, 60, 0, 0],      # W0 준비 자세
    [30, -10, 30, 70, 0, 80],    # W1 A 위, gripper 열기
    [30, 5, 20, 70, 0, 80],      # W2 A로 내려가기
    [30, 5, 20, 70, 0, 0],       # W3 gripper 닫기 (집기)
    [30, -10, 30, 70, 0, 0],     # W4 들어 올리기
    [-30, -10, 30, 70, 0, 0],    # W5 B 위로 이동
    [-30, 5, 20, 70, 0, 0],      # W6 B로 내려가기
    [-30, 5, 20, 70, 0, 80],     # W7 gripper 열기 (놓기)
    [0, -60, 60, 60, 0, 0],      # W8 준비 자세로 복귀
]
SEGMENT_TIME_S = 1.5


def load_calib_yaml(path):
    """calib.yaml 의 sign/offset_deg/grip 값을 덮어쓴다."""
    import yaml
    with open(path, encoding="utf-8") as f:
        c = yaml.safe_load(f) or {}
    for j, v in (c.get("sign") or {}).items():
        SIGN[j] = float(v)
    for j, v in (c.get("offset_deg") or {}).items():
        OFFSET_DEG[j] = float(v)
    global GRIP_LO_DEG, GRIP_HI_DEG
    GRIP_LO_DEG = float(c.get("grip_lo_deg", GRIP_LO_DEG))
    GRIP_HI_DEG = float(c.get("grip_hi_deg", GRIP_HI_DEG))


def real_to_sim(values):
    """LeRobot 값 {"shoulder_pan.pos": 도, ...} 또는 6개 리스트 -> rad 리스트 (JOINTS 순서).

    변환식: 팔  q = deg2rad(SIGN*v + OFFSET)
            gripper q = deg2rad(GRIP_LO + v/100*(GRIP_HI-GRIP_LO))
    """
    if isinstance(values, dict):
        vals = [float(values[f"{j}.pos"]) for j in JOINTS]
    else:
        vals = [float(v) for v in values]
    q = []
    for j, v in zip(JOINTS, vals):
        if j == "gripper":
            deg = GRIP_LO_DEG + v / 100.0 * (GRIP_HI_DEG - GRIP_LO_DEG)
        else:
            deg = SIGN[j] * v + OFFSET_DEG[j]
        q.append(math.radians(deg))
    return q


def clamp(q):
    return [min(max(v, LIMITS_RAD[j][0]), LIMITS_RAD[j][1]) for j, v in zip(JOINTS, q)]


def cubic(q0, q1, T, t):
    """3차 다항식 보간(시작·끝 속도 0): q0 + (q1-q0)(3s^2 - 2s^3)."""
    s = min(max(t / T, 0.0), 1.0) if T > 0 else 1.0
    a = 3 * s * s - 2 * s ** 3
    return [x0 + (x1 - x0) * a for x0, x1 in zip(q0, q1)]


class WaypointPlayer:
    """현재 자세 -> W0 -> ... -> Wn 을 3차 보간으로 재생 (rad)."""

    def __init__(self, start_rad, waypoints_deg=WAYPOINTS, seg_t=SEGMENT_TIME_S):
        self.points = [list(start_rad)] + [real_to_sim(w) for w in waypoints_deg]
        self.seg_t = seg_t
        self.t = 0.0

    @property
    def duration(self):
        return self.seg_t * (len(self.points) - 1)

    def done(self):
        return self.t >= self.duration

    def step(self, dt):
        self.t = min(self.t + dt, self.duration)
        i = min(int(self.t // self.seg_t), len(self.points) - 2)
        return cubic(self.points[i], self.points[i + 1], self.seg_t, self.t - i * self.seg_t), i


class Ramp:
    """모드 전환 시 순간이동 방지: 마지막 명령 -> 새 목표로 T초 동안 부드럽게 이동.
    목표가 계속 바뀌는(원격조작) 경우에도 매 주기 최신 목표를 따라간다."""

    def __init__(self, start_rad, T=1.0):
        self.start = list(start_rad)
        self.T = T
        self.t = 0.0

    def done(self):
        return self.t >= self.T

    def step(self, target, dt):
        self.t = min(self.t + dt, self.T)
        return cubic(self.start, target, self.T, self.t)


class FakeLeader:
    """하드웨어 없이 시험용: 관절마다 천천히 사인파로 움직이는 가짜 leader (LeRobot 단위)."""

    AMP = {"shoulder_pan": 30, "shoulder_lift": 25, "elbow_flex": 25,
           "wrist_flex": 30, "wrist_roll": 45, "gripper": 50}
    CENTER = {"shoulder_pan": 0, "shoulder_lift": -30, "elbow_flex": 30,
              "wrist_flex": 60, "wrist_roll": 0, "gripper": 50}

    def __init__(self, period_s=8.0):
        self.t0 = time.monotonic()
        self.period = period_s

    def connect(self):
        pass

    def disconnect(self):
        pass

    def get_action(self):
        t = time.monotonic() - self.t0
        out = {}
        for k, j in enumerate(JOINTS):
            ph = 2 * math.pi * (t / self.period) + k * 0.7
            out[f"{j}.pos"] = self.CENTER[j] + self.AMP[j] * math.sin(ph)
        return out


def make_lerobot_leader(port, leader_id):
    """LeRobot SO101Leader 생성 (버전에 따라 모듈 경로가 달라 둘 다 시도)."""
    try:
        from lerobot.teleoperators.so_leader import SO101Leader, SO101LeaderConfig
    except ImportError:
        from lerobot.teleoperators.so101_leader import SO101Leader, SO101LeaderConfig
    return SO101Leader(SO101LeaderConfig(port=port, id=leader_id))


class UdpLeader:
    """rclpy 와 lerobot 이 같은 파이썬에 안 깔려 있을 때용.
    leader_udp_sender.py(LeRobot 환경)가 보내는 JSON 을 받는다."""

    def __init__(self, port=50101, bind="127.0.0.1"):
        import socket
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((bind, port))  # 다른 PC(노트북)에서 받으려면 bind="0.0.0.0"
        self.sock.setblocking(False)
        self.last = None

    def connect(self):
        pass

    def disconnect(self):
        self.sock.close()

    def get_action(self):
        import json
        while True:
            try:
                data, _ = self.sock.recvfrom(4096)
                self.last = json.loads(data.decode())
            except (BlockingIOError, ConnectionResetError):
                break
        return self.last  # 아직 못 받았으면 None
