"""SO-101 경로점 적재 (Part B-1, R3).

큐브는 적재 구역의 정해진 위치(station_geometry.CUBE_FROM_STOP)에 있다고 보고,
접근·파지·들어올리기·이동·놓기 경로점을 관절 공간 표(WAYPOINTS)로 미리 정해 둔다.
실행 중에는 카메라·영상처리·역기구학을 쓰지 않고, 경로점 사이를 3차 다항식으로 보간해 재생한다.

- 경로점 표는 make_waypoints.py 가 URDF 역기구학으로 한 번 계산해 출력한 값이다.
- 재생 시작은 /mission/arrived 수신 (so101_ros.py), 마지막 경로점 도달 후 /mission/loaded 발행.
- 관절 엔코더 값(measured)은 경로점 도달 확인과 시간 초과 판정에만 쓴다.
"""

import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from station_geometry import ARM_BASE_FROM_STOP


JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
OPEN_ANGLE = 1.20
CLOSE_ANGLE = -0.12
# The URDF's tool frame is on the fixed-jaw side of a 42 mm grasp.
TOOL_X_OFFSET = 0.021
PARKED = (1.45, 0.0, 0.0, 0.0, 0.0)
URDF = Path(__file__).resolve().parents[1] / "assets" / "so101" / "so101_new_calib.urdf"

# ---------------------------------------------------------------------------
# 경로점 표 (rad). make_waypoints.py 출력값을 그대로 붙여 넣는다.
# (이름, (shoulder_pan, shoulder_lift, elbow_flex, wrist_flex, wrist_roll), gripper)
# ---------------------------------------------------------------------------
# BEGIN WAYPOINTS (generated)
WAYPOINTS = (
    ("home", (+1.45000, +0.00000, +0.00000, +0.00000, +0.00000), OPEN_ANGLE),
    ("approach", (+1.77362, -0.11888, -0.05350, +1.65806, +0.25319), OPEN_ANGLE),
    ("lower to cube", (+1.77362, +0.06300, +0.35458, +1.15322, +0.25150), OPEN_ANGLE),
    ("close gripper", (+1.77362, +0.06300, +0.35458, +1.15322, +0.25150), CLOSE_ANGLE),
    ("lift cube", (+1.77362, -0.11888, -0.05350, +1.65806, +0.25319), CLOSE_ANGLE),
    ("move over tray", (-0.05411, -0.26068, +0.10597, +1.65806, -1.57687), CLOSE_ANGLE),
    ("lower into tray", (-0.05408, -0.17576, +0.37126, +1.37530, -1.57620), CLOSE_ANGLE),
    ("open gripper", (-0.05408, -0.17576, +0.37126, +1.37530, -1.57620), OPEN_ANGLE),
    ("withdraw", (-0.05411, -0.26068, +0.10597, +1.65806, -1.57687), OPEN_ANGLE),
    ("home", (+1.45000, +0.00000, +0.00000, +0.00000, +0.00000), OPEN_ANGLE),
)
# END WAYPOINTS

# 보간·판정 설정
V_MAX = 0.8             # 팔 관절 최대 속도 (rad/s). 3차 보간의 최대 속도 = 1.5 × 변위 / T
T_MIN = 0.6             # 팔이 움직이는 구간의 최소 시간 (s)
T_GRIPPER = 0.8         # 그리퍼만 움직이는 구간 시간 (s)
ARM_TOLERANCE = 0.055   # 경로점 도달 판정: 팔 관절 오차 (rad)
JAW_TOLERANCE = 0.11    # 그리퍼 열기 도달 판정 (rad)
SETTLE_TICKS = 8        # 도달 상태가 연속으로 유지되어야 하는 물리 스텝 수
SETTLE_TIMEOUT = 3.0    # 보간이 끝난 뒤 도달을 기다리는 최대 시간 (s)
TIP_TOLERANCE = 0.018   # 큐브를 든 구간의 그리퍼 끝 위치 판정 (m)


class ArmKinematics:
    """URDF 관절 사슬의 순기구학과 (오프라인용) 역기구학."""

    def __init__(self):
        joints = {joint.attrib["name"]: joint for joint in ET.parse(URDF).getroot().findall("joint")}
        self.chain = []
        self.limits = []
        for name in (*JOINTS[:-1], "gripper_frame_joint"):
            joint = joints[name]
            origin = joint.find("origin")
            xyz = np.fromstring(origin.attrib["xyz"], sep=" ")
            rotation = Rotation.from_euler("xyz", np.fromstring(origin.attrib["rpy"], sep=" ")).as_matrix()
            self.chain.append((xyz, rotation))
            if name != "gripper_frame_joint":
                limit = joint.find("limit")
                self.limits.append((float(limit.attrib["lower"]), float(limit.attrib["upper"])))
        self.lower, self.upper = np.array(self.limits).T

    def forward(self, angles):
        position = np.zeros(3)
        rotation = np.eye(3)
        for i, (offset, fixed) in enumerate(self.chain):
            position += rotation @ offset
            rotation = rotation @ fixed
            if i < len(angles):
                cosine, sine = np.cos(angles[i]), np.sin(angles[i])
                rotation = rotation @ np.array(((cosine, -sine, 0), (sine, cosine, 0), (0, 0, 1)))
        return position, rotation

    @staticmethod
    def to_base(point):
        """정지선 기준 좌표 -> 팔 베이스 좌표. 베이스는 Z축으로 -90° 돌려 설치되어 있다."""
        desired = np.asarray(point, dtype=float) - ARM_BASE_FROM_STOP
        return np.array((-desired[1], desired[0], desired[2]))

    def solve(self, point, seed):
        """정지선 기준 점에 그리퍼를 아래로 향하게 두는 5관절 각도. 경로점 표를 만들 때만 쓴다."""
        from scipy.optimize import least_squares

        target = self.to_base(point)
        points_down = np.array((0, 0, -1))
        jaw_axis = np.array((0, 1, 0))

        def error(angles):
            position, rotation = self.forward(angles)
            return np.r_[position - target, 0.07 * (rotation[:, 2] - points_down), 0.035 * (rotation[:, 0] - jaw_axis)]

        seed = np.clip(np.asarray(seed, dtype=float)[:5], self.lower + 1e-5, self.upper - 1e-5)
        fit = least_squares(error, seed, bounds=(self.lower, self.upper), max_nfev=200)
        position, rotation = self.forward(fit.x)
        if np.linalg.norm(position - target) > 0.012 or rotation[2, 2] > -0.89:
            raise ValueError(f"target {tuple(point)} is outside the top-down workspace")
        return fit.x


def cubic(q0, q1, s):
    """3차 다항식 보간. s = t/T (0~1), 양 끝 속도 0: q(s) = q0 + (q1 - q0)(3s² - 2s³)."""
    s = min(max(s, 0.0), 1.0)
    return q0 + (q1 - q0) * (3 * s * s - 2 * s * s * s)


def segment_time(q0, q1):
    """구간 시간 T. 3차 보간의 최대 관절 속도 1.5·|Δq|/T 가 V_MAX 를 넘지 않게 정한다."""
    arm_step = float(np.max(np.abs(np.asarray(q1)[:5] - np.asarray(q0)[:5])))
    if arm_step < 1e-4:
        return T_GRIPPER
    return max(T_MIN, 1.5 * arm_step / V_MAX)


class WaypointPlayer:
    """고정 경로점 표를 3차 보간으로 재생한다. 도달 실패·시간 초과 시 그 자리에서 멈춘다.

    run.py 와의 약속 (원격조작 패치와 같은 인터페이스):
      start()               적재 시작 (/mission/arrived 수신 시). 두 번째 호출부터는 무시
      tick(measured) -> q   물리 스텝마다 호출, 6관절 위치 목표(rad) 반환
      resume_from(measured) 원격조작 뒤 현재 자세부터 현재 구간을 다시 보간
      complete, phase, status, command
    """

    def __init__(self, waypoints=WAYPOINTS, dt=1 / 60, log_path=None):
        if not waypoints:
            raise RuntimeError("WAYPOINTS is empty. Run make_waypoints.py and paste its table.")
        self.waypoints = [(name, np.array((*arm, jaw), dtype=float)) for name, arm, jaw in waypoints]
        self.dt = dt
        self.kinematics = ArmKinematics()
        self.status = "waiting for /mission/arrived"
        self.phase = "idle"
        self.command = self.waypoints[0][1].copy()
        self.index = 0
        self.start_pose = self.command.copy()
        self.target = self.command.copy()
        self.duration = 0.0
        self.elapsed = 0.0
        self.settled_ticks = 0
        self.complete = False
        self.ticks = 0
        self.log = open(log_path, "w", encoding="utf-8") if log_path else None
        if self.log:
            header = ["t_s", "phase", "waypoint"] + [f"cmd_{j}" for j in JOINTS] + [f"meas_{j}" for j in JOINTS]
            self.log.write(",".join(header) + "\n")

    def start(self):
        if self.phase != "idle":
            return False
        print("SO-101: waypoint run started", flush=True)
        self._begin(0, self.command)
        return True

    def _begin(self, index, from_pose):
        self.index = index
        name, target = self.waypoints[index]
        self.start_pose = np.asarray(from_pose, dtype=float).copy()
        self.target = target
        self.duration = segment_time(self.start_pose, self.target)
        self.elapsed = 0.0
        self.settled_ticks = 0
        self.phase = "move"
        self.status = f"W{index} {name}"
        print(f"SO-101: W{index} {name} ({self.duration:.2f} s)", flush=True)

    def resume_from(self, measured):
        self.command = np.asarray(measured, dtype=float).copy()
        if self.phase == "move":
            self._begin(self.index, self.command)

    def fail(self, reason):
        self.phase = "failed"
        self.status = reason
        print(f"SO-101 stopped: {reason}", flush=True)

    def _reached(self, measured):
        arm_ok = np.max(np.abs(measured[:5] - self.target[:5])) < ARM_TOLERANCE
        carrying = self.target[-1] == CLOSE_ANGLE or self.waypoints[self.index][0] == "withdraw"
        if not arm_ok and carrying:
            # 큐브를 든 구간은 관절 오차 대신 그리퍼 끝 위치·방향으로도 도달을 판정한다.
            position, axes = self.kinematics.forward(measured[:5])
            target_position, target_axes = self.kinematics.forward(self.target[:5])
            arm_ok = np.linalg.norm(position - target_position) < TIP_TOLERANCE and axes[:, 2] @ target_axes[:, 2] > 0.97
        # 닫기는 큐브에 막혀 목표각에 닿지 않으므로 명령만 확인한다.
        jaw_ok = self.target[-1] == CLOSE_ANGLE or abs(measured[-1] - self.target[-1]) < JAW_TOLERANCE
        return bool(arm_ok and jaw_ok)

    def tick(self, measured):
        measured = np.asarray(measured, dtype=float)
        self.ticks += 1
        if self.phase == "move":
            self.elapsed += self.dt
            self.command = cubic(self.start_pose, self.target, self.elapsed / self.duration)
            if self.elapsed >= self.duration:
                self.settled_ticks = self.settled_ticks + 1 if self._reached(measured) else 0
                if self.settled_ticks >= SETTLE_TICKS:
                    if self.index + 1 < len(self.waypoints):
                        self._begin(self.index + 1, self.target)
                    else:
                        self.phase = "done"
                        self.complete = True
                        self.status = "waypoints finished"
                        print("SO-101: waypoints finished", flush=True)
                elif self.elapsed >= self.duration + SETTLE_TIMEOUT:
                    self.fail(f"{self.status}: not reached (timed out)")
        if self.log and self.phase != "idle" and self.ticks % 6 == 0:
            row = [f"{self.ticks * self.dt:.3f}", self.phase, str(self.index)]
            row += [f"{v:.4f}" for v in self.command] + [f"{v:.4f}" for v in measured]
            self.log.write(",".join(row) + "\n")
            self.log.flush()
        return self.command

    def close(self):
        if self.log:
            self.log.close()
            self.log = None


# 원격조작 패치(isaac_patch/run.py)가 쓰는 이름을 그대로 둔다.
Handoff = WaypointPlayer
