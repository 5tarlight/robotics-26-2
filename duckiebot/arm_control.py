"""SO-101 handoff from a calibrated RGB-D camera and joint encoder readings."""

import xml.etree.ElementTree as ET
from collections import deque
from pathlib import Path

import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation

from station_geometry import (
    ARM_BASE_FROM_STOP, BIN_FLOOR_TOP, BIN_FROM_STOP, BIN_INTERIOR, BIN_RIM,
    BOX_SIZE, CAMERA_APERTURE, CAMERA_FOCAL, CAMERA_FROM_STOP,
)


JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
OPEN_ANGLE = 1.20
CLOSE_ANGLE = -0.12
# The URDF's tool frame is on the fixed-jaw side of a 42 mm grasp.
TOOL_X_OFFSET = 0.021
PARKED = (1.45, 0.0, 0.0, 0.0, 0.0)
URDF = Path(__file__).resolve().parents[1] / "assets" / "so101" / "so101_new_calib.urdf"


class ArmKinematics:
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

    def solve(self, point, measured):
        desired = np.asarray(point) - ARM_BASE_FROM_STOP
        # The base is mounted at -90 degrees about Z. This is a measured mounting transform.
        target = np.array((-desired[1], desired[0], desired[2]))
        points_down = np.array((0, 0, -1))
        jaw_axis = np.array((0, 1, 0))

        def error(angles):
            position, rotation = self.forward(angles)
            return np.r_[position - target, 0.07 * (rotation[:, 2] - points_down), 0.035 * (rotation[:, 0] - jaw_axis)]

        seed = np.clip(measured[:5], self.lower + 1e-5, self.upper - 1e-5)
        fit = least_squares(error, seed, bounds=(self.lower, self.upper), max_nfev=90)
        position, rotation = self.forward(fit.x)
        if np.linalg.norm(position - target) > 0.012 or rotation[2, 2] > -0.89:
            raise ValueError("observed target outside the calibrated top-down workspace")
        return fit.x


def observe_box(rgb, depth, *, in_bin=False):
    """Estimate the red cube centre from colour and optical-axis depth, in station coordinates."""
    height, width = rgb.shape[:2]
    depth = np.asarray(depth).reshape(height, width)
    r, g, b = rgb[..., :3].astype(np.float32).transpose(2, 0, 1)
    cx, cy, cz = CAMERA_FROM_STOP
    z = cz - depth
    top = (BIN_FLOOR_TOP if in_bin else 0) + BOX_SIZE
    rows, cols = np.nonzero((r > 100) & (r > 1.55 * g) & (r > 1.45 * b) & (abs(z - top) < 0.012))
    if not len(rows):
        return None
    focal_px = width * CAMERA_FOCAL / CAMERA_APERTURE
    x = cx + (cols + 0.5 - width / 2) * depth[rows, cols] / focal_px
    y = cy - (rows + 0.5 - height / 2) * depth[rows, cols] / focal_px
    if in_bin:
        bx, by, _ = BIN_FROM_STOP
        valid = (abs(x - bx) < BIN_INTERIOR[0] / 2) & (abs(y - by) < BIN_INTERIOR[1] / 2)
    else:
        valid = (x > -0.16) & (x < 0.015) & (abs(y) < 0.09)
    if np.count_nonzero(valid) < 35:
        return None
    return np.array((np.median(x[valid]), np.median(y[valid]), np.median(z[rows[valid], cols[valid]]) - BOX_SIZE / 2))


class Handoff:
    """Camera-confirmed pickup and placement. Holds on detection, reach or motion failure."""

    def __init__(self):
        self.ik = ArmKinematics()
        self.status = "waiting for Duckiebot"
        self.phase = "idle"
        self.command = np.array((*PARKED, OPEN_ANGLE))
        self.target = self.command.copy()
        self.target_pose = self.ik.forward(self.target[:5])
        self.steps = deque()
        self.samples = deque(maxlen=4)
        self.remaining = 0
        self.settled_ticks = 0
        self.complete = False

    def start(self):
        if self.phase == "idle":
            self.phase = "find"
            self.status = "locating the red box"
            self.remaining = 240

    def frame(self, rgb, depth, measured):
        if self.phase not in ("find", "confirm"):
            return
        point = observe_box(rgb, depth, in_bin=self.phase == "confirm")
        if point is None:
            self.samples.clear()
            return
        self.samples.append(point)
        if len(self.samples) < self.samples.maxlen:
            return
        points = np.array(self.samples)
        if np.max(np.ptp(points, axis=0)) > 0.009:
            return
        if self.phase == "confirm":
            self.complete = True
            self.phase = "done"
            self.status = "box in bin (camera confirmed)"
            return

        x, y, z = np.median(points, axis=0)
        print(f"SO-101 camera target: ({x:.4f}, {y:.4f}, {z:.4f}) m relative to stop line", flush=True)
        bx, by, _ = BIN_FROM_STOP
        above_box = (x + TOOL_X_OFFSET, y, z + 0.095)
        grip = (x + TOOL_X_OFFSET, y, z + 0.009)
        over_bin = (bx + TOOL_X_OFFSET, by, BIN_RIM + 0.088)
        release = (bx + TOOL_X_OFFSET, by, BIN_RIM + 0.038)
        self.steps.extend((
            ("approach", above_box, OPEN_ANGLE),
            ("lower to box", grip, OPEN_ANGLE),
            ("close gripper", None, CLOSE_ANGLE),
            ("lift box", above_box, CLOSE_ANGLE),
            ("move over bin", over_bin, CLOSE_ANGLE),
            ("lower over bin", release, CLOSE_ANGLE),
            ("open gripper", None, OPEN_ANGLE),
            ("withdraw", over_bin, OPEN_ANGLE),
            ("park arm", None, OPEN_ANGLE),
        ))
        self.advance(measured)

    def advance(self, measured):
        if not self.steps:
            self.phase = "confirm"
            self.status = "checking bin with camera"
            self.samples.clear()
            self.remaining = 240
            return
        name, point, jaw = self.steps.popleft()
        try:
            if name == "park arm":
                angles = PARKED
            else:
                angles = self.target[:5] if point is None else self.ik.solve(point, measured)
        except ValueError as error:
            self.fail(f"{name}: {error}")
            return
        self.target = np.r_[angles, jaw]
        self.target_pose = self.ik.forward(self.target[:5])
        self.phase = "move"
        self.status = name
        self.remaining = 285
        self.settled_ticks = 0
        print(f"SO-101: {name}", flush=True)

    def fail(self, reason):
        self.phase = "failed"
        self.status = reason
        self.target = self.command.copy()
        print(f"SO-101 stopped: {reason}", flush=True)

    def tick(self, measured):
        if self.phase in ("find", "move", "confirm"):
            self.remaining -= 1
            if self.remaining <= 0:
                self.fail(f"{self.status}: timed out")
        if self.phase == "move":
            self.command += np.clip(self.target - self.command, -0.023, 0.023)
            arm_at_target = np.max(abs(measured[:5] - self.target[:5])) < 0.055
            if not arm_at_target and self.status in ("move over bin", "lower over bin", "withdraw"):
                measured_point, measured_axes = self.ik.forward(measured[:5])
                target_point, target_axes = self.target_pose
                arm_at_target = (np.linalg.norm(measured_point - target_point) < 0.018
                                 and measured_axes[:, 2] @ target_axes[:, 2] > 0.97)
            jaw_commanded = abs(self.command[-1] - self.target[-1]) < 0.01
            jaw_at_target = self.target[-1] == CLOSE_ANGLE or abs(measured[-1] - self.target[-1]) < 0.11
            self.settled_ticks = self.settled_ticks + 1 if arm_at_target and jaw_commanded and jaw_at_target else 0
            if self.settled_ticks >= 8:
                self.advance(measured)
        return self.command
