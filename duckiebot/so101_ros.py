"""SO-101 팔 제어 노드의 ROS 2 경계 (R3 관절 토픽·경로점 적재 신호, R4 leader arm 원격조작).

- 발행  /so101/joint_states  (sensor_msgs/JointState, rad) : 시뮬레이션 팔의 현재 관절각
- 구독  /so101/joint_command (sensor_msgs/JointState, rad) : 원격조작 명령 (teleop 모드에서만 적용)
- 구독  /so101/mode          (std_msgs/String)             : "teleop" 이면 원격조작, 그 외("auto", "idle", "waypoint")는 경로점 재생
- 구독  /mission/arrived     (std_msgs/Bool, Reliable·Transient Local) : 첫 true 에서 경로점 적재 시작
- 발행  /mission/loaded      (std_msgs/Bool, Reliable·Volatile)        : 경로점 실행이 끝나면 true 한 번
한 번에 하나만 팔을 명령한다: teleop 모드에서는 경로점 재생을 멈추고, 끝나면 현재 자세부터 이어 간다.
같은 신호를 다시 받거나 순서가 맞지 않는 신호(도착 전 완료 등)는 무시한다.
"""

import time

import numpy as np
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import Bool, String

JOINTS = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper")
COMMAND_TIMEOUT_S = 0.5


class So101RosNode(Node):
    def __init__(self, lower, upper, on_arrived=None):
        super().__init__("so101_sim")
        self.lower, self.upper = np.asarray(lower), np.asarray(upper)
        self.mode = "auto"
        self.command = None
        self.command_time = float("-inf")
        self.on_arrived = on_arrived
        self.arrived = False
        self.loaded = False
        self.state_pub = self.create_publisher(JointState, "/so101/joint_states", 10)
        self.create_subscription(JointState, "/so101/joint_command", self._on_command, 10)
        self.create_subscription(String, "/so101/mode", self._on_mode, 10)
        self.create_subscription(String, "/so101/active_mode", self._on_mode, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Bool, "/mission/arrived", self._on_arrived, latched)
        self.loaded_pub = self.create_publisher(Bool, "/mission/loaded", 10)

    def _on_mode(self, message):
        mode = message.data.strip()
        if mode != self.mode:
            self.get_logger().info(f"SO-101 mode -> {mode}")
            self.mode = mode
            self.command = None

    def _on_command(self, message):
        if message.name:
            pos = dict(zip(message.name, message.position))
            if not all(name in pos for name in JOINTS):
                return
            q = np.array([pos[name] for name in JOINTS], dtype=float)
        elif len(message.position) == len(JOINTS):
            q = np.array(message.position, dtype=float)
        else:
            return
        if np.all(np.isfinite(q)):
            self.command = np.clip(q, self.lower, self.upper)
            self.command_time = time.monotonic()

    def _on_arrived(self, message):
        if not message.data or self.arrived:
            return  # false 또는 같은 미션의 두 번째 도착 신호는 무시
        self.arrived = True
        self.get_logger().info("/mission/arrived received -> start waypoint loading")
        if self.on_arrived is not None:
            self.on_arrived()

    @property
    def teleop(self):
        return self.mode == "teleop"

    def teleop_command(self):
        """teleop 모드이고 최근 명령이 있으면 그 명령, 없으면 None (팔은 제자리 유지)."""
        if self.teleop and self.command is not None and time.monotonic() - self.command_time <= COMMAND_TIMEOUT_S:
            return self.command
        return None

    def publish_loaded(self):
        """경로점 실행이 끝났을 때 한 번만 /mission/loaded true 를 보낸다."""
        if self.arrived and not self.loaded:
            self.loaded_pub.publish(Bool(data=True))
            self.loaded = True
            self.get_logger().info("/mission/loaded published (waypoints finished)")
            return True
        return False

    def publish_state(self, measured):
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = list(JOINTS)
        message.position = [float(v) for v in measured]
        self.state_pub.publish(message)
