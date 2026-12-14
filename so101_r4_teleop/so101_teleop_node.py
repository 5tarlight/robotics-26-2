#!/usr/bin/env python3
"""R4: 실물 SO-101 leader arm -> Isaac Sim SO-101 원격조작 ROS 2 노드.

모드 (한 번에 하나만 관절 명령을 보냄)
  idle     : 아무 명령도 보내지 않음 (Isaac Sim 팔은 마지막 목표 유지)
  teleop   : leader arm 관절값 -> 보정 -> rad -> command_topic
  waypoint : 경로점 + 3차 보간 재생 (또는 waypoint_input_topic 을 대신 중계)
모드를 바꿀 때는 마지막 명령에서 새 목표로 ramp_time 초 동안 부드럽게 넘어간다.

모드 바꾸기
  - 노드 터미널에서 키 입력: t(teleop) w(waypoint) i(idle) + Enter
  - 토픽: ros2 topic pub --once /so101/mode std_msgs/msg/String "{data: teleop}"

실행 예
  python3 so101_teleop_node.py --ros-args -p source:=fake
  python3 so101_teleop_node.py --ros-args -p source:=leader -p leader_port:=/dev/ttyACM0 -p leader_id:=leader_g5
"""
import sys
import threading

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import String

import so101_core as core

MODES = ("idle", "teleop", "waypoint")


class So101TeleopNode(Node):
    def __init__(self):
        super().__init__("so101_teleop")
        P = self.declare_parameter
        P("source", "fake")                         # leader | fake | udp
        P("leader_port", "/dev/ttyACM0")
        P("leader_id", "leader_g5")
        P("udp_port", 50101)
        P("udp_bind", "127.0.0.1")                  # 노트북에서 보내면 0.0.0.0
        P("command_topic", "/so101/joint_command")   # 팀원 Isaac Sim 쪽 이름에 맞춰 변경
        P("state_topic", "/so101/joint_states")      # 있으면 시작 자세로 사용, 없어도 됨
        P("mode_topic", "/so101/mode")
        P("waypoint_input_topic", "")                # 비우면 내장 경로점 재생, 주면 그 토픽 중계
        P("joint_names", core.JOINTS)                # Isaac Sim USD 의 관절 이름 (JOINTS 순서대로)
        P("initial_mode", "idle")
        P("rate_hz", 30.0)
        P("ramp_time", 1.0)
        P("calib_file", "")                          # calib.yaml 경로 (sign/offset_deg)
        P("keyboard", True)

        g = lambda n: self.get_parameter(n).value
        if g("calib_file"):
            core.load_calib_yaml(g("calib_file"))
        self.joint_names = list(g("joint_names"))
        if len(self.joint_names) != 6:
            raise ValueError("joint_names 는 6개여야 합니다 (pan, lift, elbow, wrist_flex, roll, gripper 순)")
        self.dt = 1.0 / float(g("rate_hz"))
        self.ramp_time = float(g("ramp_time"))
        self.external_wp = bool(g("waypoint_input_topic"))

        # 입력 장치
        src = g("source")
        if src == "leader":
            self.leader = core.make_lerobot_leader(g("leader_port"), g("leader_id"))
        elif src == "udp":
            self.leader = core.UdpLeader(int(g("udp_port")), g("udp_bind"))
        else:
            self.leader = core.FakeLeader()
        self.leader.connect()
        self.get_logger().info(f"입력: {src}, 명령 토픽: {g('command_topic')}, 관절 이름: {self.joint_names}")

        self.pub = self.create_publisher(JointState, g("command_topic"), 10)
        self.mode_pub = self.create_publisher(String, "/so101/active_mode", 10)
        self.create_subscription(String, g("mode_topic"), lambda m: self.set_mode(m.data.strip()), 10)
        self.create_subscription(JointState, g("state_topic"), self.on_state, 10)
        if self.external_wp:
            self.ext_cmd = None
            self.create_subscription(JointState, g("waypoint_input_topic"), self.on_ext_wp, 10)

        self.last_cmd = None      # 마지막으로 보낸 명령 (rad, JOINTS 순서)
        self.measured = None      # Isaac Sim 이 알려 준 현재 관절값
        self.mode = "idle"
        self.ramp = None
        self.player = None
        self.k = 0
        self.lock = threading.Lock()
        self.set_mode(g("initial_mode"))
        self.create_timer(self.dt, self.tick)

        if g("keyboard") and sys.stdin.isatty():
            threading.Thread(target=self.keyboard_loop, daemon=True).start()
            self.get_logger().info("키: t=teleop, w=waypoint, i=idle (입력 후 Enter)")

    # ---------- 콜백 ----------
    def on_state(self, msg):
        if not msg.name:
            return
        pos = dict(zip(msg.name, msg.position))
        if all(n in pos for n in self.joint_names):
            self.measured = [pos[n] for n in self.joint_names]

    def on_ext_wp(self, msg):
        pos = dict(zip(msg.name, msg.position)) if msg.name else {}
        if msg.name and all(n in pos for n in self.joint_names):
            self.ext_cmd = [pos[n] for n in self.joint_names]
        elif len(msg.position) == 6:
            self.ext_cmd = list(msg.position)

    def keyboard_loop(self):
        keys = {"t": "teleop", "w": "waypoint", "i": "idle"}
        for line in sys.stdin:
            k = line.strip().lower()[:1]
            if k in keys:
                self.set_mode(keys[k])

    # ---------- 모드 ----------
    def current_pose(self):
        return self.last_cmd or self.measured

    def set_mode(self, mode):
        if mode not in MODES:
            self.get_logger().warn(f"알 수 없는 모드 '{mode}' (가능: {MODES})")
            return
        with self.lock:
            start = self.current_pose()
            self.mode = mode
            self.ramp = core.Ramp(start, self.ramp_time) if start is not None else None
            self.player = None
            if mode == "waypoint" and not self.external_wp:
                if start is None:
                    start = core.real_to_sim(core.WAYPOINTS[0])
                self.player = core.WaypointPlayer(start)
                self.ramp = None  # 경로점 재생이 이미 현재 자세에서 시작함
        self.get_logger().info(f"모드 -> {mode}")
        self.mode_pub.publish(String(data=mode))

    # ---------- 주기 ----------
    def tick(self):
        # 모드를 1초마다 다시 알린다: 시작 직후 한 번만 보내면 Isaac Sim 쪽이 아직 연결 전이라 놓칠 수 있다.
        if self.k % int(round(1.0 / self.dt)) == 0:
            self.mode_pub.publish(String(data=self.mode))
        with self.lock:
            target = None
            if self.mode == "teleop":
                action = self.leader.get_action()
                if action is None:
                    self.k += 1
                    return
                target = core.real_to_sim(action)
                if self.k % int(round(1.0 / self.dt)) == 0:  # 1초마다 보정 확인용 출력
                    deg = " ".join(f"{core.SHORT[j]}={action[f'{j}.pos']:6.1f}" for j in core.JOINTS)
                    self.get_logger().info(f"[leader deg] {deg}")
            elif self.mode == "waypoint":
                if self.player is not None:
                    target, seg = self.player.step(self.dt)
                    if self.player.done():
                        self.get_logger().info("경로점 재생 끝 -> idle")
                        self.mode = "idle"
                        self.mode_pub.publish(String(data="idle"))
                else:
                    target = self.ext_cmd
            if target is None:
                self.k += 1
                return
            if self.ramp is not None:
                target = self.ramp.step(target, self.dt)
                if self.ramp.done():
                    self.ramp = None
            target = core.clamp(target)
            self.publish(target)
            self.last_cmd = target
            self.k += 1

    def publish(self, q):
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.name = self.joint_names
        msg.position = [float(v) for v in q]
        self.pub.publish(msg)

    def destroy_node(self):
        try:
            self.leader.disconnect()
        finally:
            super().destroy_node()


def main():
    rclpy.init()
    node = So101TeleopNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
