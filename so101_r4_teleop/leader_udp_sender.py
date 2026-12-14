#!/usr/bin/env python3
"""(대체 경로) rclpy 와 lerobot 이 한 파이썬에서 같이 import 안 될 때만 사용.
LeRobot 환경에서 leader 값을 읽어 UDP 로 노드(source:=udp)에 보낸다. ROS 2 불필요.

python leader_udp_sender.py --port COM3 --id leader_g5
노트북 -> 다른 Isaac PC: python leader_udp_sender.py --port COM3 --id leader_g5 --host 192.168.0.23
"""
import argparse, json, socket, time
import so101_core as core

p = argparse.ArgumentParser()
p.add_argument("--port", default="COM3")
p.add_argument("--id", default="leader_g5")
p.add_argument("--udp-port", type=int, default=50101)
p.add_argument("--host", default="127.0.0.1", help="Isaac Sim PC 의 IP (노트북에서 보낼 때)")
p.add_argument("--fake", action="store_true")
p.add_argument("--fps", type=float, default=30.0)
a = p.parse_args()

leader = core.FakeLeader() if a.fake else core.make_lerobot_leader(a.port, a.id)
leader.connect()
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
try:
    while True:
        t0 = time.perf_counter()
        s.sendto(json.dumps(leader.get_action()).encode(), (a.host, a.udp_port))
        time.sleep(max(0.0, 1.0 / a.fps - (time.perf_counter() - t0)))
except KeyboardInterrupt:
    pass
finally:
    leader.disconnect()
