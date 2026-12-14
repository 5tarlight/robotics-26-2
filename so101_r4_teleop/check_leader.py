#!/usr/bin/env python3
"""ROS 없이 leader 값을 읽어 도(deg)와 변환된 rad 를 출력 (보정값 SIGN/OFFSET 찾을 때 사용).

python check_leader.py --port COM3 --id leader_g5
python check_leader.py --fake
"""
import argparse, math, time
import so101_core as core

p = argparse.ArgumentParser()
p.add_argument("--port", default="COM3")
p.add_argument("--id", default="leader_g5")
p.add_argument("--fake", action="store_true")
p.add_argument("--calib", default="")
p.add_argument("--seconds", type=float, default=0, help="0 이면 Ctrl+C 까지")
a = p.parse_args()
if a.calib:
    core.load_calib_yaml(a.calib)

leader = core.FakeLeader() if a.fake else core.make_lerobot_leader(a.port, a.id)
leader.connect()
t_end = time.time() + a.seconds if a.seconds else None
try:
    while t_end is None or time.time() < t_end:
        act = leader.get_action()
        q = core.clamp(core.real_to_sim(act))
        print(" | ".join(f"{core.SHORT[j]} {act[f'{j}.pos']:7.1f}deg -> {r:+.3f}rad ({math.degrees(r):+6.1f})"
                         for j, r in zip(core.JOINTS, q)))
        time.sleep(0.5)
except KeyboardInterrupt:
    pass
finally:
    leader.disconnect()
