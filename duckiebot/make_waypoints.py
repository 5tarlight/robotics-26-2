"""B-1 경로점 표를 한 번 계산한다 (오프라인, Isaac Sim 불필요).

고정 큐브 위치(station_geometry.CUBE_FROM_STOP)와 도킹한 Duckiebot 적재함 위치(TRAY_FROM_STOP)에서
접근·파지·들어올리기·이동·놓기 지점을 정하고, URDF 역기구학으로 관절각을 구해 출력한다.
실행 중에는 이 표만 재생하므로 역기구학을 다시 풀지 않는다.
보간 경로를 따라 팔 관절 위치가 Duckiebot·작업대와 겹치지 않는지도 대략 확인한다(관절 원점 기준).

    python make_waypoints.py           # 표 출력 (rad, deg, 순기구학 확인, 간섭 확인)
    python make_waypoints.py --write   # arm_control.py 의 WAYPOINTS 를 바꿔 씀
"""

import argparse
import re
from pathlib import Path

import numpy as np

from arm_control import (CLOSE_ANGLE, JOINTS, OPEN_ANGLE, PARKED, TOOL_X_OFFSET, ArmKinematics,
                         cubic, segment_time)
from station_geometry import (ARM_BASE_FROM_STOP, BOX_SIZE, CUBE_FROM_STOP, DOCKED_CHASSIS_X, TABLE_CENTER,
                              TABLE_SIZE, TABLE_TOP, TRAY_FROM_STOP, TRAY_LIP_TOP)

ABOVE = 0.095       # 큐브 위 접근 높이 (큐브 중심 기준, m)
GRASP = 0.009       # 파지 높이: 그리퍼 끝이 큐브 중심보다 9 mm 위
DROP = 0.005        # 놓을 때 큐브 바닥과 적재함 윗면 사이 (m)
OVER_TRAY = 0.050   # 적재함 위 이동 높이 (놓는 높이 기준, m)


def plan():
    x, y, z = CUBE_FROM_STOP
    tx, ty, top = TRAY_FROM_STOP
    above = (x + TOOL_X_OFFSET, y, z + ABOVE)
    grasp = (x + TOOL_X_OFFSET, y, z + GRASP)
    release = (tx + TOOL_X_OFFSET, ty, top + DROP + BOX_SIZE / 2 + GRASP)
    over_tray = (release[0], release[1], release[2] + OVER_TRAY)
    return [
        ("home", None, OPEN_ANGLE),
        ("approach", above, OPEN_ANGLE),
        ("lower to cube", grasp, OPEN_ANGLE),
        ("close gripper", grasp, CLOSE_ANGLE),
        ("lift cube", above, CLOSE_ANGLE),
        ("move over tray", over_tray, CLOSE_ANGLE),
        ("lower into tray", release, CLOSE_ANGLE),
        ("open gripper", release, OPEN_ANGLE),
        ("withdraw", over_tray, OPEN_ANGLE),
        ("home", None, OPEN_ANGLE),
    ]


def joint_points(ik, q):
    """관절 원점과 그리퍼 끝의 정지선 기준 좌표."""
    position, rotation, points = np.zeros(3), np.eye(3), []
    for i, (offset, fixed) in enumerate(ik.chain):
        position = position + rotation @ offset
        rotation = rotation @ fixed
        points.append(position.copy())
        if i < len(q):
            c, s = np.cos(q[i]), np.sin(q[i])
            rotation = rotation @ np.array(((c, -s, 0), (s, c, 0), (0, 0, 1)))
    ax, ay, az = ARM_BASE_FROM_STOP
    return [np.array((ax + p[1], ay - p[0], az + p[2])) for p in points]   # base -> stop (Z −90°)


def clearance(ik, table):
    """보간 경로 위 관절 원점이 Duckiebot 상자(턱·카메라 기둥 포함)와 작업대에 들어가는지 확인."""
    issues = []
    duck_x = (DOCKED_CHASSIS_X - 0.13, DOCKED_CHASSIS_X + 0.125)
    mast_x = (DOCKED_CHASSIS_X + 0.080, DOCKED_CHASSIS_X + 0.115)
    tx0, tx1 = TABLE_CENTER[0] - TABLE_SIZE[0] / 2, TABLE_CENTER[0] + TABLE_SIZE[0] / 2
    ty0, ty1 = TABLE_CENTER[1] - TABLE_SIZE[1] / 2, TABLE_CENTER[1] + TABLE_SIZE[1] / 2
    for k in range(1, len(table)):
        q0, q1 = np.r_[table[k - 1][2], 0], np.r_[table[k][2], 0]
        for s in np.linspace(0, 1, 41):
            q = cubic(q0, q1, s)[:5]
            for j, p in enumerate(joint_points(ik, q)[1:], start=1):
                x, y, z = p
                tool = j == len(ik.chain) - 1
                if duck_x[0] < x < duck_x[1] and abs(y) < 0.095:
                    floor = 0.205 if mast_x[0] < x < mast_x[1] and abs(y) < 0.03 else TRAY_LIP_TOP + 0.01
                    if z < floor and not tool:
                        issues.append((f"W{k-1}->W{k}", s, j, tuple(np.round(p, 3))))
                if tx0 < x < tx1 and ty0 < y < ty1 and z < TABLE_TOP + 0.005:
                    issues.append((f"W{k-1}->W{k}", s, j, tuple(np.round(p, 3))))
    return issues


def compute():
    ik = ArmKinematics()
    seed = np.array(PARKED)
    table = []
    for name, point, jaw in plan():
        arm = np.array(PARKED) if point is None else ik.solve(point, seed)
        seed = arm
        position, rotation = ik.forward(arm)
        error = None if point is None else float(np.linalg.norm(position - ik.to_base(point)))
        table.append((name, point, arm, jaw, error, float(rotation[2, 2])))
    return ik, table


def literal(ik, table):
    lines = ["WAYPOINTS = ("]
    for name, _, arm, jaw, _, _ in table:
        values = ", ".join(f"{v:+.5f}" for v in np.clip(arm, ik.lower, ik.upper))
        jaw_name = "OPEN_ANGLE" if jaw == OPEN_ANGLE else "CLOSE_ANGLE"
        lines.append(f'    ("{name}", ({values}), {jaw_name}),')
    lines.append(")")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--write", action="store_true")
    args = parser.parse_args()
    ik, table = compute()
    print(f"arm base = {ARM_BASE_FROM_STOP}, cube = {CUBE_FROM_STOP}, tray = {TRAY_FROM_STOP} (from stop line)")
    print("joint limits (rad):")
    for joint, lo, hi in zip(JOINTS, ik.lower, ik.upper):
        print(f"  {joint:14s} [{lo:+.4f}, {hi:+.4f}]")
    print("\n| # | name | target xyz from stop (m) | " + " | ".join(JOINTS) + " | IK err (mm) |")
    for i, (name, point, arm, jaw, error, _) in enumerate(table):
        xyz = "-" if point is None else "(" + ", ".join(f"{v:.3f}" for v in point) + ")"
        deg = " | ".join(f"{np.degrees(v):+.1f}°" for v in (*arm, jaw))
        err = "-" if error is None else f"{error * 1000:.2f}"
        print(f"| W{i} | {name} | {xyz} | {deg} | {err} |")
    issues = clearance(ik, table)
    print(f"\nclearance check: {'OK' if not issues else f'{len(issues)} samples inside an obstacle'}")
    for issue in issues[:10]:
        print("  ", issue)
    durations = [segment_time(np.r_[a[2], a[3]], np.r_[b[2], b[3]]) for a, b in zip(table, table[1:])]
    print("segment times (s):", ", ".join(f"{t:.2f}" for t in durations), f"| total {sum(durations):.1f}")
    text = literal(ik, table)
    print("\n" + text)
    if args.write:
        path = Path(__file__).with_name("arm_control.py")
        source = path.read_text(encoding="utf-8")
        block = f"# BEGIN WAYPOINTS (generated)\n{text}\n# END WAYPOINTS"
        new = re.sub(r"# BEGIN WAYPOINTS \(generated\)\n.*?# END WAYPOINTS", lambda _: block, source, flags=re.S)
        path.write_text(new, encoding="utf-8")
        print(f"\nwrote {path}")


if __name__ == "__main__":
    main()
