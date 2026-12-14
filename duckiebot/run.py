"""Run the Duckiebot simulation with a window or as a headless verification run."""

import argparse
import json
import math
import time
from pathlib import Path

from route import ROUTES


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("dribble", "dock", "load", "manual"), default="dribble",
                        help="load: PDF integrated mission (dock with an empty tray, SO-101 loads the fixed cube).")
    parser.add_argument("--route", choices=ROUTES, help="Select a built-in course (default: basic).")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--gui", action="store_true", help="Start paused with the interactive control panel.")
    parser.add_argument("--handoff", action="store_true", help="Kept for old commands. The SO-101 always loads in --mode load.")
    parser.add_argument("--arm-log", type=Path, help="Write the SO-101 joint command log (CSV, 10 Hz) to this file.")
    parser.add_argument("--no-ros", action="store_true", help="Run locally without ROS 2 I/O.")
    parser.add_argument("--start-y", type=float, default=0.0, help="Initial lateral offset in metres.")
    parser.add_argument("--start-yaw", type=float, default=0.0, help="Initial heading in degrees.")
    parser.add_argument("--gap", action="store_true", help="Remove a section of track for the line-loss trial.")
    parser.add_argument("--verify", action="store_true", help="Report a pass/fail result and exit.")
    parser.add_argument("--max-seconds", type=float, help="Override the course's verification time limit.")
    parser.add_argument("--scene", type=Path, help="Open a USD stage containing the Duckiebot prims.")
    parser.add_argument("--export", type=Path, help="Export an editable USD stage and exit.")
    args = parser.parse_args()
    if args.verify and args.mode == "manual":
        parser.error("--verify requires an automatic mode")
    if args.gui and (args.headless or args.verify or args.export):
        parser.error("--gui requires an interactive simulation")
    if args.handoff and args.mode != "load":
        parser.error("--handoff requires --mode load (the SO-101 loads the cube into the Duckiebot tray)")
    if args.mode == "manual" and args.no_ros:
        parser.error("manual mode requires ROS 2")
    if args.scene is not None:
        if not args.scene.is_file():
            parser.error(f"scene does not exist: {args.scene}")
        if args.export is not None or args.route is not None or args.start_y or args.start_yaw or args.gap:
            parser.error("--scene already provides the course and starting pose")
    if args.export is not None and (args.start_y or args.start_yaw or args.gap):
        parser.error("--export writes the course with its default starting pose and intact line")
    if not all(map(math.isfinite, (args.start_y, args.start_yaw))):
        parser.error("the starting pose must be finite")
    if args.max_seconds is not None and (not math.isfinite(args.max_seconds) or args.max_seconds <= 0):
        parser.error("the time limit must be finite and positive")
    return args


def verify_result(robot, box, follower, args, route, metrics, initial_box_x, handoff, box_at_arrival, parked_xy,
                  cube=None, led_color=None):
    position, orientation = robot.get_world_poses()
    x, y, _ = map(float, position.numpy()[0])
    qw, qx, qy, qz = map(float, orientation.numpy()[0])
    yaw = math.degrees(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    result = {
        "mode": args.mode,
        "route": route.name,
        "gap": args.gap,
        "start_y_m": args.start_y,
        "start_yaw_deg": args.start_yaw,
        "final_xy_m": [round(x, 4), round(y, 4)],
        "final_yaw_deg": round(yaw, 2),
        **metrics,
        "arrived": follower.docked,
    }
    track_error = metrics.get("max_track_y_error_m", 0.0)
    target_x = route.stop_x - 0.21
    passed = (follower.docked and abs(x - target_x) <= 0.08
              and abs(y) <= 0.05 and abs(yaw) <= 12.0 and track_error <= 0.10)
    if box is not None:
        box_pos, _ = box.get_world_poses()
        box_x, box_y, box_z = map(float, box_pos.numpy()[0])
        result["box_xyz_m"] = [round(box_x, 4), round(box_y, 4), round(box_z, 4)]
        arrival_x, arrival_y, arrival_z = box_at_arrival or (box_x, box_y, box_z)
        result["box_travel_m"] = round(arrival_x - initial_box_x, 4)
        passed = (passed and abs(arrival_x - (route.stop_x - 0.03)) <= 0.10
                  and abs(arrival_y) <= 0.13 and 0.015 <= arrival_z <= 0.055)
    if handoff is not None:
        from station_geometry import BOX_SIZE, DOCKED_CHASSIS_X, TRAY_INNER, TRAY_OFFSET_X, TRAY_TOP

        # 적재함 안 판정: 큐브 중심을 Duckiebot 차체 좌표로 바꿔 적재함 안쪽·윗면 높이와 비교 (평가용 실측)
        cube_x, cube_y, cube_z = map(float, cube.get_world_poses()[0].numpy()[0])
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        local_x = c * (cube_x - x) + s * (cube_y - y)
        local_y = -s * (cube_x - x) + c * (cube_y - y)
        inside = (abs(local_x - TRAY_OFFSET_X) < (TRAY_INNER[0] - BOX_SIZE) / 2
                  and abs(local_y) < (TRAY_INNER[1] - BOX_SIZE) / 2
                  and TRAY_TOP <= cube_z - BOX_SIZE / 2 + 0.003 and cube_z < TRAY_TOP + BOX_SIZE)
        result["cube_xyz_m"] = [round(cube_x, 4), round(cube_y, 4), round(cube_z, 4)]
        result["cube_in_tray_local_m"] = [round(local_x - TRAY_OFFSET_X, 4), round(local_y, 4)]
        result["docked_chassis_from_stop_m"] = [round(parked_xy[0] - route.stop_x, 4), round(parked_xy[1], 4)] if parked_xy else None
        result["docked_vs_waypoint_design_m"] = (round(parked_xy[0] - route.stop_x - DOCKED_CHASSIS_X, 4)
                                                 if parked_xy else None)
        result["handoff"] = handoff.status
        result["cube_in_tray"] = bool(inside)
        result["final_led"] = led_color
        drift = math.dist(parked_xy, (x, y)) if parked_xy is not None else None
        result["duckie_drift_after_arrival_m"] = round(drift, 4) if drift is not None else None
        passed = (passed and handoff.complete and inside and led_color == "blue"
                  and drift is not None and drift <= 0.02)
    if args.gap:
        passed = not follower.docked and 0.04 <= x <= 0.50 and follower.observation.line_error is None
    result["passed"] = bool(passed and metrics["camera_frames"] > 5)
    print(json.dumps(result), flush=True)
    return 0 if result["passed"] else 1


def run(app, args):
    panel = None
    if args.gui:
        from panel import SimulationPanel

        panel = SimulationPanel()
    try:
        while app.is_running():
            result = run_scene(app, args, panel)
            if isinstance(result, int):
                return result
            args = result
        return 0
    finally:
        if panel is not None:
            panel.close()


def run_scene(app, args, panel):
    import numpy as np
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.experimental.prims import Articulation, RigidPrim
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
    from pxr import Usd, UsdGeom

    from follower import Follower
    from scene import BOX, CAMERA, CHASSIS, LED, LED_COLORS, WHEEL_BASE, WHEEL_NAMES, WHEEL_RADIUS
    from scene import build_stage, color, export_scene
    from station_geometry import ARM_ROOT, CAMERA_RESOLUTION, CUBE, STATION_CAMERA

    dribble = args.mode in ("dribble", "manual")
    load = args.mode == "load"
    route = ROUTES[args.route or "basic"]
    if args.export is not None:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        export_scene(args.export, dribble, route, station=load)
        print(f"Exported {args.export.resolve()}", flush=True)
        return 0

    SimulationManager.switch_physics_engine("physx")
    usd_context = omni.usd.get_context()
    if args.scene is None:
        usd_context.new_stage()
    elif not usd_context.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f"Could not open {args.scene}")
    context = SimulationContext(physics_dt=1 / 60, rendering_dt=1 / 60, stage_units_in_meters=1.0)
    stage = usd_context.get_stage()
    known_route = True
    if args.scene is None:
        build_stage(stage, route=route, dribble=dribble, start_y=args.start_y, start_yaw=args.start_yaw, gap=args.gap,
                    station=load)
    else:
        for path in (CHASSIS, CAMERA, LED):
            if not stage.GetPrimAtPath(path).IsValid():
                raise RuntimeError(f"Scene is missing {path}")
        route_name = stage.GetPrimAtPath("/World").GetCustomDataByKey("duckiebotRoute")
        known_route = isinstance(route_name, str) and route_name in ROUTES
        if known_route:
            route = ROUTES[route_name]
    station_available = bool(stage.GetPrimAtPath(STATION_CAMERA)) and bool(stage.GetPrimAtPath(ARM_ROOT))
    handoff_enabled = load and station_available
    if load and not station_available:
        raise RuntimeError("--mode load requires a scene with the SO-101 loading station")
    max_seconds = args.max_seconds or (route.verification_seconds + (30 if handoff_enabled else 0))
    sensor = CameraSensor(RtxCamera(CAMERA), resolution=(240, 320), annotators=["rgb"])
    station_sensor = None
    # B-1 경로점 방식: 작업대 카메라는 패널 화면 표시용으로만 쓰고 팔 제어에는 쓰지 않는다.
    if panel is not None and stage.GetPrimAtPath(STATION_CAMERA):
        station_sensor = CameraSensor(RtxCamera(STATION_CAMERA), resolution=CAMERA_RESOLUTION, annotators=["rgb"])
    led = UsdGeom.Cube.Get(stage, LED)
    if not args.headless:
        eye, target = route.overview()
        set_camera_view(eye=list(eye), target=list(target))

    led_state = {"color": "red"}

    def set_led(name):
        color(led, LED_COLORS[name])
        led_state["color"] = name
        print(f"LED {name}", flush=True)

    def to_wheels(v, omega):
        half_track = omega * WHEEL_BASE / 2
        return (v - half_track) / WHEEL_RADIUS, (v + half_track) / WHEEL_RADIUS

    rclpy, node, so101_node = None, None, None
    if not args.no_ros:
        enable_extension("isaacsim.ros2.bridge")
        app.update()
        import rclpy
        from ros_io import DuckiebotNode

        rclpy.init(args=[])
        # /mission/loaded 는 SO-101 팔 제어 노드(so101_ros.py)가 발행하고 Duckiebot 노드는 구독만 한다.
        node = DuckiebotNode(args.mode == "manual", set_led, to_wheels, integrated_handoff=False)

    try:
        app.update()
        context.initialize_physics()
        context.play()
        robot = Articulation(CHASSIS)
        indices = [robot.dof_names.index(name) for name in WHEEL_NAMES]
        box = RigidPrim(BOX) if args.verify and dribble else None
        cube = RigidPrim(CUBE) if args.verify and handoff_enabled else None
        initial_box_x = float(box.get_world_poses()[0].numpy()[0, 0]) if box is not None else None
        box_at_arrival = None
        parked_xy = None
        handoff = arm = arm_dofs = None
        if station_available:
            from arm_control import ArmKinematics, Handoff, JOINTS

            arm = Articulation(ARM_ROOT)
            arm_dofs = [arm.dof_names.index(name) for name in JOINTS]
            if handoff_enabled:
                handoff = Handoff(log_path=args.arm_log)  # 고정 경로점 표 + 3차 보간 재생 (arm_control.py)
            if node is not None:
                from so101_ros import So101RosNode

                kinematics = ArmKinematics()
                so101_node = So101RosNode((*kinematics.lower, -0.174533), (*kinematics.upper, 1.74533),
                                          on_arrived=handoff.start if handoff is not None else None)
        arm_hold = None
        follower = Follower()
        wheels = (0.0, 0.0)
        signal_tick = None
        loaded_tick = None
        tick = image_count = 0
        max_error = max_red_row = max_track_error = 0.0
        manual = args.mode == "manual"
        print(f"Duckiebot running in {args.mode} mode on the {route.name} route", flush=True)
        single_step = False
        if panel is not None:
            context.pause()
            panel.clear_images()
            panel.show(f"{route.name} · paused", "Play or step to read the camera.")

        while app.is_running():
            started = time.monotonic()
            if panel is not None:
                while panel.actions:
                    action, value = panel.actions.popleft()
                    if action in ("route", "scene", "reset"):
                        selection = argparse.Namespace(**vars(args))
                        if action == "route":
                            selection.route, selection.scene = value, None
                            selection.start_y = selection.start_yaw = 0.0
                            selection.gap = False
                        elif action == "scene":
                            candidate = Path(value.strip().strip('"')).expanduser()
                            try:
                                opened = Usd.Stage.Open(str(candidate.resolve())) if candidate.is_file() else None
                            except Exception:
                                opened = None
                            if not opened or any(not opened.GetPrimAtPath(path) for path in (CHASSIS, CAMERA, LED)):
                                panel.show("Cannot load USD", "Pick a scene with a Duckiebot chassis, camera and LED.")
                                continue
                            selection.route, selection.scene = None, candidate
                            selection.start_y = selection.start_yaw = 0.0
                            selection.gap = False
                        panel.actions.clear()
                        return selection
                    if action == "pause":
                        single_step = False
                        context.pause()
                        panel.show(f"{route.name} · paused", f"{tick / 60:.1f} s · {panel.speed}×")
                    elif action in ("play", "step"):
                        single_step = action == "step"
                        if not context.is_playing():
                            context.play()
                if not context.is_playing():
                    app.update()
                    time.sleep(0.01)
                    continue
            elif not context.is_playing():
                break

            if node is not None:
                rclpy.spin_once(node, timeout_sec=0.0)
            if so101_node is not None:
                rclpy.spin_once(so101_node, timeout_sec=0.0)
            if manual:
                wheels = node.wheel_command()

            robot.set_dof_velocity_targets(wheels, dof_indices=indices)
            if arm is not None:
                measured = arm.get_dof_positions(dof_indices=arm_dofs).numpy()[0]
                if so101_node is not None:
                    so101_node.publish_state(measured)
                if so101_node is not None and so101_node.teleop:
                    # R4 원격조작: 내장 적재 제어는 멈추고 leader arm 명령만 적용
                    if arm_hold is None:
                        arm_hold = measured.copy()
                    command = so101_node.teleop_command()
                    if command is not None:
                        arm_hold = command
                    arm.set_dof_position_targets(arm_hold, dof_indices=arm_dofs)
                else:
                    if arm_hold is not None and handoff is not None:
                        handoff.resume_from(measured)  # 원격조작 뒤 현재 자세부터 현재 구간을 다시 보간
                    arm_hold = None
                    if handoff is not None:
                        arm.set_dof_position_targets(handoff.tick(measured), dof_indices=arm_dofs)
            read_camera = single_step or tick % 3 == 0
            context.step(render=read_camera or (not args.headless and panel is None))
            tick += 1

            if read_camera:
                if args.verify and known_route:
                    position, _ = robot.get_world_poses()
                    x, y, _ = map(float, position.numpy()[0])
                    max_track_error = max(max_track_error, abs(y - route.center_y(x)))
                data, _ = sensor.get_data("rgb")
                if data is None:
                    wheels = (0.0, 0.0)
                else:
                    frame = np.ascontiguousarray(data.numpy()[..., :3])
                    image_count += 1
                    if node is not None:
                        node.publish_camera(frame)
                    if not manual:
                        wheels = to_wheels(*follower.accept(frame))
                        error = follower.observation.line_error
                        if error is not None:
                            max_error = max(max_error, abs(error))
                        stop_row = follower.observation.stop_row
                        if stop_row is not None:
                            max_red_row = max(max_red_row, stop_row)
                    if panel is not None:
                        panel.upload(frame)
                        if follower.docked:
                            status = "Docked" if signal_tick is not None and tick >= signal_tick else "Parking"
                        else:
                            status = "Line tracking" if follower.observation.line_error is not None else "No line · stopped"
                        if manual:
                            status = "Manual driving"
                        arm_status = f" · SO-101: {handoff.status}" if handoff is not None else ""
                        panel.show(f"{route.name} · {status} · wheels {wheels[0]:.1f} / {wheels[1]:.1f}",
                                   f"{tick / 60:.1f} s · {panel.speed}×{arm_status}")
                if station_sensor is not None:
                    station_rgb, _ = station_sensor.get_data("rgb")
                    if station_rgb is not None:
                        panel.upload(station_rgb.numpy(), station=True)

            if follower.docked and signal_tick is None:
                signal_tick = tick + 18  # 정지 후 0.3 s 기다렸다가 도착 신호 (빈 적재함이라 후진하지 않음)
            if tick == signal_tick:
                set_led("green")
                if node is not None:
                    node.publish_arrival()
                if box is not None:
                    box_at_arrival = tuple(map(float, box.get_world_poses()[0].numpy()[0]))
                if box is not None or cube is not None:
                    parked_xy = tuple(map(float, robot.get_world_poses()[0].numpy()[0, :2]))
                if handoff is not None and so101_node is None:
                    handoff.start()  # --no-ros: 토픽이 없으므로 직접 시작. ROS 2 에서는 /mission/arrived 수신으로 시작
                print("Docked at red stop line", flush=True)
            if handoff is not None and handoff.complete and loaded_tick is None:
                loaded_tick = tick
                if so101_node is not None:
                    so101_node.publish_loaded()  # Duckiebot 노드가 구독해서 LED blue
                else:
                    set_led("blue")
                print("SO-101 waypoints finished -> /mission/loaded", flush=True)

            terminal_tick = signal_tick if handoff is None else loaded_tick
            failed = handoff is not None and handoff.phase == "failed"
            if args.verify and (failed or tick >= max_seconds * 60 or (terminal_tick is not None and tick >= terminal_tick + 30)):
                metrics = {
                    "camera_frames": image_count,
                    "duration_sim_s": round(tick / 60, 3),
                    "max_abs_camera_line_error": round(max_error, 3),
                    "max_camera_stop_row": round(max_red_row, 3),
                }
                if known_route:
                    metrics["max_track_y_error_m"] = round(max_track_error, 4)
                return verify_result(robot, box, follower, args, route, metrics, initial_box_x, handoff, box_at_arrival,
                                     parked_xy, cube=cube, led_color=led_state["color"])
            if panel is not None:
                if single_step:
                    context.pause()
                    single_step = False
                    panel.show(f"{route.name} · paused", f"Step {tick} · {tick / 60:.2f} s · {panel.speed}×")
                time.sleep(max(0.0, 1 / (60 * panel.speed) - (time.monotonic() - started)))

        return 1 if args.verify else 0
    finally:
        context.stop()
        del sensor, station_sensor
        SimulationContext.clear_instance()
        if handoff is not None:
            handoff.close()
        if so101_node is not None:
            so101_node.destroy_node()
        if node is not None:
            node.destroy_node()
        if rclpy is not None and rclpy.ok():
            rclpy.shutdown()


def main():
    args = parse_args()
    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": args.headless or args.export is not None,
        "renderer": "RaytracedLighting",
        "disable_viewport_updates": args.headless or args.export is not None,
        "extra_args": ["--/exts/isaacsim.physics.newton/auto_switch_on_startup=false"],
    })
    result = 1
    try:
        result = run(app, args)
    except KeyboardInterrupt:
        result = 130
    except Exception:
        # Kit's fast shutdown terminates the process. Print the error first.
        import traceback

        traceback.print_exc()
    finally:
        app.close(exit_code=result)
    return result


if __name__ == "__main__":
    raise SystemExit(main())
