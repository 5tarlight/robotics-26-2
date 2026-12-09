"""Run the Duckiebot simulation with a window or as a headless verification run."""

import argparse
import json
import math
from pathlib import Path

from route import ROUTES


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("dribble", "dock", "manual"), default="dribble")
    parser.add_argument("--route", choices=ROUTES, help="Select a built-in course (default: basic).")
    parser.add_argument("--headless", action="store_true")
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


def verify_result(robot, box, follower, args, route, metrics, initial_box_x):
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
    passed = (follower.docked and abs(x - (route.stop_x - 0.21)) <= 0.08
              and abs(y) <= 0.05 and abs(yaw) <= 12.0 and track_error <= 0.10)
    if box is not None:
        box_pos, _ = box.get_world_poses()
        box_x, box_y, box_z = map(float, box_pos.numpy()[0])
        result["box_xyz_m"] = [round(box_x, 4), round(box_y, 4), round(box_z, 4)]
        result["box_travel_m"] = round(box_x - initial_box_x, 4)
        passed = (passed and abs(box_x - (route.stop_x - 0.03)) <= 0.10
                  and abs(box_y) <= 0.13 and 0.026 <= box_z <= 0.055)
    if args.gap:
        passed = not follower.docked and 0.04 <= x <= 0.50 and follower.observation.line_error is None
    result["passed"] = bool(passed and metrics["camera_frames"] > 5)
    print(json.dumps(result), flush=True)
    return 0 if result["passed"] else 1


def run(app, args):
    import numpy as np
    import omni.usd
    from isaacsim.core.api import SimulationContext
    from isaacsim.core.experimental.prims import Articulation, RigidPrim
    from isaacsim.core.simulation_manager import SimulationManager
    from isaacsim.core.utils.extensions import enable_extension
    from isaacsim.core.utils.viewports import set_camera_view
    from isaacsim.sensors.experimental.rtx import CameraSensor, RtxCamera
    from pxr import UsdGeom

    from follower import Follower
    from scene import BOX, CAMERA, CHASSIS, LED, LED_COLORS, WHEEL_BASE, WHEEL_NAMES, WHEEL_RADIUS
    from scene import build_stage, color, export_scene

    dribble = args.mode != "dock"
    route = ROUTES[args.route or "basic"]
    if args.export is not None:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        export_scene(args.export, dribble, route)
        print(f"Exported {args.export.resolve()}", flush=True)
        return 0

    SimulationManager.switch_physics_engine("physx")
    usd_context = omni.usd.get_context()
    if args.scene is not None and not usd_context.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f"Could not open {args.scene}")
    context = SimulationContext(physics_dt=1 / 60, rendering_dt=1 / 60, stage_units_in_meters=1.0)
    stage = usd_context.get_stage()
    known_route = True
    if args.scene is None:
        build_stage(stage, route=route, dribble=dribble, start_y=args.start_y, start_yaw=args.start_yaw, gap=args.gap)
    else:
        for path in (CHASSIS, CAMERA, LED):
            if not stage.GetPrimAtPath(path).IsValid():
                raise RuntimeError(f"Scene is missing {path}")
        route_name = stage.GetPrimAtPath("/World").GetCustomDataByKey("duckiebotRoute")
        known_route = isinstance(route_name, str) and route_name in ROUTES
        if known_route:
            route = ROUTES[route_name]
    max_seconds = args.max_seconds or route.verification_seconds
    sensor = CameraSensor(RtxCamera(CAMERA), resolution=(240, 320), annotators=["rgb"])
    led = UsdGeom.Cube.Get(stage, LED)
    if not args.headless:
        eye, target = route.overview()
        set_camera_view(eye=list(eye), target=list(target))

    def set_led(name):
        color(led, LED_COLORS[name])
        print(f"LED {name}", flush=True)

    def to_wheels(v, omega):
        half_track = omega * WHEEL_BASE / 2
        return (v - half_track) / WHEEL_RADIUS, (v + half_track) / WHEEL_RADIUS

    rclpy, node = None, None
    if not args.no_ros:
        enable_extension("isaacsim.ros2.bridge")
        app.update()
        import rclpy
        from ros_io import DuckiebotNode

        rclpy.init(args=[])
        node = DuckiebotNode(args.mode == "manual", set_led, to_wheels)

    try:
        app.update()
        context.initialize_physics()
        context.play()
        robot = Articulation(CHASSIS)
        indices = [robot.dof_names.index(name) for name in WHEEL_NAMES]
        box = RigidPrim(BOX) if args.verify and dribble else None
        initial_box_x = float(box.get_world_poses()[0].numpy()[0, 0]) if box is not None else None
        follower = Follower()
        wheels = (0.0, 0.0)
        signal_tick = None
        tick = image_count = 0
        max_error = max_red_row = max_track_error = 0.0
        manual = args.mode == "manual"
        print(f"Duckiebot running in {args.mode} mode on the {route.name} route", flush=True)

        while app.is_running() and context.is_playing():
            if node is not None:
                rclpy.spin_once(node, timeout_sec=0.0)
            if manual:
                wheels = node.wheel_command()

            robot.set_dof_velocity_targets(wheels, dof_indices=indices)
            read_camera = tick % 3 == 0
            context.step(render=read_camera or not args.headless)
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

            if follower.docked and signal_tick is None:
                signal_tick = tick + 18
            if tick == signal_tick:
                set_led("green")
                if node is not None:
                    node.publish_arrival()
                print("Docked at red stop line", flush=True)

            if args.verify and (tick >= max_seconds * 60 or (signal_tick is not None and tick >= signal_tick + 30)):
                metrics = {
                    "camera_frames": image_count,
                    "duration_sim_s": round(tick / 60, 3),
                    "max_abs_camera_line_error": round(max_error, 3),
                    "max_camera_stop_row": round(max_red_row, 3),
                }
                if known_route:
                    metrics["max_track_y_error_m"] = round(max_track_error, 4)
                return verify_result(robot, box, follower, args, route, metrics, initial_box_x)

        return 1 if args.verify else 0
    finally:
        context.stop()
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
