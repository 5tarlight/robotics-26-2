"""Run the Duckiebot simulation with a window or as a headless verification run."""

import argparse
import json
import math
from pathlib import Path


def parse_args():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mode", choices=("dribble", "dock", "manual"), default="dribble")
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--no-ros", action="store_true", help="Run locally without ROS 2 I/O.")
    parser.add_argument("--start-y", type=float, default=0.0, help="Initial lateral offset in metres.")
    parser.add_argument("--start-yaw", type=float, default=0.0, help="Initial heading in degrees.")
    parser.add_argument("--gap", action="store_true", help="Remove a section of track for the line-loss trial.")
    parser.add_argument("--verify", action="store_true", help="Report a pass/fail result and exit.")
    parser.add_argument("--max-seconds", type=float, default=22.0, help="Verification limit in simulation seconds.")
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
        if args.export is not None or args.start_y or args.start_yaw or args.gap:
            parser.error("--scene already provides the course and starting pose")
    if args.export is not None and (args.start_y or args.start_yaw or args.gap):
        parser.error("--export writes the default course and starting pose")
    if not all(map(math.isfinite, (args.start_y, args.start_yaw, args.max_seconds))) or args.max_seconds <= 0:
        parser.error("start pose and time limit must be finite, with a positive time limit")
    return args


def verify_result(robot, box, follower, args, frames, line_error_max, red_row_max, initial_box_x):
    position, orientation = robot.get_world_poses()
    x, y, _ = map(float, position.numpy()[0])
    qw, qx, qy, qz = map(float, orientation.numpy()[0])
    yaw = math.degrees(math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz)))
    result = {
        "mode": args.mode,
        "gap": args.gap,
        "start_y_m": args.start_y,
        "start_yaw_deg": args.start_yaw,
        "final_xy_m": [round(x, 4), round(y, 4)],
        "final_yaw_deg": round(yaw, 2),
        "max_abs_camera_line_error": round(line_error_max, 3),
        "max_camera_stop_row": round(red_row_max, 3),
        "camera_frames": frames,
        "arrived": follower.docked,
    }
    passed = follower.docked and abs(x - 2.29) <= 0.08 and abs(y) <= 0.05 and abs(yaw) <= 12.0
    if box is not None:
        box_pos, _ = box.get_world_poses()
        box_x, box_y, box_z = map(float, box_pos.numpy()[0])
        result["box_xyz_m"] = [round(box_x, 4), round(box_y, 4), round(box_z, 4)]
        result["box_travel_m"] = round(box_x - initial_box_x, 4)
        passed = passed and abs(box_x - 2.47) <= 0.10 and abs(box_y) <= 0.13 and 0.026 <= box_z <= 0.055
    if args.gap:
        passed = not follower.docked and 0.04 <= x <= 0.50 and follower.observation.line_error is None
    result["passed"] = bool(passed and frames > 5)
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
    if args.export is not None:
        args.export.parent.mkdir(parents=True, exist_ok=True)
        export_scene(args.export, dribble)
        print(f"Exported {args.export.resolve()}", flush=True)
        return 0

    SimulationManager.switch_physics_engine("physx")
    usd_context = omni.usd.get_context()
    if args.scene is not None and not usd_context.open_stage(str(args.scene.resolve())):
        raise RuntimeError(f"Could not open {args.scene}")
    context = SimulationContext(physics_dt=1 / 60, rendering_dt=1 / 60, stage_units_in_meters=1.0)
    stage = usd_context.get_stage()
    if args.scene is None:
        build_stage(stage, dribble=dribble, start_y=args.start_y, start_yaw=args.start_yaw, gap=args.gap)
    else:
        for path in (CHASSIS, CAMERA, LED):
            if not stage.GetPrimAtPath(path).IsValid():
                raise RuntimeError(f"Scene is missing {path}")
    sensor = CameraSensor(RtxCamera(CAMERA), resolution=(240, 320), annotators=["rgb"])
    led = UsdGeom.Cube.Get(stage, LED)
    if not args.headless:
        set_camera_view(eye=[2.7, -2.4, 2.6], target=[1.2, 0.0, 0.0])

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
        max_error = max_red_row = 0.0
        manual = args.mode == "manual"
        print(f"Duckiebot running in {args.mode} mode", flush=True)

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

            if args.verify and (tick >= args.max_seconds * 60 or (signal_tick is not None and tick >= signal_tick + 30)):
                return verify_result(robot, box, follower, args, image_count, max_error, max_red_row, initial_box_x)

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
