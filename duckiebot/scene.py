"""Author the self-contained Duckiebot demonstration stage in metres (Z up)."""

import os
from pathlib import Path

from pxr import Gf, PhysxSchema, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade

from route import ROUTES
from station_geometry import (
    ARM, ARM_BASE_FROM_STOP, BIN, BIN_FLOOR_TOP, BIN_FROM_STOP, BIN_INTERIOR, BIN_RIM,
    BOX_SIZE, CAMERA_APERTURE, CAMERA_FOCAL, CAMERA_FROM_STOP, STATION_CAMERA,
)


ROBOT = "/World/Duckiebot"
CHASSIS = f"{ROBOT}/Chassis"
CAMERA = f"{CHASSIS}/FrontCamera"
LED = f"{CHASSIS}/LED"
BOX = "/World/DeliveryBox"
WHEEL_NAMES = ("LeftWheelJoint", "RightWheelJoint")
WHEEL_RADIUS = 0.034
WHEEL_BASE = 0.154
ARM_ASSET = Path(__file__).resolve().parents[1] / "assets" / "so101" / "so101.usdc"
LED_COLORS = {"red": (1.0, 0.025, 0.01), "green": (0.025, 1.0, 0.04), "blue": (0.02, 0.15, 1.0)}


def color(geometry, rgb):
    geometry.CreateDisplayColorAttr().Set([Gf.Vec3f(*rgb)])


def material(stage, name, friction):
    shader = UsdShade.Material.Define(stage, f"/World/Materials/{name}")
    physics = UsdPhysics.MaterialAPI.Apply(shader.GetPrim())
    physics.CreateStaticFrictionAttr(friction)
    physics.CreateDynamicFrictionAttr(friction)
    physics.CreateRestitutionAttr(0.0)
    PhysxSchema.PhysxMaterialAPI.Apply(shader.GetPrim()).CreateFrictionCombineModeAttr("min")
    return shader


def collider(geometry, surface):
    UsdPhysics.CollisionAPI.Apply(geometry.GetPrim())
    binding = UsdShade.MaterialBindingAPI.Apply(geometry.GetPrim())
    binding.Bind(surface, materialPurpose="physics")


def block(stage, path, position, dimensions, rgb, surface=None):
    geometry = UsdGeom.Cube.Define(stage, path)
    geometry.CreateSizeAttr(1.0)
    geometry.AddTranslateOp().Set(Gf.Vec3d(*position))
    geometry.AddScaleOp().Set(Gf.Vec3f(*dimensions))
    color(geometry, rgb)
    if surface is not None:
        collider(geometry, surface)
    return geometry


def body(stage, path, position, mass):
    root = UsdGeom.Xform.Define(stage, path)
    root.AddTranslateOp().Set(Gf.Vec3d(*position))
    UsdPhysics.RigidBodyAPI.Apply(root.GetPrim())
    UsdPhysics.MassAPI.Apply(root.GetPrim()).CreateMassAttr(mass)
    return root.GetPrim()


def camera(stage, path, eye, target):
    lens = UsdGeom.Camera.Define(stage, path)
    view = Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1))
    lens.AddTransformOp().Set(view.GetInverse())
    lens.CreateFocalLengthAttr(0.018)
    lens.CreateHorizontalApertureAttr(0.028)
    lens.CreateVerticalApertureAttr(0.021)
    lens.CreateClippingRangeAttr(Gf.Vec2f(0.02, 30.0))


def make_robot(stage, start_y, start_yaw, dribble, grip, skid, box_surface):
    mount = UsdGeom.Xform.Define(stage, ROBOT)
    mount.AddTranslateOp().Set(Gf.Vec3d(0, start_y, 0))
    mount.AddRotateZOp().Set(start_yaw)
    chassis = body(stage, CHASSIS, (0, 0, WHEEL_RADIUS), 0.73)
    UsdPhysics.ArticulationRootAPI.Apply(chassis)
    yellow = (0.98, 0.64, 0.035)
    dark = (0.055, 0.060, 0.074)
    block(stage, f"{CHASSIS}/Shell", (0, 0, 0.029), (0.218, 0.125, 0.060), yellow, grip)
    block(stage, f"{CHASSIS}/Bumper", (0.124, 0, -0.023), (0.025, 0.135, 0.015), dark, box_surface)
    block(stage, f"{CHASSIS}/Tray", (-0.022, 0, 0.067), (0.137, 0.113, 0.016), dark, grip)
    for side, sign in (("Left", 1), ("Right", -1)):
        block(stage, f"{CHASSIS}/{side}TrayLip", (-0.022, sign * 0.053, 0.082), (0.137, 0.008, 0.026), yellow, grip)
        if dribble:
            block(stage, f"{CHASSIS}/{side}Guide", (0.180, sign * 0.043, -0.024),
                  (0.100, 0.008, 0.014), yellow, box_surface)
        y = sign * WHEEL_BASE / 2
        wheel_path = f"{ROBOT}/{side}Wheel"
        wheel = body(stage, wheel_path, (0, y, WHEEL_RADIUS), 0.06)
        tyre = UsdGeom.Cylinder.Define(stage, f"{wheel_path}/Tyre")
        tyre.CreateAxisAttr("Y")
        tyre.CreateRadiusAttr(WHEEL_RADIUS)
        tyre.CreateHeightAttr(0.019)
        color(tyre, dark)
        collider(tyre, grip)
        hub = UsdGeom.Cylinder.Define(stage, f"{wheel_path}/Hub")
        hub.CreateAxisAttr("Y")
        hub.CreateRadiusAttr(0.016)
        hub.CreateHeightAttr(0.020)
        color(hub, (0.72, 0.75, 0.80))
        joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/{side}WheelJoint")
        joint.CreateAxisAttr("Y")
        joint.CreateBody0Rel().SetTargets([chassis.GetPath()])
        joint.CreateBody1Rel().SetTargets([wheel.GetPath()])
        joint.CreateLocalPos0Attr(Gf.Vec3f(0, y, 0))
        joint.CreateCollisionEnabledAttr(False)
        drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
        drive.CreateDampingAttr(0.08)
        drive.CreateMaxForceAttr(0.70)
        drive.CreateTargetVelocityAttr(0.0)

    # Two low-friction rounded supports prevent pitch while leaving the wheels loaded.
    for label, x in (("Front", 0.080), ("Rear", -0.086)):
        sphere = UsdGeom.Sphere.Define(stage, f"{CHASSIS}/{label}Skid")
        sphere.CreateRadiusAttr(0.010)
        sphere.AddTranslateOp().Set(Gf.Vec3d(x, 0, 0.011 - WHEEL_RADIUS))
        color(sphere, dark)
        collider(sphere, skid)

    block(stage, f"{CHASSIS}/CameraMast", (0.091, 0, 0.104), (0.014, 0.014, 0.092), dark)
    block(stage, f"{CHASSIS}/CameraCase", (0.100, 0, 0.153), (0.024, 0.040, 0.022), dark)
    block(stage, LED, (-0.092, 0, 0.078), (0.018, 0.030, 0.022), LED_COLORS["red"])
    camera(stage, CAMERA, (0.111, 0, 0.166), (0.295, 0, -0.030))


def paint_track(stage, route, gap):
    track = UsdGeom.Mesh.Define(stage, "/World/BlackLine")
    xs = [index * 0.02 for index in range(-30, round((route.stop_x + 0.08) / 0.02) + 1)]
    points = [Gf.Vec3f(x, route.center_y(x) + side * 0.016, 0.001) for x in xs for side in (-1, 1)]
    faces = []
    for index, x in enumerate(xs[:-1]):
        if not gap or x < 0.38 or x >= 0.83:
            first = 2 * index
            faces.extend((first, first + 2, first + 3, first + 1))
    track.CreatePointsAttr(points)
    track.CreateFaceVertexCountsAttr([4] * (len(faces) // 4))
    track.CreateFaceVertexIndicesAttr(faces)
    track.CreateSubdivisionSchemeAttr("none")
    color(track, (0.009, 0.009, 0.009))
    block(stage, "/World/RedStopLine", (route.stop_x, 0, 0.0022), (0.055, 0.54, 0.001), (0.92, 0.012, 0.017))


def make_handoff_station(stage, stop_x, surface):
    dx, dy, dz = ARM_BASE_FROM_STOP
    mount = UsdGeom.Xform.Define(stage, ARM)
    mount.AddTranslateOp().Set(Gf.Vec3d(stop_x + dx, dy, dz))
    mount.AddRotateZOp().Set(-90.0)
    if not ARM_ASSET.is_file():
        raise FileNotFoundError(ARM_ASSET)
    mount.GetPrim().GetReferences().AddReference(ARM_ASSET.as_posix())

    bx, by, _ = BIN_FROM_STOP
    width, length = BIN_INTERIOR
    wall = 0.008
    white = (0.93, 0.93, 0.93)
    x = stop_x + bx
    block(stage, f"{BIN}/Bottom", (x, by, BIN_FLOOR_TOP / 2),
          (width + 2 * wall, length + 2 * wall, BIN_FLOOR_TOP), white, surface)
    for name, sign in (("Near", -1), ("Far", 1)):
        block(stage, f"{BIN}/{name}X", (x + sign * (width + wall) / 2, by, BIN_RIM / 2),
              (wall, length + 2 * wall, BIN_RIM), white, surface)
        block(stage, f"{BIN}/{name}Y", (x, by + sign * (length + wall) / 2, BIN_RIM / 2),
              (width, wall, BIN_RIM), white, surface)

    cx, cy, height = CAMERA_FROM_STOP
    lens = UsdGeom.Camera.Define(stage, STATION_CAMERA)
    lens.AddTranslateOp().Set(Gf.Vec3d(stop_x + cx, cy, height))
    lens.CreateFocalLengthAttr(CAMERA_FOCAL)
    lens.CreateHorizontalApertureAttr(CAMERA_APERTURE)
    lens.CreateClippingRangeAttr(Gf.Vec2f(0.02, 4.0))


def build_stage(stage, *, route=ROUTES["basic"], dribble=True, start_y=0.0, start_yaw=0.0, gap=False):
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    world = UsdGeom.Xform.Define(stage, "/World").GetPrim()
    world.SetCustomDataByKey("duckiebotRoute", route.name)
    stage.SetDefaultPrim(world)
    stage.SetTimeCodesPerSecond(60)
    scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
    scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    scene.CreateGravityMagnitudeAttr(9.81)
    physx = PhysxSchema.PhysxSceneAPI.Apply(scene.GetPrim())
    physx.CreateEnableGPUDynamicsAttr(False)
    physx.CreateTimeStepsPerSecondAttr(60)

    floor = material(stage, "Floor", 0.90)
    grip = material(stage, "Rubber", 0.93)
    skid = material(stage, "Skid", 0.015)
    box_surface = material(stage, "Box", 0.22)
    floor_size = (5.5, 3.6, 0.08)
    floor_color = (0.71, 0.73, 0.76)
    block(stage, "/World/Floor", (1.20, 0, -0.04), floor_size, floor_color, floor)
    if route.stop_x + 0.5 > 1.20 + floor_size[0] / 2:
        # Keep the original collider dimensions so the wheel contacts remain stable.
        block(stage, "/World/FloorExtension", (1.20 + floor_size[0], 0, -0.04), floor_size, floor_color, floor)
    paint_track(stage, route, gap)
    make_robot(stage, start_y, start_yaw, dribble, grip, skid, box_surface)

    # The blue marks show the handoff area without introducing contact surfaces.
    for side, sign in (("Left", 1), ("Right", -1)):
        block(stage, f"/World/{side}HandoffMark", (route.stop_x - 0.02, sign * 0.176, 0.002),
              (0.23, 0.020, 0.001), (0.035, 0.40, 0.65))
    if dribble:
        body(stage, BOX, (0.222, 0.0, BOX_SIZE / 2 + 0.001), 0.038)
        block(stage, f"{BOX}/Crate", (0, 0, 0), (BOX_SIZE,) * 3, (0.91, 0.012, 0.026), box_surface)
        make_handoff_station(stage, route.stop_x, floor)

    UsdLux.DomeLight.Define(stage, "/World/AmbientLight").CreateIntensityAttr(450)
    sun = UsdLux.DistantLight.Define(stage, "/World/KeyLight")
    sun.CreateIntensityAttr(1400)
    sun.CreateAngleAttr(10)
    sun.AddRotateXYZOp().Set(Gf.Vec3f(12, -18, 0))
    camera(stage, "/World/Overview", *route.overview())


def export_scene(path, dribble, route):
    stage = Usd.Stage.Open(Sdf.Layer.CreateAnonymous("duckiebot.usda"))
    build_stage(stage, route=route, dribble=dribble)
    if dribble:
        arm = stage.GetPrimAtPath(ARM)
        try:
            reference = Path(os.path.relpath(ARM_ASSET, path.resolve().parent)).as_posix()
        except ValueError:  # Windows volumes can have different drive letters.
            reference = ARM_ASSET.as_posix()
        arm.GetReferences().ClearReferences()
        arm.GetReferences().AddReference(reference)
    if not stage.GetRootLayer().Export(str(path)):
        raise RuntimeError(f"Could not export {path}")
