"""UET AMR in Isaac Sim 6.x: physics, sensors, and a stand-in for the ESP32 and the controllers.

With `sim:=true` the robot stack skips ros2_control and runs only the EKF and robot_state_publisher;
this script plays the part of the board and diff_drive_controller on the same topics.

Run:  scripts/sim/isaac.sh [--gui] [--obstacle] [--debug] [--steps N]

ROS 2 interface (Isaac Sim's bridge, FastDDS):
    subscribes  /diff_drive_controller/cmd_vel (geometry_msgs/TwistStamped)
    publishes   /diff_drive_controller/odom, /joint_states, /scan, /clock
Like diff_drive_controller, it limits the command and stops when commands stop arriving.
The EKF owns odom -> base_link, so no TF is published here.
Sim odometry is exact: it has no wheel slip, and there is no IMU.
The room is room.yaml; robot geometry and limits come from the repo's own config (mounted at /repo).
"""
import argparse
import math
import time

parser = argparse.ArgumentParser()
parser.add_argument("--gui", action="store_true", help="open the window (default: headless)")
parser.add_argument("--obstacle", action="store_true", help="add the crate that is not on the map")
parser.add_argument("--debug", action="store_true", help="print the robot pose twice a second")
parser.add_argument("--steps", type=int, default=0, help="stop after N updates (0 = run forever)")
args, _ = parser.parse_known_args()

from isaacsim import SimulationApp  # noqa: E402

simulation_app = SimulationApp({"headless": not args.gui})

import omni.graph.core as og  # noqa: E402
import omni.timeline  # noqa: E402
import omni.usd  # noqa: E402
from isaacsim.core.utils.extensions import enable_extension  # noqa: E402
from pxr import Gf, PhysxSchema, Sdf, UsdGeom, UsdLux, UsdPhysics  # noqa: E402

for ext in (
    "isaacsim.ros2.bridge",
    "isaacsim.ros2.nodes",
    "isaacsim.core.nodes",
    "omni.graph.action",
    "isaacsim.sensors.experimental.rtx",
):
    enable_extension(ext)
simulation_app.update()

import yaml  # noqa: E402
from isaacsim.sensors.experimental.rtx import Lidar, LidarSensor  # noqa: E402

with open("/repo/common/config.yaml") as f:
    _config = yaml.safe_load(f)
WHEEL_RADIUS = float(_config["wheel_radius"])
WHEEL_SEPARATION = float(_config["wheel_separation"])
with open("/repo/ros2/src/uet_amr_base/config/controllers.yaml") as f:
    _controller = yaml.safe_load(f)["diff_drive_controller"]["ros__parameters"]
MAX_LINEAR = float(_controller["linear.x.max_velocity"])
MAX_ANGULAR = float(_controller["angular.z.max_velocity"])
CMD_TIMEOUT = float(_controller["cmd_vel_timeout"])
with open("/repo/scripts/sim/room.yaml") as f:
    ROOM = yaml.safe_load(f)
BODY_SIZE = (0.58, 0.4, 0.2)
CASTER_X = 0.25
CASTER_RADIUS = 0.04
CASTER_CLEARANCE = 0.002  # m above the floor, so the two wheels carry the weight
BODY_MASS, WHEEL_MASS, CASTER_MASS = 20.0, 2.0, 0.3  # kg (placeholders)

ROBOT = "/World/uet_amr"
BASE = f"{ROBOT}/base_link"

omni.usd.get_context().new_stage()
stage = omni.usd.get_context().get_stage()
UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
UsdGeom.SetStageMetersPerUnit(stage, 1.0)
UsdGeom.Xform.Define(stage, "/World")


def material(path, static, dynamic, combine):
    prim = stage.DefinePrim(path, "Material")
    PhysxSchema.PhysxMaterialAPI.Apply(prim).CreateFrictionCombineModeAttr(combine)
    mat = UsdPhysics.MaterialAPI.Apply(prim)
    mat.CreateStaticFrictionAttr(static)
    mat.CreateDynamicFrictionAttr(dynamic)
    mat.CreateRestitutionAttr(0.0)
    return path


def bind_material(prim, path):
    from pxr import UsdShade

    UsdShade.MaterialBindingAPI.Apply(prim).Bind(
        UsdShade.Material(stage.GetPrimAtPath(path)),
        UsdShade.Tokens.weakerThanDescendants, "physics",
    )


GRIP = material("/World/Materials/grip", 1.2, 1.0, "max")
SLIDE = material("/World/Materials/slide", 0.0, 0.0, "min")
FLOOR = material("/World/Materials/floor", 0.8, 0.7, "average")

scene = UsdPhysics.Scene.Define(stage, "/World/PhysicsScene")
scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
scene.CreateGravityMagnitudeAttr(9.81)
UsdLux.DomeLight.Define(stage, "/World/Light").CreateIntensityAttr(1000.0)

floor = UsdGeom.Cube.Define(stage, "/World/Floor")
floor.CreateSizeAttr(1.0)
floor.AddTranslateOp().Set(Gf.Vec3d(0, 0, -0.05))
floor.AddScaleOp().Set(Gf.Vec3d(40, 40, 0.1))
UsdPhysics.CollisionAPI.Apply(floor.GetPrim())
bind_material(floor.GetPrim(), FLOOR)

UsdGeom.Xform.Define(stage, ROBOT)
base = UsdGeom.Xform.Define(stage, BASE)  # on the ground, like base_link in the URDF
UsdPhysics.RigidBodyAPI.Apply(base.GetPrim())
UsdPhysics.ArticulationRootAPI.Apply(base.GetPrim())
art = PhysxSchema.PhysxArticulationAPI.Apply(base.GetPrim())
art.CreateEnabledSelfCollisionsAttr(False)
art.CreateSolverPositionIterationCountAttr(32)
art.CreateSolverVelocityIterationCountAttr(8)

body = UsdGeom.Cube.Define(stage, f"{BASE}/body")
body.CreateSizeAttr(1.0)
body.AddTranslateOp().Set(Gf.Vec3d(0, 0, WHEEL_RADIUS + BODY_SIZE[2] / 2))
body.AddScaleOp().Set(Gf.Vec3d(*BODY_SIZE))
UsdPhysics.CollisionAPI.Apply(body.GetPrim())
UsdPhysics.MassAPI.Apply(body.GetPrim()).CreateMassAttr(BODY_MASS)
bind_material(body.GetPrim(), SLIDE)

for name, x in (("caster_front", CASTER_X), ("caster_rear", -CASTER_X)):
    caster = UsdGeom.Sphere.Define(stage, f"{BASE}/{name}")
    caster.CreateRadiusAttr(CASTER_RADIUS)
    caster.AddTranslateOp().Set(Gf.Vec3d(x, 0, CASTER_RADIUS + CASTER_CLEARANCE))
    UsdPhysics.CollisionAPI.Apply(caster.GetPrim())
    UsdPhysics.MassAPI.Apply(caster.GetPrim()).CreateMassAttr(CASTER_MASS)
    bind_material(caster.GetPrim(), SLIDE)


def add_wheel(name, side):
    path = f"{ROBOT}/{name}_link"
    wheel = UsdGeom.Xform.Define(stage, path)
    wheel.AddTranslateOp().Set(Gf.Vec3d(0, side * WHEEL_SEPARATION / 2, WHEEL_RADIUS))
    UsdPhysics.RigidBodyAPI.Apply(wheel.GetPrim())
    UsdPhysics.MassAPI.Apply(wheel.GetPrim()).CreateMassAttr(WHEEL_MASS)
    # A sphere, not a cylinder: PhysX approximates cylinders with facets, and the robot then drives
    # at half speed and wanders. The contact point is the same, but it reaches 6 cm further sideways
    # than the real tyre, so gaps are a little tighter than in life.
    tyre = UsdGeom.Sphere.Define(stage, f"{path}/tyre")
    tyre.CreateRadiusAttr(WHEEL_RADIUS)
    UsdPhysics.CollisionAPI.Apply(tyre.GetPrim())
    bind_material(tyre.GetPrim(), GRIP)

    joint = UsdPhysics.RevoluteJoint.Define(stage, f"{ROBOT}/{name}_joint")
    joint.CreateBody0Rel().SetTargets([Sdf.Path(BASE)])
    joint.CreateBody1Rel().SetTargets([Sdf.Path(path)])
    joint.CreateLocalPos0Attr(Gf.Vec3f(0, side * WHEEL_SEPARATION / 2, WHEEL_RADIUS))
    joint.CreateLocalPos1Attr(Gf.Vec3f(0, 0, 0))
    joint.CreateLocalRot0Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateLocalRot1Attr(Gf.Quatf(1, 0, 0, 0))
    joint.CreateAxisAttr("Y")
    drive = UsdPhysics.DriveAPI.Apply(joint.GetPrim(), "angular")
    drive.CreateTypeAttr("force")
    drive.CreateStiffnessAttr(0.0)
    drive.CreateDampingAttr(0.3)
    drive.CreateMaxForceAttr(8.0)  # N*m, low enough that a step command does not slip
    drive.CreateTargetVelocityAttr(0.0)


add_wheel("left_wheel", +1)
add_wheel("right_wheel", -1)


# The room, from room.yaml.
def add_box(name, x, y, sx, sy, height=1.0):
    box = UsdGeom.Cube.Define(stage, f"/World/Room/{name}")
    box.CreateSizeAttr(1.0)
    box.AddTranslateOp().Set(Gf.Vec3d(x, y, height / 2))
    box.AddScaleOp().Set(Gf.Vec3d(sx, sy, height))
    UsdPhysics.CollisionAPI.Apply(box.GetPrim())


UsdGeom.Xform.Define(stage, "/World/Room")
for _name, _box in {**ROOM["boxes"], **(ROOM["unmapped"] if args.obstacle else {})}.items():
    add_box(_name, *_box)

# 2D lidar at the URDF's front_lidar x, y and yaw (3*pi/4), raised above the placeholder body so it
# does not scan it.
LIDAR_YAW = 3 * math.pi / 4
lidar = Lidar.create(
    path=f"{BASE}/front_lidar",
    config="Example_Rotary_2D",
    tick_rate=10.0,
    translations=[[0.215, -0.125, 0.40]],
    orientations=[[math.cos(LIDAR_YAW / 2), 0.0, 0.0, math.sin(LIDAR_YAW / 2)]],
)

keys = og.Controller.Keys
GRAPH = "/World/ROS2Graph"
og.Controller.edit(
    {"graph_path": GRAPH, "evaluator_name": "execution"},
    {
        keys.CREATE_NODES: [
            ("Tick", "omni.graph.action.OnPlaybackTick"),
            ("Context", "isaacsim.ros2.bridge.ROS2Context"),
            ("SimTime", "isaacsim.core.nodes.IsaacReadSimulationTime"),
            ("Clock", "isaacsim.ros2.bridge.ROS2PublishClock"),
            ("SubCmd", "isaacsim.ros2.bridge.ROS2Subscriber"),
            ("Received", "omni.graph.action.Counter"),
            ("Odom", "isaacsim.core.nodes.IsaacComputeOdometry"),
            ("PubOdom", "isaacsim.ros2.bridge.ROS2PublishOdometry"),
            ("PubJoints", "isaacsim.ros2.bridge.ROS2PublishJointState"),
        ],
        keys.SET_VALUES: [
            ("Clock.inputs:topicName", "clock"),
            ("SubCmd.inputs:messagePackage", "geometry_msgs"),
            ("SubCmd.inputs:messageSubfolder", "msg"),
            ("SubCmd.inputs:messageName", "TwistStamped"),
            ("SubCmd.inputs:topicName", "diff_drive_controller/cmd_vel"),
            ("PubOdom.inputs:topicName", "diff_drive_controller/odom"),
            ("PubOdom.inputs:chassisFrameId", "base_link"),
            ("PubOdom.inputs:odomFrameId", "odom"),
            ("PubJoints.inputs:topicName", "joint_states"),
        ],
        keys.CONNECT: [
            ("Tick.outputs:tick", "Clock.inputs:execIn"),
            ("Tick.outputs:tick", "SubCmd.inputs:execIn"),
            ("Tick.outputs:tick", "Odom.inputs:execIn"),
            ("Tick.outputs:tick", "PubJoints.inputs:execIn"),
            ("Context.outputs:context", "Clock.inputs:context"),
            ("Context.outputs:context", "SubCmd.inputs:context"),
            ("Context.outputs:context", "PubOdom.inputs:context"),
            ("Context.outputs:context", "PubJoints.inputs:context"),
            ("SimTime.outputs:simulationTime", "Clock.inputs:timeStamp"),
            ("SimTime.outputs:simulationTime", "PubOdom.inputs:timeStamp"),
            ("SimTime.outputs:simulationTime", "PubJoints.inputs:timeStamp"),
            ("SubCmd.outputs:execOut", "Received.inputs:execIn"),
            ("Odom.outputs:execOut", "PubOdom.inputs:execIn"),
            ("Odom.outputs:position", "PubOdom.inputs:position"),
            ("Odom.outputs:orientation", "PubOdom.inputs:orientation"),
            ("Odom.outputs:linearVelocity", "PubOdom.inputs:linearVelocity"),
            ("Odom.outputs:angularVelocity", "PubOdom.inputs:angularVelocity"),
        ],
    },
)
for node, attr in (
    ("Odom", "inputs:chassisPrim"),
    ("PubJoints", "inputs:targetPrim"),
):
    stage.GetPrimAtPath(f"{GRAPH}/{node}").GetRelationship(attr).SetTargets([Sdf.Path(BASE)])

# The generic subscriber grows its outputs from the message type; wire twist.linear.x and
# twist.angular.z into the differential controller once they exist.
for _ in range(3):
    simulation_app.update()
sub_outputs = [a.get_name() for a in og.Controller.node(f"{GRAPH}/SubCmd").get_attributes()]
sub_outputs = [name for name in sub_outputs if name.startswith("outputs:")]


def output(suffix):
    return next((n for n in sub_outputs if n.endswith(suffix)), None)


linear, angular = output("linear:x"), output("angular:z")
if linear is None or angular is None:
    raise RuntimeError(f"TwistStamped subscriber lacks linear.x or angular.z: {sub_outputs}")
simulation_app.update()

# The example profile is blind under 1 m; the RPLIDAR A3 reads from 0.2 m to 25 m.
_prim = stage.GetPrimAtPath(lidar.paths[0])
_prim.GetAttribute("omni:sensor:Core:nearRangeM").Set(0.2)
_prim.GetAttribute("omni:sensor:Core:farRangeM").Set(25.0)
lidar_sensor = LidarSensor(lidar, annotators=[])
_rotation_rate = float(_prim.GetAttribute("omni:sensor:Core:scanRateBaseHz").Get())
_firing_rate = float(_prim.GetAttribute("omni:sensor:Core:patternFiringRateHz").Get())
lidar_sensor.attach_writer(
    "RtxLidarROS2PublishLaserScan",
    topicName="scan",
    frameId="front_lidar",
    horizontalFov=360.0,
    horizontalResolution=360.0 * _rotation_rate / _firing_rate,
    depthRange=[
        float(_prim.GetAttribute(f"omni:sensor:Core:{end}RangeM").Get()) for end in ("near", "far")
    ],
    rotationRate=_rotation_rate,
    azimuthRange=[-180.0, 180.0],
)
print(f"UET_AMR_LIDAR rate={_rotation_rate} path={lidar.paths[0]}", flush=True)

simulation_app.update()
omni.timeline.get_timeline_interface().play()


def value(attribute):
    return og.Controller.attribute(f"{GRAPH}/{attribute}").get()


def approach(current, target, up, down, dt):
    """Move current towards target, at most `up` per second speeding up and `down` slowing."""
    step = (up if abs(target) > abs(current) else down) * dt
    return current + max(-step, min(step, target - current))


DRIVES = {
    side: UsdPhysics.DriveAPI.Get(stage.GetPrimAtPath(f"{ROBOT}/{side}_wheel_joint"), "angular")
    for side in ("left", "right")
}


def apply_command(dt):
    """Like diff_drive_controller: limit the command, and stop if none came for CMD_TIMEOUT."""
    global received, received_at, speed, turn
    now = timeline.get_current_time()
    count = value("Received.outputs:count")
    if count != received:
        received, received_at = count, now
    fresh = received > 0 and now - received_at < CMD_TIMEOUT
    v = float(value(f"SubCmd.{linear}")) if fresh else 0.0
    w = float(value(f"SubCmd.{angular}")) if fresh else 0.0
    # Acceleration limits are placeholders until the real robot's are measured.
    new_speed = approach(speed, max(-MAX_LINEAR, min(MAX_LINEAR, v)), 1.0, 1.5, dt)
    new_turn = approach(turn, max(-MAX_ANGULAR, min(MAX_ANGULAR, w)), 3.0, 3.0, dt)
    if (new_speed, new_turn) == (speed, turn):
        return  # leave the joints alone: rewriting an unchanged target makes the idle robot creep
    speed, turn = new_speed, new_turn
    for side, sign in (("left", -1), ("right", 1)):
        wheel = (speed + sign * turn * WHEEL_SEPARATION / 2) / WHEEL_RADIUS
        DRIVES[side].GetTargetVelocityAttr().Set(math.degrees(wheel))


received, received_at = 0, 0.0
speed = turn = 0.0
print("UET_AMR_SIM_READY", flush=True)
step = 0
previous = 0.0
timeline = omni.timeline.get_timeline_interface()
started = time.monotonic() - timeline.get_current_time()
while simulation_app.is_running():
    now = timeline.get_current_time()
    apply_command(now - previous)
    previous = now
    simulation_app.update()
    step += 1
    # Never run faster than real time: the ROS nodes compute in wall time.
    ahead = timeline.get_current_time() - (time.monotonic() - started)
    if ahead > 0:
        time.sleep(ahead)
    else:
        started -= ahead  # behind: do not try to catch up later
    if args.debug and step % 30 == 0:
        position, q = value("Odom.outputs:position"), value("Odom.outputs:orientation")
        print(f"DBG t={now:.1f}s pos={position[:2].round(3)} yaw={2 * math.atan2(q[2], q[3]):.2f} "
              f"v={value('Odom.outputs:linearVelocity').round(2)} "
              f"w={value('Odom.outputs:angularVelocity').round(2)}", flush=True)
    if step % 600 == 0:
        print(f"step={step} playing={timeline.is_playing()} sim_time={now:.1f}s", flush=True)
    if args.steps and step >= args.steps:
        break

omni.timeline.get_timeline_interface().stop()
simulation_app.close()
print("UET_AMR_SIM_DONE", flush=True)
