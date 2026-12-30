"""Isaac Sim arena_1216 with several Waffles, each on its own ROS domain like the real fleet.

Per robot domain: /clock, /isaac/joint_states, /scan, mock /battery_state (sensor_msgs/BatteryState).
`waffle.launch.py` (turtlebot3_manipulation_bringup) in the same domain turns these into /odom, /tf and /cmd_vel, so Nav2 and
RMF run exactly as with the Pis. World frame = Nav2 map frame of arena_1216_final.

  ~/isaacsim6_venv/bin/python sim/arena_scene.py --names waffle1 waffle2 waffle3 --domains 71 72 73
  ros2 topic pub -1 /battery_set std_msgs/msg/Float32 '{data: 15.0}'   # in a robot's domain: force a level
"""
import argparse
import math
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RMF = ROOT / 'lessons/19-open-rmf'
parser = argparse.ArgumentParser()
parser.add_argument('--names', nargs='+', default=['waffle1', 'waffle2', 'waffle3'])
parser.add_argument('--domains', nargs='+', type=int, default=[71, 72, 73])
parser.add_argument('--map', type=Path, default=RMF / 'maps/arena_1216_final.yaml')
parser.add_argument('--graph', type=Path, default=RMF / 'config/arena.yaml')
parser.add_argument('--robot', type=Path, default=ROOT / 'sim/assets/waffle_pi.usdc', help='Waffle Pi without arm or cameras (waffle_pi.urdf.xacro)')
parser.add_argument('--drain', type=float, default=0.3, help='battery %%/s while driving (idle drains a tenth)')
parser.add_argument('--charge', type=float, default=2.0, help='battery %%/s while parked on its home charger')
parser.add_argument('--headless', action='store_true')
parser.add_argument('--record', type=Path, help='Save an overview frame every 6 sim frames and a waffle1 close-up into this folder')
parser.add_argument('--steps', type=int, default=0, help='Stop after this many frames (0 runs continuously)')
args = parser.parse_args()
if len(args.names) != len(args.domains):
    parser.error('one --domains entry per --names entry')

from isaacsim import SimulationApp
# Headless: nobody looks at the viewport (lidar is a PhysX raycast), so render it small. --record has its own camera.
app = SimulationApp({'headless': args.headless, **({'width': 320, 'height': 240} if args.headless else {})})
import numpy as np  # Isaac's bundled packages load only after SimulationApp starts
import yaml
from PIL import Image
import omni.timeline
import omni.usd
from pxr import Gf, PhysxSchema, Usd, UsdGeom, UsdLux, UsdPhysics, UsdShade
from isaacsim.core.experimental.prims import Articulation
from sensor_msgs.msg import BatteryState
from std_msgs.msg import Float32
from ros_io import RosIO

ASSETS = Path(__file__).resolve().parent / 'assets'  # copied from turtlebot3_vlm vlm-bench sim/models
WALL = (0.17, 0.20, 0.29)            # bench arena panel colour (displayColor fallback)
SCAN = Gf.Matrix4d(1).SetTranslate(Gf.Vec3d(-0.036, 0, 0.142))  # base_footprint -> base_scan (URDF, LDS-03 mount)


def map_walls(path):
    """Occupied cells of a Nav2 map merged into (cx, cy, sx, sy) boxes in map metres.
    Same greedy merge as lessons/19-open-rmf/gazebo_world.py map_walls."""
    info = yaml.safe_load(path.read_text())
    pixels = np.asarray(Image.open(path.parent / info['image']).convert('L'), dtype=float)
    occupied = (pixels/255 if info.get('negate', 0) else 1-pixels/255) > info['occupied_thresh']
    res, (ox, oy) = info['resolution'], info['origin'][:2]
    h, w = occupied.shape
    walls = []
    for r in range(h):
        for c in range(w):
            if not occupied[r, c]:
                continue
            c2 = c
            while c2+1 < w and occupied[r, c2+1]:
                c2 += 1
            r2 = r
            while r2+1 < h and occupied[r2+1, c:c2+1].all():
                r2 += 1
            occupied[r:r2+1, c:c2+1] = False
            walls.append((ox+(c+c2+1)*res/2, oy+(2*h-r-r2-1)*res/2, (c2-c+1)*res, (r2-r+1)*res))
    return walls, (ox, oy, w*res, h*res)


def cube(stage, path, center, size, color, collide=True):
    box = UsdGeom.Cube.Define(stage, path)
    box.CreateSizeAttr(1)
    box.AddTranslateOp().Set(Gf.Vec3d(*center))
    box.AddScaleOp().Set(Gf.Vec3f(*size))
    box.CreateDisplayColorAttr([Gf.Vec3f(*color)])
    if collide:
        UsdPhysics.CollisionAPI.Apply(box.GetPrim())
    return box


def dress(prim, look, physics=None):
    binding = UsdShade.MaterialBindingAPI.Apply(prim)
    binding.Bind(look)
    if physics:
        binding.Bind(physics, UsdShade.Tokens.weakerThanDescendants, 'physics')


def panel_wall(stage, n, wall, panel, physics):
    """Map box stays the (invisible) collider so /scan matches the Nav2 map; on top sit the real arena parts from
    turtlebot3_vlm vlm-bench sim/models: 3 mm glossy panels 380 mm high and Post_3030 (parts.usd) every 750 mm."""
    cx, cy, wx, wy = wall
    collider = cube(stage, f'/World/Arena/wall_{n}', (cx, cy, 0.19), (wx, wy, 0.38), WALL)
    dress(collider.GetPrim(), panel, physics)
    UsdGeom.Imageable(collider).MakeInvisible()
    along_x = wx >= wy
    length = wx if along_x else wy
    face = cube(stage, f'/World/Arena/panel_{n}', (cx, cy, 0.195),
                (length, 0.003, 0.38) if along_x else (0.003, length, 0.38), WALL, collide=False)
    dress(face.GetPrim(), panel)
    posts = max(1, round(length/0.75))
    for k in range(posts+1):
        offset = -length/2 + 0.015 + k*(length-0.03)/posts
        # shortcut: Post_3030 everywhere, the bench arena uses Post_R3 at 3-way junctions; swap if it matters visually
        post = UsdGeom.Xform.Define(stage, f'/World/Arena/post_{n}_{k}')
        post.GetPrim().GetReferences().AddReference(str(ASSETS / 'maze_parts/parts.usd'), '/Parts/Post_3030')
        post.AddTranslateOp().Set(Gf.Vec3d(cx+offset, cy, 0) if along_x else Gf.Vec3d(cx, cy+offset, 0))


def view_camera(stage, path, eye, target):
    """Fixed camera + RGB annotator, for --record (works even when the Isaac window is hidden)."""
    import omni.replicator.core as rep
    cam = UsdGeom.Camera.Define(stage, path)
    cam.AddTransformOp().Set(Gf.Matrix4d().SetLookAt(Gf.Vec3d(*eye), Gf.Vec3d(*target), Gf.Vec3d(0, 0, 1)).GetInverse())
    cam.CreateFocalLengthAttr(18.)
    cam.CreateClippingRangeAttr(Gf.Vec2f(.01, 100.))
    annotator = rep.AnnotatorRegistry.get_annotator('rgb')
    annotator.attach(rep.create.render_product(path, (1280, 720)))
    return annotator


def save_view(annotator, path):
    data = annotator.get_data()
    if data is not None and data.size:
        Image.fromarray(np.asarray(data[:, :, :3], dtype=np.uint8)).save(path)


def physics_material(stage, name, static, dynamic):
    material = UsdShade.Material.Define(stage, '/World/PhysicsMaterials/'+name)
    physics = UsdPhysics.MaterialAPI.Apply(material.GetPrim())
    physics.CreateStaticFrictionAttr(static)
    physics.CreateDynamicFrictionAttr(dynamic)
    physics.CreateRestitutionAttr(0.)
    return material


def contact_material(stage, name, friction, combine):
    material = physics_material(stage, name, friction, friction)
    PhysxSchema.PhysxMaterialAPI.Apply(material.GetPrim()).CreateFrictionCombineModeAttr(combine)
    return material


def bind_contacts(stage, robot, tire, caster):
    # Same as sim/scene.py: grippy tires, frictionless box casters (real ones are ball casters).
    bounds = UsdGeom.BBoxCache(Usd.TimeCode.Default(), [UsdGeom.Tokens.default_, UsdGeom.Tokens.guide])
    for prim in Usd.PrimRange(robot):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        parent = prim.GetParent()
        if parent.GetName().startswith('wheel_'):
            material = tire
        elif parent.GetName() == 'base_footprint' and bounds.ComputeWorldBound(prim).ComputeAlignedRange().GetMin()[2] < .01:
            material = caster
        else:
            continue
        UsdShade.MaterialBindingAPI.Apply(prim).Bind(material, UsdShade.Tokens.weakerThanDescendants, 'physics')


def hold_wheels(robot, damping=100.):
    """The imported wheel drives have damping 1: at a zero velocity target the nose-down base rolled
    back about 0.4 m in a few minutes (RMF then refused to start). Velocity drive gain = damping."""
    for prim in Usd.PrimRange(robot):
        if prim.IsA(UsdPhysics.RevoluteJoint) and prim.GetName().startswith('wheel_'):
            drive = UsdPhysics.DriveAPI.Apply(prim, 'angular')
            drive.CreateStiffnessAttr(0.)
            drive.CreateDampingAttr(damping)


class Battery:
    """Mock battery (the real OpenCR value is not published yet, see README). PDF item 08 allows mock input."""
    def __init__(self, bridge, charger):
        self.bridge, self.charger, self.level = bridge, charger, 100.
        self.pub = bridge.node.create_publisher(BatteryState, '/battery_state', 10)
        bridge.node.create_subscription(Float32, '/battery_set', self.set, 10)
        self.last = None

    def set(self, msg):
        if math.isfinite(msg.data):
            self.level = min(100., max(0., msg.data))

    def step(self, now):
        dt, self.last = (0. if self.last is None else now-self.last), now
        pos, _ = self.bridge.body.get_world_poses()
        x, y = map(float, pos.numpy()[0][:2])
        speed = float(np.abs(self.bridge.body.get_dof_velocities().numpy()[0][self.bridge.wheel_ids]).max())
        parked = speed < 0.05 and math.dist((x, y), self.charger) < 0.25
        rate = args.charge if parked else -args.drain*(1 if speed >= 0.05 else 0.1)
        self.level = min(100., max(0., self.level + rate*dt))
        msg = BatteryState(percentage=self.level/100, voltage=11.1+1.5*self.level/100, present=True,
                           power_supply_status=BatteryState.POWER_SUPPLY_STATUS_CHARGING if parked
                           else BatteryState.POWER_SUPPLY_STATUS_DISCHARGING)
        msg.header.stamp = self.bridge.node.get_clock().now().to_msg()
        self.pub.publish(msg)


def build():
    homes = {v[2]['name']: (float(v[0]), float(v[1]))
             for v in yaml.safe_load(args.graph.read_text())['levels']['L1']['vertices']}
    ctx = omni.usd.get_context()
    ctx.new_stage()
    stage = ctx.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1)
    UsdGeom.SetStageUpAxis(stage, UsdGeom.Tokens.z)
    stage.SetDefaultPrim(UsdGeom.Xform.Define(stage, '/World').GetPrim())
    UsdPhysics.Scene.Define(stage, '/World/Physics')
    dome = UsdLux.DomeLight.Define(stage, '/World/Light')  # classroom panorama, as the bench world
    dome.CreateIntensityAttr(1000)
    dome.CreateTextureFileAttr(str(ASSETS / 'maze_parts/textures/classroom_pano.jpg'))
    dome.CreateTextureFormatAttr(UsdLux.Tokens.latlong)
    UsdLux.DistantLight.Define(stage, '/World/Sun').CreateIntensityAttr(1500)
    walls, (ox, oy, sx, sy) = map_walls(args.map)
    # Panel look and wall physics come from the bench arena USD (sim/assets/project3_arena_single.usd).
    stage.DefinePrim('/World/ArenaLooks').GetReferences().AddReference(str(ASSETS / 'project3_arena_single.usd'), '/Arena/Looks')
    stage.DefinePrim('/World/PhysicsMaterials/Wall').GetReferences().AddReference(
        str(ASSETS / 'project3_arena_single.usd'), '/Arena/PhysicsMaterial_Wall')
    panel = UsdShade.Material(stage.GetPrimAtPath('/World/ArenaLooks/panel'))
    wall_physics = UsdShade.Material(stage.GetPrimAtPath('/World/PhysicsMaterials/Wall'))
    floor = cube(stage, '/World/Floor', (ox+sx/2, oy+sy/2, -0.05), (sx+1, sy+1, 0.1), (0.55, 0.55, 0.55))
    UsdGeom.Imageable(floor).MakeInvisible()  # collider only; the carpet below is what shows
    carpet = UsdGeom.Xform.Define(stage, '/World/Carpet')
    carpet.GetPrim().GetReferences().AddReference(str(ASSETS / 'maze_parts/floor_carpet.usda'))
    carpet.AddTranslateOp().Set(Gf.Vec3d(ox+sx/2, oy+sy/2, 0.0005))
    # The bench carpet is 30 x 30 m; keep it to the arena (+0.5 m) with the same 0.4 m texture tile.
    cx, cy = (sx+1)/2, (sy+1)/2
    mesh = UsdGeom.Mesh(stage.GetPrimAtPath('/World/Carpet/Carpet'))
    mesh.GetPointsAttr().Set([(-cx, -cy, 0), (cx, -cy, 0), (cx, cy, 0), (-cx, cy, 0)])
    UsdGeom.PrimvarsAPI(mesh).GetPrimvar('st').Set([(0, 0), (2*cx/0.4, 0), (2*cx/0.4, 2*cy/0.4), (0, 2*cy/0.4)])
    for n, wall in enumerate(walls):
        panel_wall(stage, n, wall, panel, wall_physics)
    print(f'arena: {len(walls)} wall boxes from {args.map.name}', flush=True)
    tire = contact_material(stage, 'tire', 1., 'max')
    caster = contact_material(stage, 'caster', 0., 'min')
    roots = []
    for name in args.names:
        # waffleN starts in homeN facing +x, the same rule as the real run (initial_pose.py).
        x, y = homes['home' + name[-1]]
        robot = UsdGeom.Xform.Define(stage, f'/World/{name}')
        robot.AddTranslateOp().Set(Gf.Vec3d(x, y, 0))
        robot.GetPrim().GetReferences().AddReference(str(args.robot.resolve()))
        bind_contacts(stage, robot.GetPrim(), tire, caster)
        hold_wheels(robot.GetPrim())
        roots.append(next(p for p in Usd.PrimRange(robot.GetPrim()) if p.HasAPI(UsdPhysics.ArticulationRootAPI)))
    if not args.headless:  # GUI: look at the whole arena from the south, slightly above
        from isaacsim.core.rendering_manager import ViewportManager
        ViewportManager.set_camera_view('/OmniverseKit_Persp', eye=[ox+sx/2, oy-2.2, 4.0], target=[ox+sx/2, oy+sy/2, 0.])
    timeline = omni.timeline.get_timeline_interface()
    timeline.play()
    for _ in range(5):
        app.update()
    bridges, batteries = [], []
    for name, domain, root in zip(args.names, args.domains, roots):
        bridge = RosIO(Articulation(str(root.GetPath())), {}, SCAN, f'/World/{name}', domain)
        bridges.append(bridge)
        batteries.append(Battery(bridge, homes['home' + name[-1]]))
        print(f'{name}: domain {domain}, charger home{name[-1]}', flush=True)
    # Warm-up: right after the ROS bridges start, Isaac stalls once for about 2 min. Bringups started then
    # get no /clock and their controller switch times out, so READY waits for 600 steady frames.
    steady, start, count = 0, time.perf_counter(), 0
    while steady < 600 and time.perf_counter() - start < 400:
        t0 = time.perf_counter()
        app.update()
        for bridge in bridges:
            bridge.step(timeline.get_current_time(), count)
        count += 1
        steady = steady + 1 if time.perf_counter() - t0 < 0.05 else 0
    print(f'warm-up {time.perf_counter() - start:.0f} s', flush=True)
    for name, bridge in zip(args.names, bridges):  # base_footprint should rest at z = 0 (on the carpet)
        print(f'{name}: base z {float(bridge.body.get_world_poses()[0].numpy()[0][2]):+.4f} m', flush=True)
    if args.record:
        args.record.mkdir(parents=True, exist_ok=True)
        overview = view_camera(stage, '/World/RecordOverview', (ox+sx/2, oy-1.6, 3.6), (ox+sx/2, oy+sy/2, 0.))
        hx, hy = homes['home1']
        closeup = view_camera(stage, '/World/RecordCloseup', (hx+0.45, hy-0.35, 0.35), (hx, hy, 0.08))
        for _ in range(30):  # let the new render products produce frames
            app.update()
        save_view(closeup, args.record / 'closeup_waffle1.png')
    print('READY', flush=True)
    spent = [0., 0.]  # wall seconds in Isaac (physics + render) and in the ROS bridges
    try:
        while app.is_running() and (args.steps == 0 or count < args.steps):
            t0 = time.perf_counter()
            app.update()
            t1 = time.perf_counter()
            now = timeline.get_current_time()
            for bridge in bridges:
                bridge.step(now, count)
            spent[0] += t1-t0
            spent[1] += time.perf_counter()-t1
            if count % 30 == 0:
                for battery in batteries:
                    battery.step(now)
            if args.record and count % 6 == 0:
                save_view(overview, args.record / f'frame_{count:07d}.png')
            if count % 600 == 0:
                print(f'frame {count}  sim {now:.1f} s  isaac {spent[0]:.0f} s  ros {spent[1]:.0f} s  battery '
                      + ' '.join(f'{b.level:.0f}%' for b in batteries), flush=True)
            count += 1
    finally:
        for bridge in bridges:
            bridge.close()


try:
    build()
except Exception:
    import traceback
    traceback.print_exc()
    raise
finally:
    app.close()
