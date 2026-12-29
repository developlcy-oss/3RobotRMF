"""Build the fixed L1 teaching arena from the lesson graph and repository meshes."""

import math
from pathlib import Path
import xml.etree.ElementTree as ET

from PIL import Image, ImageDraw, ImageFont
import yaml

ROOT = Path(__file__).resolve().parent
MESHES = ROOT.parents[1] / 'turtlebot3_manipulation_description/meshes'
COLORS = ['#008fa4', '#ed6336', '#8254c4', '#1a9b62']


def floor_plan(graph, path):
    # 9 x 6 metres, with +Y pointing up the printed plan.
    canvas = Image.new('RGB', (2700, 1800), '#d6dfe3')
    ink = ImageDraw.Draw(canvas)

    def point(x, y):
        return round(1350+300*x), round(900-300*y)

    def label(x, y, text, size, color):
        font = ImageFont.truetype('DejaVuSans-Bold.ttf', size)
        ink.text(point(x, y), text, fill=color, font=font, anchor='mm')

    for i in range(1, 18):
        ink.line((150*i, 0, 150*i, 1800), '#becbd0', 2)
    for i in range(1, 12):
        ink.line((0, 150*i, 2700, 150*i), '#becbd0', 2)
    vertices = graph['vertices']
    for a, b, meta in graph['lanes']:
        if a >= b:
            continue
        trace = [point(*vertices[i][:2]) for i in (a, b)]
        ink.line(trace, '#ffcb4c' if meta else '#f3f7f8', 168)
        ink.line(trace, '#bc780a' if meta else '#829aa8', 7)
    for i, (x, y, meta) in enumerate(vertices):
        u, v = point(x, y)
        if i < 8:
            color = COLORS[i % 4]
            ink.rounded_rectangle((u-111, v-111, u+111, v+111), 24,
                                  color if i < 4 else 'white', color, 14)
            if i >= 4:
                label(x, y, str(i-3), 98, color)
            label(x, y+math.copysign(0.57, y), meta['name'].upper(), 59, '#142d40')
        else:
            ink.ellipse((u-83, v-83, u+83, v+83), '#ffe5a2', '#ad7206', 8)
            label(x, y, meta['name'].upper(), 38, '#624310')
    ink.rectangle((1160, 824, 1540, 976), '#ffcb4c')
    label(0, 0, 'C', 122, '#443212')
    for sign in (-1, 1):
        label(2.82*sign, 0, 'L1   /   ' + ('WEST' if sign < 0 else 'EAST'), 45, '#667f8e')
    # OGRE's box top uses +Y as the texture's horizontal axis.
    canvas.transpose(Image.Transpose.ROTATE_90).save(path)


def element(parent, key, value=None, **attrs):
    child = ET.SubElement(parent, key, **attrs)
    if value is not None:
        child.text = str(value)
    return child


def pose(item, xyz, rpy=(0, 0, 0)):
    element(item, 'pose', ' '.join(map(str, (*xyz, *rpy))))


def shape(link, name, xyz, kind, spec, color=None, rpy=(0, 0, 0)):
    item = element(link, 'visual' if color else 'collision', name=name)
    pose(item, xyz, rpy)
    geometry = element(element(item, 'geometry'), kind)
    for prop, value in spec.items():
        element(geometry, prop, value)
    if color:
        rgb = ' '.join(f'{v/255:.4f}' for v in bytes.fromhex(color[1:])) + ' 1'
        material = element(item, 'material')
        element(material, 'ambient', rgb)
        element(material, 'diffuse', rgb)
        element(material, 'specular', '0.12 0.12 0.12 1')
    return item


def box(link, name, xyz, size, color, solid=False):
    spec = {'size': ' '.join(map(str, size))}
    if solid:
        shape(link, name, xyz, 'box', spec)
    return shape(link, name, xyz, 'box', spec, color)


def mesh(link, file, xyz, color, pitch=0):
    uri = (MESHES / (file + '.stl')).resolve(strict=True).as_uri()
    shape(link, Path(file).name, xyz, 'mesh',
          {'uri': uri, 'scale': '0.001 0.001 0.001'}, color, (0, pitch, 0))


def inertia(link, mass, moments, center=(0, 0, 0)):
    inertial = element(link, 'inertial')
    pose(inertial, center)
    element(inertial, 'mass', mass)
    tensor = element(inertial, 'inertia')
    for key, value in zip(('ixx', 'iyy', 'izz'), moments):
        element(tensor, key, value)


def waffle(world, number, xy):
    name = f'waffle{number}'
    accent = COLORS[number-1]
    model = element(world, 'model', name=name)
    pose(model, (*xy, 0.002), (0, 0, 0 if number % 2 else math.pi))
    base = element(model, 'link', name='base')
    inertia(base, 2.5, (0.038, 0.04, 0.032), (-0.064, 0, 0.095))
    mesh(base, 'turtlebot3_waffle_pi/base', (-0.064, 0, 0.01), '#343e4a')
    shape(base, 'body', (-0.064, 0, 0.072), 'box', {'size': '0.266 0.266 0.108'})
    box(base, 'bumper', (-0.064, 0, 0.098), (0.282, 0.289, 0.021), accent)
    box(base, 'scanner', (-0.024, 0, 0.132), (0.04, 0.055, 0.034), '#172633')
    mesh(base, 'mount/D435_body', (0.1061547, 0, 0.075), '#bbc7d2')
    mesh(base, 'mount/D435_A1_PLA', (0.1061547, 0, 0.075), accent)

    # Rigid OpenMANIPULATOR-X in the SRDF home pose. Only the wheels articulate.
    mesh(base, 'open_manipulator_x/link1', (-0.092, 0, 0.101), '#555e69')
    mesh(base, 'open_manipulator_x/link2', (-0.08, 0, 0.137), accent)
    x, z = -0.08, 0.1775
    for part, pitch, dx, dz in [('link3', -1.0, 0.024, 0.128), ('link4', -0.3, 0.124, 0)]:
        mesh(base, 'open_manipulator_x/' + part, (x, 0, z), accent, pitch)
        x, z = x + dx*math.cos(pitch) + dz*math.sin(pitch), z - dx*math.sin(pitch) + dz*math.cos(pitch)
    mesh(base, 'open_manipulator_x/link5', (x, 0, z), '#536575')
    for side, sign in [('left', 1), ('right', -1)]:
        mesh(base, f'open_manipulator_x/gripper_{side}_palm',
             (x+0.0817, 0.021*sign, z), '#333d48')
        caster = shape(base, f'caster_{side}', (-0.177, sign*0.064, 0.012),
                       'sphere', {'radius': 0.012})
        contact = element(element(element(caster, 'surface'), 'friction'), 'ode')
        element(contact, 'mu', 0.001)
        element(contact, 'mu2', 0.001)
        wheel = element(model, 'link', name=side)
        pose(wheel, (0, sign*0.144, 0.033))
        inertia(wheel, 0.029, (1.12e-5, 2.07e-5, 1.12e-5))
        mesh(wheel, f'turtlebot3_waffle_pi/{side}_tire', (0, 0, 0), '#17202a')
        shape(wheel, 'tire', (0, 0, 0), 'cylinder', {'radius': 0.033, 'length': 0.018},
              rpy=(math.pi/2, 0, 0))
        joint = element(model, 'joint', name=side+'_joint', type='revolute')
        element(joint, 'parent', 'base')
        element(joint, 'child', side)
        element(element(joint, 'axis'), 'xyz', '0 1 0')

    drive = element(model, 'plugin', filename='gz-sim-diff-drive-system',
                    name='gz::sim::systems::DiffDrive')
    for key, value in dict(left_joint='left_joint', right_joint='right_joint',
                           wheel_separation=0.288, wheel_radius=0.033,
                           topic=f'/model/{name}/cmd_vel', odom_publish_frequency=20).items():
        element(drive, key, value)


def arena(world, texture):
    model = element(world, 'model', name='training_floor')
    element(model, 'static', 'true')
    room = element(model, 'link', name='arena')
    floor = box(room, 'floor', (0, 0, -0.06), (9, 6, 0.12), '#ffffff', True)
    metal = element(element(floor.find('material'), 'pbr'), 'metal')
    element(metal, 'albedo_map', texture.as_uri())
    element(metal, 'roughness', 0.95)
    element(metal, 'metalness', 0)
    for side in (-1, 1):
        box(room, f'edge_{side}', (0, side*2.97, 0.055), (9, 0.06, 0.11), '#34485b', True)
        box(room, f'wall_{side}', (side*4.46, 0, 0.19), (0.08, 6, 0.38), '#34485b', True)
        # Two real barriers leave a single one-metre opening at y=0.
        box(room, f'divider_{side}', (0, side*1.72, 0.14), (0.92, 2.44, 0.28), '#33495b', True)
        for n in range(5):
            y = side*(0.76+0.48*n)
            box(room, f'tray_{side}_{n}', (0, y, 0.30), (0.86, 0.435, 0.055), '#587087')
            for k in (-1, 1):
                box(room, f'parcel_{side}_{n}_{k}', (k*0.205, y, 0.452),
                    (0.37, 0.38, 0.25), '#cf995e' if n % 2 else '#d9b179')
                box(room, f'tape_{side}_{n}_{k}', (k*0.205, y, 0.58),
                    (0.065, 0.38, 0.007), '#f5d79f')
        box(room, f'yellow_{side}', (0, 0.50*side, 0.15), (0.96, 0.04, 0.30), '#f6aa22', True)
        for n in range(3):
            y = (n-1)*1.9
            x = side*4.13
            box(room, f'rack_{side}_{n}', (x, y, 0.23), (0.57, 1.62, 0.46), '#506577', True)
            for k in (-1, 0, 1):
                box(room, f'tote_{side}_{n}_{k}', (x, y+0.52*k, 0.60),
                    (0.51, 0.455, 0.28), '#177e8c' if k else '#e7894c')
                box(room, f'tag_{side}_{n}_{k}', (x, y+0.52*k, 0.745),
                    (0.24, 0.09, 0.01), '#e6eced')


def roughness(visual, value, metalness=0):
    metal = element(element(visual.find('material'), 'pbr'), 'metal')
    element(metal, 'roughness', value)
    element(metal, 'metalness', metalness)


def linear(*rgb, gain=1.0):
    """Project3 look_material converts its sRGB colours to linear before rendering; do the same.
    gain scales the linear colour, as Project3 tuned REAL_LOOK until renders matched its photos."""
    lin = [gain*(c/12.92 if c <= 0.04045 else ((c+0.055)/1.055)**2.4) for c in rgb]
    return '#' + ''.join(f'{round(c*255):02x}' for c in lin)


WALL, POST, ALU = linear(0.36, 0.52, 0.60, gain=0.74), linear(0.03, 0.36, 0.80), linear(0.78, 0.79, 0.81)


def panels_and_posts(link, walls, height=0.38):
    """Visual-only 3 mm panels and posts in Project3 real_look style (REAL_LOOK sizes and colours).
    shortcut: arena_1216 has no post survey; posts go on every wall end and corner, as in
    Project3's panel kit, and free ends of inner walls get the aluminium profile. Replace with
    surveyed positions when available."""
    def inside(point, wall, margin=0.04):
        cx, cy, sx, sy = wall
        return abs(point[0]-cx) <= sx/2+margin and abs(point[1]-cy) <= sy/2+margin

    segments = []
    for wall in walls:
        cx, cy, sx, sy = wall
        along_x = sx >= sy
        half = (sx if along_x else sy)/2 - min(sx, sy)/2
        ends = [(cx+k*half, cy) if along_x else (cx, cy+k*half) for k in (-1, 1)]
        for i, end in enumerate(ends):
            # An end that butts into another wall moves onto that wall's centreline (T and L joints).
            other = next((w for w in walls if w is not wall and inside(end, w)), None)
            if other:
                ends[i] = (other[0], end[1]) if along_x else (end[0], other[1])
        segments.append((wall, along_x, ends))
    xs = [e[0] for *_, ends in segments for e in ends]
    ys = [e[1] for *_, ends in segments for e in ends]
    outer = (min(xs), max(xs), min(ys), max(ys))
    for n, (_, along_x, (p, q)) in enumerate(segments):
        length = math.dist(p, q)
        size = (length, 0.003, height) if along_x else (0.003, length, height)
        panel = box(link, f'panel_{n}', ((p[0]+q[0])/2, (p[1]+q[1])/2, height/2), size, WALL)
        roughness(panel, 0.12)
    done = []
    for wall, along_x, ends in segments:
        for x, y in ends:
            if any(math.dist((x, y), d) < 0.06 for d in done):
                continue
            done.append((x, y))
            name = f'post_{len(done)}'
            hosts = [w for w in walls if inside((x, y), w)]
            on_outer = min(abs(x-outer[0]), abs(x-outer[1]), abs(y-outer[2]), abs(y-outer[3])) < 0.04
            if len(hosts) == 1 and not on_outer:
                # Stop under the cap: coplanar tops flicker (z-fighting) in Gazebo.
                alu = box(link, name, (x, y, (height-0.012)/2), (0.030, 0.030, height-0.012), ALU)
                roughness(alu, 0.35, 0.2)  # metallic 0.8 renders black without an environment map
                roughness(box(link, name+'_cap', (x, y, height-0.006), (0.036, 0.036, 0.012), POST), 0.45)
                continue
            # The plate follows the wall that runs through the joint, so no panel pokes out of it.
            through = next((w for w in hosts if w is not wall), wall)
            plate = (0.032, 0.012) if through[2] >= through[3] else (0.012, 0.032)
            roughness(box(link, name, (x, y, height/2), (*plate, height-0.06), POST), 0.45)
            for z, part in ((0.015, 'bottom'), (height-0.015, 'top')):
                cap = shape(link, f'{name}_{part}', (x, y, z), 'cylinder',
                            {'radius': 0.030, 'length': 0.030}, POST)
                roughness(cap, 0.45)
    return len(done)


def map_walls(world, path, directory):
    """Static walls from a Nav2 occupancy map: occupied cells merged into boxes."""
    info = yaml.safe_load(path.read_text())
    image = Image.open(path.parent / info['image']).convert('L')
    width, height = image.size
    res, (ox, oy) = info['resolution'], info['origin'][:2]
    value = (lambda p: p/255) if info.get('negate', 0) else (lambda p: 1-p/255)
    pixels = image.load()
    left = {(c, r) for r in range(height) for c in range(width)
            if value(pixels[c, r]) > info['occupied_thresh']}
    model = element(world, 'model', name='arena_map')
    element(model, 'static', 'true')
    room = element(model, 'link', name='arena')
    # Looks copy Project3 real_look (sim/pa3-bin-tags, recycle_scene.py REAL_LOOK):
    # carpet.png repeated every 0.5 m, roughness 0.95. Walls are opaque here (no see-through), see panels_and_posts.
    size = (width*res, height*res)
    tile = Image.open(ROOT / 'textures/carpet.png').convert('RGB')
    px = tile.width
    carpet = Image.new('RGB', tuple(round(v/0.5*px) for v in size))
    for u in range(0, carpet.width, px):
        for v in range(0, carpet.height, px):
            carpet.paste(tile, (u, v))
    texture = directory / 'carpet.png'
    carpet.save(texture)
    floor = box(room, 'floor', (ox+size[0]/2, oy+size[1]/2, -0.06), (*size, 0.12), '#ffffff', True)
    roughness(floor, 0.95)
    element(floor.find('material/pbr/metal'), 'albedo_map', texture.as_uri())
    n = 0
    walls = []
    # Greedy maximal rectangles, scanning rows from the top of the image.
    for r in range(height):
        for c in range(width):
            if (c, r) not in left:
                continue
            c2 = c
            while (c2+1, r) in left:
                c2 += 1
            r2 = r
            while all((k, r2+1) in left for k in range(c, c2+1)):
                r2 += 1
            left -= {(k, j) for j in range(r, r2+1) for k in range(c, c2+1)}
            walls.append((ox+(c+c2+1)*res/2, oy+(2*height-r-r2-1)*res/2, (c2-c+1)*res, (r2-r+1)*res))
            cx, cy, sx, sy = walls[-1]
            shape(room, f'wall_{n}', (cx, cy, 0.19), 'box', {'size': f'{sx} {sy} 0.38'})
            n += 1
    if not n:
        raise ValueError(f'{path}: no occupied cells')
    panels_and_posts(room, walls)
    return n


def build_world(directory, count, graph_path=ROOT / 'config/graph.yaml', map_path=None):
    graph = yaml.safe_load(graph_path.read_text())['levels']['L1']
    texture = directory / 'floor.png'
    if map_path is None:
        floor_plan(graph, texture)
    sdf = ET.Element('sdf', version='1.10')
    world = element(sdf, 'world', name='lesson19')
    physics = element(world, 'physics', name='classroom', type='ignored')
    element(physics, 'max_step_size', 0.002)
    element(physics, 'real_time_factor', 1.0)
    for lib, system in [('physics', 'Physics'), ('user-commands', 'UserCommands'),
                        ('scene-broadcaster', 'SceneBroadcaster')]:
        element(world, 'plugin', filename=f'gz-sim-{lib}-system', name='gz::sim::systems::'+system)
    scene = element(world, 'scene')
    # The arena look is calibrated to Project3's real photo colours (floor 0.49, walls 0.23 0.34 0.39).
    element(scene, 'ambient', '0.63 0.65 0.69 1' if map_path is None else '0.504 0.52 0.552 1')
    element(scene, 'background', '0.16 0.22 0.29 1')
    element(scene, 'grid', 'false')
    light = element(world, 'light', name='sun', type='directional')
    pose(light, (0, 0, 8))
    element(light, 'diffuse', '0.88 0.86 0.8 1')
    if map_path is not None:
        element(light, 'intensity', 1.6)
    element(light, 'direction', '-0.4 0.38 -1')
    element(light, 'cast_shadows', 'true')
    if map_path is None:
        arena(world, texture)
    else:
        map_walls(world, map_path, directory)
    for i in range(count):
        waffle(world, i+1, graph['vertices'][i][:2])
    path = directory / 'lesson19.sdf'
    ET.indent(sdf)
    ET.ElementTree(sdf).write(path, encoding='unicode')
    return path
