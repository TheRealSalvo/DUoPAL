#!/usr/bin/env python3
"""Writes the files of a station-carry world from the description below.

World SDF, geometry and keep-out zones for the nodes, and the map rasterised from the same boxes.
Run from the repository root: python3 src/duopal_gazebo/scripts/make_station_world.py
"""
import math
import os

SRC = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..')
RESOLUTION = 0.05
WALL, SHELF, CRATE, CABINET = ('0.85 0.85 0.8', '0.55 0.4 0.25', '0.7 0.55 0.3', '0.45 0.45 0.5')
STAND = (0.6, 0.3)
SLOTS = {'tiago_1': (-1.25, 0.30, 0.0), 'tiago_2': (1.25, -0.30, 3.14159265)}

WORLDS = {
    # Two shelf walls with openings on opposite sides: the pair has to drive an S.
    'warehouse': {
        'size': (23.0, 12.0),
        'stations': {'a': (-8.5, -1.5), 'b': (8.5, -1.5)},
        # name, centre x, y, size x, y, height, colour
        'boxes': [
            ('shelf_w_south', -2.8, -4.25, 0.6, 3.5, 1.5, SHELF),
            ('shelf_w_middle', -2.8, 0.0, 0.6, 2.8, 1.5, SHELF),
            ('shelf_w_north', -2.8, 5.1, 0.6, 1.8, 1.5, SHELF),
            ('shelf_e_south', 2.8, -5.1, 0.6, 1.8, 1.5, SHELF),
            ('shelf_e_middle', 2.8, 0.0, 0.6, 2.8, 1.5, SHELF),
            ('shelf_e_north', 2.8, 4.25, 0.6, 3.5, 1.5, SHELF),
            ('crate_nw', -10.9, 5.4, 0.9, 0.9, 1.0, CRATE),
            ('cabinet_n_west', -7.0, 5.7, 1.4, 0.5, 1.2, CABINET),
            ('crate_n', 0.3, 5.45, 0.8, 0.8, 0.9, CRATE),
            ('crate_s', -0.4, -5.45, 0.8, 0.8, 0.9, CRATE),
            ('cabinet_s_east', 7.0, -5.7, 1.4, 0.5, 1.2, CABINET),
            ('crate_se', 10.9, -5.4, 0.9, 0.9, 1.0, CRATE),
            ('crate_ne', 10.9, 3.2, 0.9, 1.2, 0.8, CRATE),
            ('bench_sw', -5.6, -5.6, 1.6, 0.6, 0.6, CABINET),
        ],
        # Narrow gaps a single robot passes: x of the shelf wall, y range.
        'gaps': [(-2.8, -2.5, -1.4), (2.8, 1.4, 2.5)],
    },
    # Staggered machines: the pair weaves between them.
    'factory': {
        'size': (23.0, 12.0),
        'stations': {'a': (-8.5, -1.5), 'b': (8.5, -1.5)},
        'boxes': [
            ('machine_west', -3.6, 0.9, 1.0, 1.8, 1.2, CABINET),
            ('machine_east', 3.6, -0.9, 1.0, 1.8, 1.2, CABINET),
            ('tank_north', 0.0, 4.6, 1.4, 1.4, 1.4, SHELF),
            ('tank_south', 0.0, -4.6, 1.4, 1.4, 1.4, SHELF),
            ('pillar_nw', -5.6, 4.4, 0.5, 0.5, 1.5, WALL),
            ('pillar_ne', 5.6, 4.4, 0.5, 0.5, 1.5, WALL),
            ('pillar_sw', -3.6, -4.8, 0.5, 0.5, 1.5, WALL),
            ('pillar_se', 3.6, -4.8, 0.5, 0.5, 1.5, WALL),
            ('crate_nw', -10.9, 5.4, 0.9, 0.9, 1.0, CRATE),
            ('crate_ne', 10.9, 3.2, 0.9, 1.2, 0.8, CRATE),
            ('crate_se', 10.9, -5.4, 0.9, 0.9, 1.0, CRATE),
            ('bench_sw', -8.0, -5.6, 1.6, 0.6, 0.6, CABINET),
        ],
        'gaps': [],
    },
}


def box_model(name, x, y, sx, sy, h, colour):
    geometry = f'<geometry><box><size>{sx} {sy} {h}</size></box></geometry>'
    return f'''    <model name="{name}">
      <static>true</static>
      <pose>{x} {y} {h / 2} 0 0 0</pose>
      <link name="link">
        <collision name="collision">{geometry}</collision>
        <visual name="visual">
          {geometry}
          <material><ambient>{colour} 1</ambient><diffuse>{colour} 1</diffuse></material>
        </visual>
      </link>
    </model>
'''


def include(name, model, x, y, z=0.0, yaw=0.0):
    return f'''    <include>
      <name>{name}</name>
      <uri>model://{model}</uri>
      <pose>{x} {y} {z} 0 0 {yaw}</pose>
    </include>
'''


def walls(size):
    hx, hy = size[0] / 2 + 0.05, size[1] / 2 + 0.05
    return [('wall_north', 0, hy, size[0] + 0.2, 0.1, 1.5, WALL),
            ('wall_south', 0, -hy, size[0] + 0.2, 0.1, 1.5, WALL),
            ('wall_east', hx, 0, 0.1, size[1], 1.5, WALL),
            ('wall_west', -hx, 0, 0.1, size[1], 1.5, WALL)]


def write_sdf(name, spec):
    with open(os.path.join(SRC, 'duopal_gazebo', 'worlds', 'duopal_room.sdf')) as f:
        header = f.read().split('<model name="wall_north">')[0].rstrip(' ')
    out = header.replace('<world name="duopal_room">', f'<world name="duopal_{name}">')
    out += ''.join(box_model(*b) for b in walls(spec['size']) + spec['boxes'])
    for i, (station, (x, y)) in enumerate(spec['stations'].items()):
        out += include('panel_stand' if i == 0 else f'panel_stand_{station}', 'panel_stand', x, y)
        for k, (side, yaw) in enumerate(((-0.301, 3.14159265), (0.301, 0.0))):
            ident = 2 * i + k
            out += include(f'aruco_marker_{ident}', f'aruco_marker_{ident}',
                           round(x + side, 3), y, 0.365, yaw)
    out += '  </world>\n</sdf>\n'
    with open(os.path.join(SRC, 'duopal_gazebo', 'worlds', f'duopal_{name}.sdf'), 'w') as f:
        f.write(out)


def write_config(name, spec):
    stations = ''.join(f'  {s}: [{x}, {y}, 0.0]\n' for s, (x, y) in spec['stations'].items())
    slots = ''.join(f'  {ns}: [{x}, {y}, {yaw}]\n' for ns, (x, y, yaw) in SLOTS.items())
    gaps = ''.join(f'  - {{x: {x}, y: {round((a + b) / 2, 3)}, width: {round(b - a, 3)}}}\n'
                   for x, a, b in spec['gaps'])
    markers = ''.join(f'  {s}: {{{2 * i}: [-0.301, 0.0, 3.14159265], {2 * i + 1}: [0.301, 0.0, 0.0]}}\n'
                      for i, s in enumerate(spec['stations']))
    a = spec['stations']['a']
    spawn = ''.join(f'  {ns}: [{a[0] + x}, {a[1] + y}, {yaw}]\n'
                    for ns, (x, y, yaw) in SLOTS.items())
    with open(os.path.join(SRC, 'duopal_bringup', 'config', f'{name}.yaml'), 'w') as f:
        f.write(f'''# Geometry of duopal_{name}.sdf, written by make_station_world.py.
size: [{spec['size'][0]}, {spec['size'][1]}]
panel_z: 0.755
stations:
{stations}station_leg: [0.0, 1.5, 0.0]
slots:
{slots}markers:
  dictionary: DICT_4X4_50
  size: 0.20
  plate: 0.25
  z: 0.365
{markers}gaps:{' []' if not spec['gaps'] else ''}
{gaps}spawn_poses:
{spawn}''')


def write_zones(name, spec):
    out = '# Narrow corridors and station slots (map frame), written by make_station_world.py.\n'
    out += 'corridors:\n' if spec['gaps'] else 'corridors: []\n'
    for i, (x, a, b) in enumerate(spec['gaps']):
        x0, x1, y0, y1 = [round(v, 3) for v in (x - 0.3, x + 0.3, a - 0.05, b + 0.05)]
        out += (f'  - name: gap_{i + 1}\n'
                f'    polygon: [[{x0}, {y0}], [{x1}, {y0}], [{x1}, {y1}], [{x0}, {y1}]]\n'
                f'    entrances: [[[{x0}, {y0}], [{x0}, {y1}]], [[{x1}, {y0}], [{x1}, {y1}]]]\n')
    out += 'slots:\n'
    for station, (sx, sy) in spec['stations'].items():
        for ns, (dx, dy, _) in SLOTS.items():
            x0, x1, y0, y1 = [round(v, 3) for v in (sx + dx - 0.46, sx + dx + 0.46,
                                                    sy + dy - 0.35, sy + dy + 0.35)]
            out += (f'  - {{owner: {ns}, station: {station}, polygon: '
                    f'[[{x0}, {y0}], [{x1}, {y0}], [{x1}, {y1}], [{x0}, {y1}]]}}\n')
    with open(os.path.join(SRC, 'duopal_bringup', 'config', f'zones_duopal_{name}.yaml'), 'w') as f:
        f.write(out)


def write_map(name, spec):
    ox, oy = -spec['size'][0] / 2 - 0.5, -spec['size'][1] / 2 - 0.5
    width, height = [int(round((s + 1.0) / RESOLUTION)) for s in spec['size']]
    boxes = [b[1:5] for b in walls(spec['size']) + spec['boxes']]
    boxes += [(x, y, *STAND) for x, y in spec['stations'].values()]
    rows = bytearray()
    for row in range(height):
        y = oy + (height - row - 0.5) * RESOLUTION
        for col in range(width):
            x = ox + (col + 0.5) * RESOLUTION
            if any(abs(x - bx) <= sx / 2 and abs(y - by) <= sy / 2 for bx, by, sx, sy in boxes):
                rows.append(0)
            elif abs(x) < spec['size'][0] / 2 and abs(y) < spec['size'][1] / 2:
                rows.append(254)
            else:
                rows.append(205)
    maps = os.path.join(SRC, 'duopal_bringup', 'maps')
    with open(os.path.join(maps, f'duopal_{name}.pgm'), 'wb') as f:
        f.write(f'P5\n{width} {height}\n255\n'.encode() + bytes(rows))
    with open(os.path.join(maps, f'duopal_{name}.yaml'), 'w') as f:
        f.write(f'image: duopal_{name}.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
                f'origin: [{ox}, {oy}, 0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n')


if __name__ == '__main__':
    for world, description in WORLDS.items():
        write_sdf(world, description)
        write_config(world, description)
        write_zones(world, description)
        write_map(world, description)
        print(f'duopal_{world} written')
