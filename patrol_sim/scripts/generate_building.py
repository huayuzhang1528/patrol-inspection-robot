#!/usr/bin/env python3
"""Write the Gazebo worlds and the matching occupancy map from one description.

Run it after changing the building:  python3 scripts/generate_building.py
Lengths are in meters. The robot starts at the origin, facing +x.
"""
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
WALL_HEIGHT = 1.0
THICKNESS = 0.1
RESOLUTION = 0.05

# name: (x_min, y_min, x_max, y_max), center lines
WALLS = {
    'wall_south': (-2, -2, 14, -2),
    'wall_north': (-2, 8, 14, 8),
    'wall_west': (-2, -2, -2, 8),
    'wall_east': (14, -2, 14, 8),
    'wall_split_ab': (4, 2, 4, 8),
    'wall_split_bc': (9, 2, 9, 8),
    # The hall wall, with a doorway 1.4 m wide into each room.
    'wall_hall_1': (-2, 2, 0.3, 2),
    'wall_hall_2': (1.7, 2, 5.8, 2),
    'wall_hall_3': (7.2, 2, 10.8, 2),
    'wall_hall_4': (12.2, 2, 14, 2),
}
DOORS = {'a': 1.0, 'b': 6.5, 'c': 11.5}  # x of the middle of each doorway

# name: (x, y, size x, size y, height, color)
OBJECTS = {
    'fire_extinguisher': (7.4, 1.7, 0.16, 0.16, 0.5, '0.8 0.1 0.1'),
    'person': (7.0, 3.4, 0.4, 0.3, 1.7, '0.2 0.3 0.8'),  # in room b, behind the door
    'crate': (11.5, 5.4, 0.5, 0.5, 0.5, '0.6 0.4 0.2'),
    'spill': (1.6, 5.6, 0.5, 0.4, 0.01, '0.1 0.5 0.6'),  # flat, the lidar misses it
}
PALLET = {'pallet': (3.4, 0.2, 0.6, 1.0, 0.5, '0.7 0.6 0.3')}

WORLDS = {
    'normal': (['b'], OBJECTS),
    'hall_blocked': (['b'], OBJECTS | PALLET),
    'doors_changed': (['c'], OBJECTS),
}


def box(name, x, y, sx, sy, height, color):
    geometry = f'<geometry><box><size>{sx:g} {sy:g} {height:g}</size></box></geometry>'
    return f'''
    <model name="{name}">
      <static>true</static>
      <pose>{x:g} {y:g} {height / 2:g} 0 0 0</pose>
      <link name="link">
        <collision name="collision">{geometry}</collision>
        <visual name="visual">{geometry}
          <material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>
        </visual>
      </link>
    </model>'''


def wall(name, x0, y0, x1, y1):
    return box(name, (x0 + x1) / 2, (y0 + y1) / 2, x1 - x0 + THICKNESS, y1 - y0 + THICKNESS,
               WALL_HEIGHT, '0.7 0.7 0.7')


def world(closed_doors, objects):
    models = [wall(name, *ends) for name, ends in WALLS.items()]
    models += [box(f'door_{d}', DOORS[d], 2, 1.4, 0.06, WALL_HEIGHT, '0.7 0.2 0.1')
               for d in closed_doors]
    models += [box(name, *values) for name, values in objects.items()]
    systems = '\n'.join(
        f'    <plugin filename="gz-sim-{file}-system" name="gz::sim::systems::{name}">{extra}</plugin>'
        for file, name, extra in [
            ('physics', 'Physics', ''),
            ('user-commands', 'UserCommands', ''),
            ('scene-broadcaster', 'SceneBroadcaster', ''),
            ('sensors', 'Sensors', '<render_engine>ogre2</render_engine>'),
            ('logical-camera', 'LogicalCamera', '')])
    return f'''<?xml version="1.0"?>
<!-- Written by scripts/generate_building.py -->
<sdf version="1.10">
  <world name="building">
    <physics name="step" type="ignored">
      <max_step_size>0.004</max_step_size>
      <real_time_factor>1.0</real_time_factor>
    </physics>
{systems}
    <light type="directional" name="sun">
      <pose>0 0 10 0 0 0</pose>
      <direction>-0.3 0.2 -0.9</direction>
      <diffuse>0.9 0.9 0.9 1</diffuse>
    </light>
    <model name="floor">
      <static>true</static>
      <link name="link">
        <collision name="collision">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
        </collision>
        <visual name="visual">
          <geometry><plane><normal>0 0 1</normal><size>40 40</size></plane></geometry>
          <material><ambient>0.9 0.9 0.9</ambient><diffuse>0.9 0.9 0.9</diffuse></material>
        </visual>
      </link>
    </model>{''.join(models)}
    <include>
      <uri>model://patrol_robot</uri>
      <pose>0 0 0.001 0 0 0</pose>
    </include>
  </world>
</sdf>
'''


def write_map():
    """Walls only: doors and objects are for the robot to find."""
    x_min, y_min, x_max, y_max = -2.5, -2.5, 14.5, 8.5
    width = round((x_max - x_min) / RESOLUTION)
    height = round((y_max - y_min) / RESOLUTION)
    rows = []
    for row in range(height):  # the image starts at the top, y_max
        y = y_max - (row + 0.5) * RESOLUTION
        line = bytearray()
        for column in range(width):
            x = x_min + (column + 0.5) * RESOLUTION
            inside = -2 < x < 14 and -2 < y < 8
            occupied = any(x0 - THICKNESS / 2 <= x <= x1 + THICKNESS / 2 and
                           y0 - THICKNESS / 2 <= y <= y1 + THICKNESS / 2
                           for x0, y0, x1, y1 in WALLS.values())
            line.append(0 if occupied else 254 if inside else 205)
        rows.append(bytes(line))
    (ROOT / 'maps/building.pgm').write_bytes(b'P5\n%d %d\n255\n' % (width, height) + b''.join(rows))
    (ROOT / 'maps/building.yaml').write_text(
        f'image: building.pgm\nmode: trinary\nresolution: {RESOLUTION}\n'
        f'origin: [{x_min}, {y_min}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n',
        newline='\n')


if __name__ == '__main__':
    for world_name, (closed, things) in WORLDS.items():
        (ROOT / f'worlds/{world_name}.sdf').write_text(world(closed, things), newline='\n')
    write_map()
