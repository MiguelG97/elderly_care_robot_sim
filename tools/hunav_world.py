#!/usr/bin/env python3
"""
Give a converted home a HuNavSim resident who walks the same routine as the scripted one.

  python3 tools/hunav_world.py homes/guest_flat
  python3 tools/hunav_world.py homes/guest_flat --rtf 0.8

Reads the home's world (its scripted <actor name='resident'>, written by resident_routine.py)
and costmap.pgm, and writes into homes/<name>/hunav/:

  <name>_hunav.world                  the same home with a HuNav-driven actor, the Gazebo
                                      systems our worlds otherwise get from gz_server.config,
                                      HuNav's system plugin and obstacle boxes for it
  <name>_agents.yaml                  parameters for hunav_loader: the resident, its goals
  <name>_agents__agent_1_bt.xml       its behaviour tree: the scripted stops and path, looped

The resident walks the scripted actor's waypoints in the same order at the same speed, and
waits at the same stops, so scripted and HuNav runs differ only in how the resident reacts
to the robot (HuNav's social force model, 'Regular' behaviour). The behaviour tree must be
copied where hunav_agent_manager looks for it: the behavior_trees folder of the
hunav_gazebo_harmonic_wrapper source tree. Standard library only.
"""
import argparse
import math
import os
import re
import sys
import xml.etree.ElementTree as ET

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from resident_routine import ACTOR_Z, PERSON_RADIUS, SPEED, read_pgm 

AGENT_ID = 1
AGENT = 'resident'
MIN_STOP = 5.0          # s; shorter pauses between waypoints at one spot are turns on the spot
# HuNav's StopAndWaitTimerAction times its wait with the wall clock, and Gazebo runs our
# homes at about 0.7x real time on the AWS instance, so a wait of dwell x rtf wall
# seconds lasts about dwell simulated seconds. Remove once the wait uses the ROS clock.
RTF = 0.7
# The plugin keeps, for the resident, the nearest point of every box within 5 m, and lightsfm
# sums their pushes; boxes deeper inside a wall than this are never the nearest point.
OBSTACLE_BAND = 0.3
OBSTACLE_HEIGHT = 1.0
# HuNav's plugin checks every entity every update; 100 Hz is plenty for a walking person
# and keeps that loop cheap (its default, 1000, runs it every physics step).
UPDATE_RATE = 100.0
ROBOT_NAME = 'tiago'    # the model name robot_in_house.launch.py spawns

SYSTEMS = """    <plugin filename='gz-sim-physics-system' name='gz::sim::systems::Physics'>
      <engine><filename>gz-physics-dartsim-plugin</filename></engine>
    </plugin>
    <plugin filename='gz-sim-user-commands-system' name='gz::sim::systems::UserCommands'/>
    <plugin filename='gz-sim-scene-broadcaster-system' name='gz::sim::systems::SceneBroadcaster'/>
    <plugin filename='gz-sim-sensors-system' name='gz::sim::systems::Sensors'>
      <render_engine>ogre2</render_engine>
    </plugin>
    <plugin filename='gz-sim-imu-system' name='gz::sim::systems::Imu'/>
"""

ACTOR = """    <actor name='{name}'>
      <pose>{x:.3f} {y:.3f} {z} 0 0 {yaw:.4f}</pose>
      <skin>
        <filename>{mesh}</filename>
        <scale>1.0</scale>
      </skin>
      <animation name='walk'>
        <filename>{mesh}</filename>
        <scale>1.0</scale>
        <interpolate_x>true</interpolate_x>
      </animation>
    </actor>
"""

PLUGIN = """    <plugin filename='libHuNavSystemPlugin.so' name='HuNavSystemPlugin'>
      <update_rate>{rate}</update_rate>
      <robot_name>{robot}</robot_name>
      <use_gazebo_obs>true</use_gazebo_obs>
      <global_frame_to_publish>map</global_frame_to_publish>
      <use_navgoal_to_start>false</use_navgoal_to_start>
      <navgoal_topic>goal_pose</navgoal_topic>
      <ignore_models>
{ignore}      </ignore_models>
    </plugin>
"""


def read_costmap(home):
    meta = open(os.path.join(home, 'costmap.yaml')).read()
    res = float(re.search(r'resolution:\s*([\d.]+)', meta).group(1))
    x0, y0 = [float(v) for v in re.search(r'origin:\s*\[([^\]]+)\]', meta).group(1).split(',')[:2]]
    nx, ny, px = read_pgm(os.path.join(home, 'costmap.pgm'))
    return res, x0, y0, nx, ny, px


def scripted_route(world_text):
    """The scripted actor's route: [(x, y, yaw, wait_s)], one entry per distinct spot."""
    actor = re.search(r"<actor name='resident'>.*?</actor>", world_text, re.S)
    if not actor:
        raise SystemExit('No scripted resident in the world; run resident_routine.py first.')
    mesh = re.search(r'<skin>\s*<filename>([^<]+)</filename>', actor.group(0)).group(1)
    pts = [(float(t), *map(float, p.split()))
           for t, p in re.findall(r'<time>([\d.]+)</time><pose>([^<]+)</pose>', actor.group(0))]
    route, k = [], 0
    while k < len(pts):
        t, x, y, yaw = pts[k][0], pts[k][1], pts[k][2], pts[k][6]
        j = k
        while j + 1 < len(pts) and math.hypot(pts[j + 1][1] - x, pts[j + 1][2] - y) < 1e-3:
            j += 1
        wait = pts[j][0] - t
        route.append((x, y, yaw, wait if wait >= MIN_STOP else 0.0))
        k = j + 1
    # the loop ends back at its first stop, whose wait is already at the start
    if len(route) > 1 and math.hypot(route[-1][0] - route[0][0], route[-1][1] - route[0][1]) < 1e-3:
        route.pop()
    return route, mesh


def obstacle_boxes(home):
    """Axis-aligned boxes covering what costmap.pgm marks as not free, near free floor.

    HuNav's plugin only sees box, sphere and cylinder shapes, and treats boxes as axis
    aligned, so the walls (one mesh) and the turned furniture boxes are replaced for it by
    this rasterised copy of the robot's own planning map."""
    res, x0, y0, nx, ny, px = read_costmap(home)
    free = [v == 254 for v in px]
    band = int(math.ceil(OBSTACLE_BAND / res))
    near = bytearray(nx * ny)
    for k in range(nx * ny):
        if free[k]:
            x, y = k % nx, k // nx
            for yy in range(max(0, y - band), min(ny, y + band + 1)):
                for xx in range(max(0, x - band), min(nx, x + band + 1)):
                    near[yy * nx + xx] = 1
    todo = bytearray(1 if not free[k] and near[k] else 0 for k in range(nx * ny))
    boxes = []
    for y in range(ny):
        x = 0
        while x < nx:
            if not todo[y * nx + x]:
                x += 1
                continue
            x1 = x
            while x1 + 1 < nx and todo[y * nx + x1 + 1]:
                x1 += 1
            y1 = y
            while y1 + 1 < ny and all(todo[(y1 + 1) * nx + xx] for xx in range(x, x1 + 1)):
                y1 += 1
            for yy in range(y, y1 + 1):
                for xx in range(x, x1 + 1):
                    todo[yy * nx + xx] = 0
            boxes.append((x0 + (x + x1 + 1) / 2 * res, y0 + (y + y1 + 1) / 2 * res,
                          (x1 - x + 1) * res, (y1 - y + 1) * res))
            x = x1 + 1
    return boxes


def entity_names(*xml_texts):
    """Every model, link, visual, collision and light name, so the plugin ignores them."""
    names = []
    for text in xml_texts:
        root = ET.fromstring(text)
        for tag in ('world', 'model', 'link', 'visual', 'collision', 'light'):
            for el in root.iter(tag):
                n = el.get('name')
                if n and n not in names:
                    names.append(n)
    return names


def build(home, rtf=RTF):
    name = os.path.basename(os.path.normpath(home))
    text = open(os.path.join(home, f'{name}.world')).read()
    route, mesh = scripted_route(text)
    if not any(w for *_, w in route):
        raise SystemExit(f'{name}: the scripted resident never stops; nothing to copy.')
    out = os.path.join(home, 'hunav')
    os.makedirs(out, exist_ok=True)

    base = re.sub(r"\s*<actor name='resident'>.*?</actor>\n?", '\n', text, flags=re.S)
    boxes = obstacle_boxes(home)
    ignore = entity_names(base, open(os.path.join(home, 'model.sdf')).read()) + ['hunav_obstacles', 'boxes']
    obstacles = ("    <model name='hunav_obstacles'>\n      <static>true</static>\n      <link name='boxes'>\n"
                 + ''.join(f"        <collision name='obs_{i}'>\n"
                           f"          <pose>{x:.3f} {y:.3f} {OBSTACLE_HEIGHT / 2} 0 0 0</pose>\n"
                           f"          <geometry><box><size>{w:.3f} {h:.3f} {OBSTACLE_HEIGHT}</size></box></geometry>\n"
                           "          <surface><contact><collide_bitmask>0x00</collide_bitmask></contact></surface>\n"
                           "        </collision>\n"
                           for i, (x, y, w, h) in enumerate(boxes))
                 + "      </link>\n    </model>\n")
    x, y, yaw, _ = route[0]
    world = base.replace('  <world name="default">\n', '  <world name="default">\n' + SYSTEMS, 1)
    world = world.replace('  </world>', obstacles
                          + ACTOR.format(name=AGENT, x=x, y=y, z=ACTOR_Z, yaw=yaw, mesh=mesh)
                          + PLUGIN.format(rate=UPDATE_RATE, robot=ROBOT_NAME,
                                          ignore=''.join(f'        <model>{n}</model>\n' for n in ignore))
                          + '  </world>')
    if SYSTEMS not in world or 'HuNavSystemPlugin' not in world:
        raise SystemExit(f'{name}: unexpected world layout; nothing written.')
    with open(os.path.join(out, f'{name}_hunav.world'), 'w') as f:
        f.write(world)

    base_name = f'{name}_agents'
    goals = ''.join(f'      {i}:\n        x: {gx:.3f}\n        y: {gy:.3f}\n'
                    for i, (gx, gy, _, _) in enumerate(route, 1))
    with open(os.path.join(out, f'{base_name}.yaml'), 'w') as f:
        f.write(f"""hunav_loader:
  ros__parameters:
    yaml_base_name: {base_name}
    simulator: Gazebo Harmonic
    map: {name}
    publish_people: true
    global_goals:
{goals}    agents:
      - {AGENT}
    {AGENT}:
      id: {AGENT_ID}
      group_id: -1
      skin: 0
      max_vel: {SPEED}
      radius: {PERSON_RADIUS}
      goal_radius: 0.1
      cyclic_goals: true
      init_pose:
        x: {x:.3f}
        y: {y:.3f}
        z: {ACTOR_Z}
        h: {yaw:.4f}
      behavior:
        type: Regular
        configuration: 0
        goal_force_factor: 2.0
        obstacle_force_factor: 10.0
        social_force_factor: 5.0
        other_force_factor: 20.0
      goals:
""" + ''.join(f'        - {i}\n' for i in range(1, len(route) + 1)))

    steps = []
    for i, (_, _, _, wait) in enumerate(route, 1):
        if i > 1:
            steps.append(f'        <GoTo agent_id="{{id}}" goal_id="{i}" time_step="{{dt}}" tolerance="0.1"/>')
        if wait:
            steps.append(f'        <StopAndWaitTimerAction agent_id="{{id}}" wait_duration="{wait * rtf:.1f}"/>')
    steps.append('        <GoTo agent_id="{id}" goal_id="1" time_step="{dt}" tolerance="0.1"/>')
    with open(os.path.join(out, f'{base_name}__agent_{AGENT_ID}_bt.xml'), 'w') as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n'
                '<root main_tree_to_execute="DefaultTree" BTCPP_format="4">\n'
                '  <BehaviorTree ID="DefaultTree">\n'
                '    <Repeat num_cycles="-1">\n'
                '      <Sequence name="Routine">\n'
                + '\n'.join(steps) + '\n'
                '      </Sequence>\n'
                '    </Repeat>\n'
                '  </BehaviorTree>\n'
                '</root>\n')

    stops = sum(1 for *_, w in route if w)
    print(f'HuNav resident ({name}): {len(route)} goals, {stops} stops, waits of '
          f'{max(w for *_, w in route):.0f} s sim = {max(w for *_, w in route) * rtf:.0f} s wall (rtf {rtf})')
    print(f'  {len(boxes)} obstacle boxes, {len(ignore)} entities ignored; written to {out}/')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('home', help='a folder written by scan_to_world.py, e.g. homes/guest_flat')
    ap.add_argument('--rtf', type=float, default=RTF,
                    help=f'real-time factor the waits are scaled by (default {RTF})')
    args = ap.parse_args()
    build(args.home, args.rtf)


if __name__ == '__main__':
    main()
