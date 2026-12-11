#!/usr/bin/env python3
"""urdf_mass_props.py: total mass, COM and wheel geometry of the rover from its URDF.

    urdf_mass_props.py [--urdf FILE] [--root base_footprint] [--check traction.yaml]

Sums every link's mass and inertial origin in the root frame (base_footprint: the ground plane
under the wheels, x forward), finds the four wheel joints, and prints mass, COM, wheel centers,
wheelbase, track, axle height and the static front/rear split.

The URDF is read directly when it uses no xacro features beyond the namespace; otherwise it is
expanded with `xacro` first (must be on PATH).

--check FILE: compare with the vehicles.fitrosey_urdf preset in traction.yaml (mass within 0.01 kg,
lengths within 1 mm) and exit 1 on a mismatch. software_urdf_vehicle runs this, so a URDF change
cannot leave the preset stale.
"""

import argparse
import math
import os
import re
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_URDF = os.path.normpath(os.path.join(
    HERE, '..', '..', 'rosey_description', 'description', 'robot',
    'roseybot_description.urdf.xacro'))
WHEELS = ['front_left_wheel_joint', 'front_right_wheel_joint',
          'back_left_wheel_joint', 'back_right_wheel_joint']
MASS_TOL = 0.01    # kg
LENGTH_TOL = 1e-3  # m
G = 9.81


def load_urdf(path):
    text = open(path).read()
    if re.search(r'<xacro:|\$\{|\$\(', text):
        exe = shutil.which('xacro')
        if not exe:
            sys.exit(f'{path} uses xacro features and xacro is not on PATH')
        text = subprocess.run([exe, path], check=True, capture_output=True, text=True).stdout
    return ET.fromstring(text)


def rpy_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), \
        math.sin(y)
    # URDF: R = Rz(yaw) Ry(pitch) Rx(roll)
    return [[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
            [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
            [-sp, cp * sr, cp * cr]]


def matmul(a, b):
    return [[sum(a[i][k] * b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def apply(t, v):
    rot, pos = t
    return [sum(rot[i][k] * v[k] for k in range(3)) + pos[i] for i in range(3)]


def compose(t1, t2):
    return matmul(t1[0], t2[0]), apply(t1, t2[1])


def origin(el):
    o = el.find('origin') if el is not None else None
    xyz = [float(v) for v in (o.get('xyz', '0 0 0') if o is not None else '0 0 0').split()]
    rpy = [float(v) for v in (o.get('rpy', '0 0 0') if o is not None else '0 0 0').split()]
    return rpy_matrix(*rpy), xyz


def mass_props(robot, root):
    """(links, joints_world): link -> (mass, com in root); joint -> child frame origin in root."""
    children = {}
    for j in robot.findall('joint'):
        children.setdefault(j.find('parent').get('link'), []).append(j)
    frames = {root: ([[1, 0, 0], [0, 1, 0], [0, 0, 1]], [0.0, 0.0, 0.0])}
    joint_pos = {}
    stack = [root]
    while stack:
        parent = stack.pop()
        for j in children.get(parent, []):
            child = j.find('child').get('link')
            frames[child] = compose(frames[parent], origin(j))   # joints at zero position
            joint_pos[j.get('name')] = frames[child][1]
            stack.append(child)
    links = {}
    for link in robot.findall('link'):
        inertial = link.find('inertial')
        name = link.get('name')
        if inertial is None or inertial.find('mass') is None:
            continue
        if name not in frames:
            sys.exit(f'link {name} is not connected to {root}')
        m = float(inertial.find('mass').get('value'))
        links[name] = (m, apply(frames[name], origin(inertial)[1]))
    return links, joint_pos


def geometry(robot, root):
    links, joints = mass_props(robot, root)
    missing = [w for w in WHEELS if w not in joints]
    if missing:
        sys.exit(f'wheel joints not found: {missing}')
    m = sum(v[0] for v in links.values())
    com = [sum(v[0] * v[1][i] for v in links.values()) / m for i in range(3)]
    w = {n: joints[n] for n in WHEELS}
    x_front = (w['front_left_wheel_joint'][0] + w['front_right_wheel_joint'][0]) / 2
    x_rear = (w['back_left_wheel_joint'][0] + w['back_right_wheel_joint'][0]) / 2
    y_left = (w['front_left_wheel_joint'][1] + w['back_left_wheel_joint'][1]) / 2
    y_right = (w['front_right_wheel_joint'][1] + w['back_right_wheel_joint'][1]) / 2
    axle_z = sum(p[2] for p in w.values()) / 4
    L = x_front - x_rear
    a_r = com[0] - x_rear
    a_f = x_front - com[0]
    return {
        'links': links, 'wheels': w, 'mass': m, 'com': com,
        'com_x_from_mid': com[0] - (x_front + x_rear) / 2,
        'wheelbase': L, 'track': y_left - y_right, 'axle_z': axle_z,
        'a_r': a_r, 'a_f': a_f, 'front_share': a_r / L,
        'front_wheel_n': m * G * a_r / L / 2, 'rear_wheel_n': m * G * a_f / L / 2,
    }


def report(g, path, root):
    print(f'URDF: {path} (frame {root})')
    print(f'  total mass              {g["mass"]:.3f} kg  ({len(g["links"])} links with mass)')
    c = g['com']
    print(f'  COM                     x {c[0]:+.4f}  y {c[1]:+.4f}  z {c[2]:.4f} m'
          f'  (x from axle midpoint {g["com_x_from_mid"]:+.4f})')
    for n, p in g['wheels'].items():
        print(f'  {n:24s}x {p[0]:+.4f}  y {p[1]:+.5f}  z {p[2]:.4f} m')
    print(f'  wheelbase (axle to axle) {g["wheelbase"]:.4f} m')
    print(f'  track (wheel centers)   {g["track"]:.4f} m')
    print(f'  axle height (radius)    {g["axle_z"]:.4f} m')
    print(f'  COM ahead of rear axle  {g["a_r"]:.4f} m, behind front axle {g["a_f"]:.4f} m')
    print(f'  static front share      {g["front_share"]:.3f}: front wheels '
          f'{g["front_wheel_n"]:.1f} N each, rear {g["rear_wheel_n"]:.1f} N '
          f'(equal split {g["mass"] * G / 4:.1f} N)')
    heavy = sorted(g['links'].items(), key=lambda kv: -kv[1][0])[:6]
    print('  heaviest links          ' +
          ', '.join(f'{n} {v[0]:.2f} kg' for n, v in heavy))


def check(g, yaml_path):
    import yaml   # only needed for --check
    doc = yaml.safe_load(open(yaml_path))
    params = doc['traction_node']['ros__parameters']
    v = params['vehicles']['fitrosey_urdf']
    want = {
        'mass_kg': (g['mass'], MASS_TOL),
        'wheel_r': (g['axle_z'], LENGTH_TOL),
        'wheelbase_m': (g['wheelbase'], LENGTH_TOL),
        'com_x_from_rear_axle_m': (g['a_r'], LENGTH_TOL),
        'com_height_m': (g['com'][2], LENGTH_TOL),
    }
    bad = []
    for key, (urdf_value, tol) in want.items():
        got = float(v[key])
        ok = abs(got - urdf_value) <= tol
        print(f'  {key:24s} yaml {got:.4f}  urdf {urdf_value:.4f}  {"ok" if ok else "MISMATCH"}')
        if not ok:
            bad.append(key)
    if bad:
        print(f'vehicles.fitrosey_urdf in {yaml_path} disagrees with the URDF: {", ".join(bad)}')
        return 1
    print('vehicles.fitrosey_urdf matches the URDF')
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--urdf', default=DEFAULT_URDF)
    ap.add_argument('--root', default='base_footprint')
    ap.add_argument('--check', metavar='TRACTION_YAML')
    args = ap.parse_args()
    g = geometry(load_urdf(args.urdf), args.root)
    report(g, args.urdf, args.root)
    if args.check:
        sys.exit(check(g, args.check))


if __name__ == '__main__':
    main()
