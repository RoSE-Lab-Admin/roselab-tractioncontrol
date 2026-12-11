#!/usr/bin/env python3
"""check_wheel_sharing.py: how do the four wheels share the torque on straight driving?

    ros2 run rosey_traction check_wheel_sharing.py <bag> [--cmd-topic /cmd_vel]
        [--rear-load-frac 0.5]

Reads /dynamic_joint_states and the joystick command from a recorded run on the ground (a
monitor-mode run from record_run.sh is ideal) and looks only at straight forward driving
(linear.x > 0.02 m/s, |angular.z| < 0.05 rad/s, every wheel above 0.5 rad/s). It reports, per
wheel: the median current, how often the current is against the motion (the wheel brakes), and
the wheel's speed relative to the mean of the four; and the rear axle's share of the total
current next to its share of the weight.

Why: the controller compares each wheel's torque with a limit set by that wheel's load. In the
2026 teleop runs the rear wheels carried most of the current although they carry less weight
(50% for Rosey 1 as documented, before its rear mast camera), the front wheels often braked, and 99% of the over-limit
moments were on the rear joints. Run this before and after any change (wiring, centre of mass,
speed-controller gains) to see whether the sharing moved.

What it cannot tell: whether the wiring is right. A RoboClaw channel whose motor and encoder
belong to different wheels, and correct wiring with the speed loops of two wheels on one side
pushing against each other through the ground, give the same pattern in driving data: each
wheel's current follows the other wheel's speed on its side more than its own. The correlation
table is printed for reference only. The wiring is checked on the bench (PI_GUIDE.md Steps 9 and 10).

--rear-load-frac: the rear axle's share of the weight. Default 0.5 (Rosey 1, centre of mass
centred lengthwise, without its mast camera); use the value from weighing each axle (Step 9b, W0).
"""

import argparse
import os
import sys

import numpy as np

JOINTS = ['front_left_wheel_joint', 'front_right_wheel_joint', 'back_left_wheel_joint',
          'back_right_wheel_joint']
SHORT = ['FL', 'FR', 'BL', 'BR']
MIN_SAMPLES = 150        # about 15 s at the 10 to 15 Hz telemetry rate


def read_bag(bag, cmd_topic):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    meta = os.path.join(bag, 'metadata.yaml')
    storage = 'mcap'
    if os.path.exists(meta) and 'sqlite3' in open(meta).read():
        storage = 'sqlite3'
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag, storage_id=storage),
           rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    for t in ('/dynamic_joint_states', cmd_topic):
        if t not in types:
            sys.exit(f'{bag}: no {t} in this bag')
    r.set_filter(rosbag2_py.StorageFilter(topics=['/dynamic_joint_states', cmd_topic]))
    djs_t = get_message(types['/dynamic_joint_states'])
    cmd_t = get_message(types[cmd_topic])
    js, cmds = [], []
    while r.has_next():
        topic, data, ts = r.read_next()
        m = deserialize_message(data, djs_t if topic == '/dynamic_joint_states' else cmd_t)
        if topic == cmd_topic:
            tw = m.twist if hasattr(m, 'twist') else m
            cmds.append((ts * 1e-9, tw.linear.x, tw.angular.z))
            continue
        row = []
        for j in JOINTS:
            if j not in m.joint_names:
                break
            iv = m.interface_values[m.joint_names.index(j)]
            v = dict(zip(iv.interface_names, iv.values))
            if 'velocity' not in v or 'current' not in v:
                break
            row += [v['velocity'], v['current']]
        if len(row) == 8:
            js.append([ts * 1e-9] + row)
    return np.array(js), np.array(cmds)


def analyze(js, cmds):
    if len(js) == 0 or len(cmds) == 0:
        return None
    t = js[:, 0]
    om = js[:, 1::2]
    cur = js[:, 2::2]
    # latest command at or before each telemetry sample, if under 0.5 s old
    idx = np.searchsorted(cmds[:, 0], t, side='right') - 1
    ok = idx >= 0
    idx = np.clip(idx, 0, len(cmds) - 1)
    fresh = ok & (t - cmds[idx, 0] < 0.5)
    lin, ang = cmds[idx, 1], cmds[idx, 2]
    m = fresh & (lin > 0.02) & (np.abs(ang) < 0.05) & (om.min(axis=1) > 0.5)
    n = int(m.sum())
    res = {'samples': n, 'enough': n >= MIN_SAMPLES}
    if n < 10:
        return res
    rel = om[m] / om[m].mean(axis=1, keepdims=True)
    c = cur[m]
    corr = np.array([[np.corrcoef(c[:, i], rel[:, j])[0, 1] for j in range(4)] for i in range(4)])
    res.update(corr=corr,
               current_median=np.median(c, axis=0),
               braking_frac=np.mean(c < -0.3, axis=0),
               rel_speed_median=np.median(rel, axis=0))
    total = c.sum(axis=1)
    res['rear_share'] = float(c[:, 2:].sum() / total.sum()) if total.sum() > 0 else float('nan')
    return res


def report(bag, res, rear_load_frac):
    print(f'bag: {bag}')
    print(f'straight forward samples: {res["samples"]}')
    if 'corr' not in res:
        print('too little straight forward driving to say anything; drive a longer straight run')
        return
    if not res['enough']:
        print(f'note: under {MIN_SAMPLES} samples (about 15 s); treat the numbers as rough')
    print('\nper wheel   median current   current < -0.3 A (braking)   speed / mean of four')
    for i in range(4):
        print(f'  {SHORT[i]:>3}     {res["current_median"][i]:8.2f} A   {res["braking_frac"][i]:16.0%}'
              f'              {res["rel_speed_median"][i]:.3f}')
    print(f'\nrear axle share of the total current: {res["rear_share"]:.0%}'
          f'   (rear share of the weight: {rear_load_frac:.0%})')
    print('  If torque followed load the two would be close. A much larger current share means the'
          '\n  rear wheels do more of the work than their load suggests, so they reach their limit'
          '\n  first (PI_GUIDE.md Steps 9, 10 and 13).')
    print('\nfor reference only (does not show the wiring, see the docstring):')
    print('correlation of each joint\'s current (rows) with each wheel\'s relative speed (columns)')
    print('         ' + ''.join(f'{s:>8}' for s in SHORT))
    for i in range(4):
        print(f'  {SHORT[i]:>5}  ' + ''.join(f'{res["corr"][i, j]:+8.2f}' for j in range(4)))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('bag')
    ap.add_argument('--cmd-topic', default='/cmd_vel')
    ap.add_argument('--rear-load-frac', type=float, default=0.5,
                    help='rear axle share of the weight (default 0.5, Rosey 1 without its mast camera)')
    a = ap.parse_args()
    js, cmds = read_bag(a.bag, a.cmd_topic)
    res = analyze(js, cmds)
    if res is None:
        sys.exit('no telemetry or no command in the bag')
    report(a.bag, res, a.rear_load_frac)


if __name__ == '__main__':
    main()
