#!/usr/bin/env python3
"""run_field_replay.py: convert old-stack field trials and replay them through the traction code.

    run_field_replay.py ROOT [ROOT ...] --out DIR [--set name=value ...] [--params traction.yaml]

For every Trial_ folder under the roots (with motor, IMU and mocap bags): field_trial_to_bag.py
writes DIR/<trial>/bag (kept between runs), then replay_bag runs on it with
vehicle=rosey_dataset_2025 and imu_orientation=standard (the dataset rover's BNO055 quaternion is
REP-103; traction.yaml's um7_enu is for the UM7 driver) plus the --set overrides and writes DIR/<trial>/<tag>/ (traction.csv,
mocap.csv, summary.txt). Then one row per trial goes into DIR/summary_<tag>.csv, from the steady
window (middle 60% of the drive):
  per wheel (FL, FR, BL, BR): omega, current, torque, load, valid fraction, median slip_est
  vehicle: mocap speed along the path, kinematic slip with r_s, 1 - v / (r_s * mean omega)
           (straight runs only: Ding 2009 Eq. 8 uses the wheel's own travel speed, which equals
           the body speed only when the rover does not yaw), path slope, min k, time limiting,
           fraction of ticks in the turn bypass
Needs the ROS 2 environment with control_msgs (ros2_control overlay) and the built replay_bag.
"""

import argparse
import csv
import glob
import json
import math
import os
import subprocess
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fetch_mobility_data as fm  # noqa: E402
import field_trial_to_bag as ftb  # noqa: E402

JOINTS = ftb.JOINTS
SHORT = ['FL', 'FR', 'BL', 'BR']


def trials_under(roots):
    out = []
    for root in roots:
        for mb in glob.glob(os.path.join(os.path.expanduser(root), '**', 'motor_bag'),
                            recursive=True):
            d = os.path.dirname(mb)
            if all(os.path.isdir(os.path.join(d, b)) for b in ('imu_bag', 'mocap_bag')):
                out.append(d)
    seen, uniq = set(), []
    for d in sorted(out):
        name = os.path.basename(d)
        if name not in seen:
            seen.add(name)
            uniq.append(d)
    return uniq


def read_csv(path):
    with open(path, newline='') as f:
        return list(csv.DictReader(f))


def summarize(info, rep_dir):
    rows = read_csv(os.path.join(rep_dir, 'traction.csv'))
    sa, sb = info['steady_s']
    # traction.csv t is from the first bag message; info times from the first motor message
    t0 = (info['start_receive_time_s'] - info['bag_start_s'])
    lo, hi = sa + t0, sb + t0
    win = [r for r in rows if lo <= float(r['t']) <= hi]
    r = {'trial': info['trial'], 'speed_m_s': info['speed_m_s'], 'slope_deg': info['slope_deg'],
         'radius_m': '' if info['radius_m'] is None else info['radius_m'],
         'cmd_angular_z': info['cmd_angular_z']}
    if not win:
        r['error'] = 'no ticks in steady window'
        return r
    f = lambda x: float(x)  # noqa: E731
    for j, s in zip(JOINTS, SHORT):
        w = [x for x in win if x['joint'] == j]
        r[f'omega_{s}'] = float(np.median([f(x['omega']) for x in w]))
        r[f'current_{s}'] = float(np.median([f(x['current']) for x in w]))
        r[f'torque_{s}'] = float(np.median([f(x['torque']) for x in w]))
        r[f'load_{s}'] = float(np.median([f(x['load']) for x in w]))
        r[f'valid_{s}'] = float(np.mean([x['valid'] == '1' for x in w]))
        se = [f(x['slip_est']) for x in w if x['valid'] == '1']
        r[f'slip_est_{s}'] = float(np.median(se)) if se else math.nan
        r[f's_max_{s}'] = float(np.median([f(x['s_max']) for x in w]))
    ticks = {}
    for x in win:
        ticks.setdefault(x['t'], x)
    tk = list(ticks.values())
    r['min_k'] = min(f(x['k']) for x in tk)
    r['limiting_frac'] = float(np.mean([x['limiting'] == '1' for x in tk]))
    r['turn_bypass_frac'] = float(np.mean([x.get('bypass_turning') == '1' for x in tk]))
    r['statuses'] = ';'.join(sorted({x['status'] for x in tk}))
    # mocap ground speed along the path, steady window
    mp = os.path.join(rep_dir, 'mocap.csv')
    if os.path.exists(mp):
        m = np.array([[f(x['t']), f(x['x']), f(x['y']), f(x['z'])] for x in read_csv(mp)])
        sel = (m[:, 0] >= lo) & (m[:, 0] <= hi)
        if np.sum(sel) > 10:
            p = m[sel]
            dur = p[-1, 0] - p[0, 0]
            disp = p[-1, 1:4] - p[0, 1:4]
            path = np.sum(np.linalg.norm(np.diff(p[:, 1:4], axis=0), axis=1))
            r['mocap_speed'] = float((np.linalg.norm(disp) if info['radius_m'] is None
                                      else path) / dur)
            r['path_slope_deg'] = float(math.degrees(math.atan2(
                disp[2], np.linalg.norm(disp[:2])))) if info['radius_m'] is None else 0.0
            om = np.mean([abs(r[f'omega_{s}']) for s in SHORT])
            r['rolling_radius_m'] = r['mocap_speed'] / om if om > 0 else math.nan
    return r


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('roots', nargs='+')
    ap.add_argument('--out', required=True)
    ap.add_argument('--params', default=os.path.join(
        os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'traction.yaml'))
    ap.add_argument('--set', action='append', default=[], help='replay_bag override name=value')
    ap.add_argument('--tag', default='replay', help='subfolder and summary name for this run')
    ap.add_argument('--replay-bag', default=None, help='replay_bag executable')
    ap.add_argument('--r-s', type=float, default=0.158, help='shearing radius for kinematic slip')
    args = ap.parse_args()

    exe = args.replay_bag
    if exe is None:
        prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'rosey_traction'], capture_output=True,
                                text=True, check=True).stdout.strip()
        exe = os.path.join(prefix, 'lib', 'rosey_traction', 'replay_bag')
    out = os.path.expanduser(args.out)
    rows = []
    for d in trials_under(args.roots):
        name = os.path.basename(d)
        tdir = os.path.join(out, name)
        bag = os.path.join(tdir, 'bag')
        try:
            if not os.path.exists(bag):
                ftb.convert(d, bag, '/imu/data', '/mocap/pose')
            with open(bag + '.json') as f:
                info = json.load(f)
            rep = os.path.join(tdir, args.tag)
            cmd = [exe, bag, '--params', os.path.abspath(args.params), '--set',
                   'vehicle=rosey_dataset_2025', '--set', 'imu_orientation=standard',
                   '--mocap-topic', '/mocap/pose', '--out', rep]
            for s in args.set:
                cmd += ['--set', s]
            res = subprocess.run(cmd, capture_output=True, text=True)
            if res.returncode != 0:
                raise RuntimeError(res.stderr.strip().splitlines()[-1] if res.stderr else
                                   f'replay_bag exit {res.returncode}')
            with open(os.path.join(rep, 'summary.txt')) as f:
                start_ns = next(int(x.split(':')[1]) for x in f
                                if x.startswith('start (bag receive time, ns)'))
            info['bag_start_s'] = start_ns * 1e-9
            r = summarize(info, rep)
            if info['radius_m'] is None and r.get('rolling_radius_m'):
                r['slip_kin_rs'] = 1.0 - r['rolling_radius_m'] / args.r_s
            r['day'] = os.path.basename(os.path.dirname(d))
            rows.append(r)
            print(f"{name}: k_min {r.get('min_k', float('nan')):.2f}, valid "
                  + ' '.join(f"{r.get('valid_' + s, 0):.2f}" for s in SHORT))
        except Exception as e:  # keep going; the summary records the error
            rows.append({'trial': name, 'error': str(e)})
            print(f'{name}: ERROR {e}')
    keys = []
    for r in rows:
        keys += [k for k in r if k not in keys]
    path = os.path.join(out, f'summary_{args.tag}.csv')
    with open(path, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    print(f'{len(rows)} trials, {sum("error" in r for r in rows)} errors: {path}')


if __name__ == '__main__':
    main()
