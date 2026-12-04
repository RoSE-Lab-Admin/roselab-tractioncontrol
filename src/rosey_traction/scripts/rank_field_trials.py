#!/usr/bin/env python3
"""rank_field_trials.py: score the lab's raw field trials for data quality (Phase 5d).

    rank_field_trials.py --source-dir DIR [--out ~/mobility_data/field_quality.csv]

Finds Trial_<v>cm_<radius>radius_<slope>slope_Trial<i>_<date>_... folders under DIR (same rules
and --exclude-regex as fetch_mobility_data.py --layout field) and reads the motor, mocap and IMU
data: the raw CSVs in results*/ (*enc_telem*.csv, *_pose.csv, *imu.csv) when present, otherwise
the motor_bag, mocap_bag and imu_bag MCAPs (needs the ROS 2 environment for rosbag2_py; never the
cameras or lidar). Writes one row per trial with the metrics, a pass/fail and a score (lower is
cleaner). fetch_mobility_data.py --rank-csv uses it to pick the cleanest trials.

Wheel order is the MotorData message's own: 1 front left, 2 back left, 3 front right, 4 back
right (comments in the schema embedded in the bags).

Motion window: motor samples where the mean |wheel speed| is above 20% of its 90th percentile,
first to last. Steady window: the middle 60% of it. Metrics, over the motion or steady window:
  motion_s           length of the motion window [s]
  motor_gap_s        largest gap between motor samples [s] (10 Hz nominal)
  frozen_frac        steady samples whose four encoder counts equal the previous sample's
  dead_wheel         a wheel's mean |speed| below 30% of the median wheel (steady)
  wheel_spread       straight: (max - min) / mean of the four wheel speeds; turning: worst
                     front-back difference on one side (1-2 left, 3-4 right) / mean (steady)
  zero_current_frac  worst wheel's fraction of steady samples with current exactly 0
  mocap_cov          1 - (time in mocap gaps over 50 ms) / motion window
  mocap_gap_s        largest mocap gap [s]
  mocap_jumps        mocap steps over 3 cm within 20 ms (marker swaps)
  imu_gap_s          largest IMU gap [s]
  lateral_rms_m      straight only: RMS distance of the steady mocap track from its best line
  yaw_change_deg     straight only: heading change over the motion window, from the mocap
                     orientation (yaw about world z, mean of the first and last 10%)
  speed_cv           mocap speed in 1 s bins over the steady window: std / mean
Fails (ok = 0): a stream missing or unreadable, motion_s < 15, mocap frozen (no body motion),
dead_wheel, mocap_cov < 0.9, motor_gap_s > 1, imu_gap_s > 1, mocap_jumps > 10,
zero_current_frac > 0.5 (current unusable for the estimator), straight with lateral_rms_m > 0.05 or yaw_change_deg > 20.
Score (passing trials): 10 (1 - mocap_cov) + motor_gap_s + 2 frozen_frac + wheel_spread
+ 2 zero_current_frac + 0.1 mocap_jumps + speed_cv (not for turns in place, radius 0)
+ (straight) lateral_rms_m / 0.02.
These are screening heuristics for picking clean runs, not a judgement of the physics: slip and
stalls on steep slopes are real data and are not penalized.
"""

import argparse
import csv
import glob
import math
import os
import re
import sys

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fetch_mobility_data as fm  # noqa: E402

FIELDS = ['trial', 'path', 'speed_cm_s', 'radius', 'slope_deg', 'kind', 'source', 'ok', 'reasons',
          'score',
          'motion_s', 'motor_gap_s', 'frozen_frac', 'dead_wheel', 'wheel_spread',
          'zero_current_frac', 'mocap_cov', 'mocap_gap_s', 'mocap_jumps', 'imu_gap_s',
          'lateral_rms_m', 'yaw_change_deg', 'speed_cv']


def find_csv(trial_dir, pattern):
    """First CSV matching pattern under results*/, preferring raw_data and results_unedited."""
    hits = []
    for res in sorted(glob.glob(os.path.join(trial_dir, 'results*'))):
        hits += glob.glob(os.path.join(res, '**', pattern), recursive=True)
    hits.sort(key=lambda p: (0 if 'raw_data' in p else 1 if 'unedited' in p else 2, p))
    return hits[0] if hits else None


def load(path, cols):
    """stamp [s] and the named columns as float arrays."""
    with open(path, newline='') as f:
        r = csv.reader(f)
        head = next(r)
        idx = [head.index('stamp_ns')] + [head.index(c) for c in cols]
        rows = []
        for row in r:
            try:
                rows.append([float(row[i]) for i in idx])
            except (ValueError, IndexError):
                continue
    a = np.array(rows, dtype=float).reshape(-1, len(idx))
    a[:, 0] *= 1e-9
    return a


def max_gap(t, a=None, b=None):
    if a is not None:
        t = t[(t >= a) & (t <= b)]
    return float(np.max(np.diff(t))) if len(t) > 1 else math.inf


def read_bag(bag_dir):
    """[(log time [s], serialized bytes)] from a rosbag2 MCAP folder."""
    import rosbag2_py
    r = rosbag2_py.SequentialReader()
    r.open(rosbag2_py.StorageOptions(uri=bag_dir, storage_id='mcap'),
           rosbag2_py.ConverterOptions('', ''))
    out = []
    while r.has_next():
        _, data, t = r.read_next()
        out.append((t * 1e-9, data))
    return out


def load_bags(trial_dir):
    """Same arrays as the CSV path, from motor_bag, mocap_bag and imu_bag."""
    import struct
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    # rover_interfaces/msg/MotorData: 12 int32 (enc1..4, vel1..4, m1..4current), no header;
    # 4-byte CDR encapsulation header first.
    mot = [[t] + list(struct.unpack('<12i', d[4:52]))
           for t, d in read_bag(os.path.join(trial_dir, 'motor_bag'))]
    poz = []
    for t, d in read_bag(os.path.join(trial_dir, 'mocap_bag')):
        p = deserialize_message(d, PoseStamped).pose
        poz.append([t, p.position.x, p.position.y, p.position.z, p.orientation.x,
                    p.orientation.y, p.orientation.z, p.orientation.w])
    imu = [[t, deserialize_message(d, Imu).angular_velocity.z]
           for t, d in read_bag(os.path.join(trial_dir, 'imu_bag'))]
    return (np.array(mot, float).reshape(-1, 13), np.array(poz, float).reshape(-1, 8),
            np.array(imu, float).reshape(-1, 2))


def bags_present(trial_dir):
    return all(glob.glob(os.path.join(trial_dir, b, '*.mcap')) for b in fm.FIELD_BAGS)


def score_trial(trial_dir, straight, in_place=False):
    m = {}
    reasons = []
    paths = {k: find_csv(trial_dir, p) for k, p in
             (('motor', '*enc_telem*.csv'), ('mocap', '*_pose.csv'), ('imu', '*imu.csv'))}
    try:
        if all(paths.values()):
            m['source'] = 'csv'
            mot = load(paths['motor'], [f'enc{i}' for i in range(1, 5)] +
                       [f'vel{i}' for i in range(1, 5)] + [f'm{i}current' for i in range(1, 5)])
            poz = load(paths['mocap'], ['pose.position.x', 'pose.position.y', 'pose.position.z',
                                        'pose.orientation.x', 'pose.orientation.y',
                                        'pose.orientation.z', 'pose.orientation.w'])
            imu = load(paths['imu'], ['angular_velocity.z'])
        elif bags_present(trial_dir):
            m['source'] = 'bags'
            mot, poz, imu = load_bags(trial_dir)
        else:
            return m, ['no data (csv or bags) yet']
    except ImportError as e:
        return m, [f'bags need the ROS 2 environment ({e})']
    except Exception as e:  # noqa: BLE001  any unreadable file fails this trial only
        return m, [f'unreadable: {type(e).__name__}: {e}']
    if len(mot) < 20 or len(poz) < 20 or len(imu) < 20:
        return m, ['too few samples']

    t, enc, vel, cur = mot[:, 0], mot[:, 1:5], np.abs(mot[:, 5:9]), mot[:, 9:13]
    mean_v = vel.mean(axis=1)
    thr = 0.2 * np.percentile(mean_v, 90)
    moving = np.nonzero(mean_v > thr)[0] if thr > 0 else np.array([], int)
    if len(moving) < 10:
        return m, ['rover never moves']
    ta, tb = t[moving[0]], t[moving[-1]]
    m['motion_s'] = tb - ta
    sa, sb = ta + 0.2 * (tb - ta), tb - 0.2 * (tb - ta)
    s = (t >= sa) & (t <= sb)
    m['motor_gap_s'] = max_gap(t, ta, tb)
    es = enc[s]
    m['frozen_frac'] = float(np.mean(np.all(es[1:] == es[:-1], axis=1))) if len(es) > 1 else 1.0
    w = vel[s].mean(axis=0)
    m['dead_wheel'] = int(bool(np.min(w) < 0.3 * np.median(w)))
    if straight:
        m['wheel_spread'] = float((w.max() - w.min()) / w.mean()) if w.mean() > 0 else math.inf
    else:  # MotorData order 1 FL, 2 BL, 3 FR, 4 BR: compare front and back on each side
        m['wheel_spread'] = float(max(abs(w[0] - w[1]), abs(w[2] - w[3])) / w.mean())
    m['zero_current_frac'] = float(np.max(np.mean(cur[s] == 0, axis=0)))

    tp, xyz, q = poz[:, 0], poz[:, 1:4], poz[:, 4:8]
    win = (tp >= ta) & (tp <= tb)
    dt = np.diff(tp[win])
    m['mocap_cov'] = float(1 - np.sum(np.clip(dt - 0.05, 0, None)) / (tb - ta)) if len(dt) else 0.0
    m['mocap_gap_s'] = max_gap(tp, ta, tb)
    step = np.linalg.norm(np.diff(xyz, axis=0), axis=1)
    m['mocap_jumps'] = int(np.sum((step > 0.03) & (np.diff(tp) < 0.02)))
    m['imu_gap_s'] = max_gap(imu[:, 0], ta, tb)

    ps = (tp >= sa) & (tp <= sb)
    xy = xyz[ps, :2]
    if len(xy) > 10:
        c = xy - xy.mean(axis=0)
        _, sv, vt = np.linalg.svd(c, full_matrices=False)
        if straight:
            m['lateral_rms_m'] = float(np.sqrt(np.mean((c @ vt[1]) ** 2)))
            qx, qy, qz, qw = q[win].T
            yaw = np.unwrap(np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy ** 2 + qz ** 2)))
            k = max(1, len(yaw) // 10)
            m['yaw_change_deg'] = abs(math.degrees(np.mean(yaw[-k:]) - np.mean(yaw[:k])))
        bins = np.arange(sa, sb, 1.0)
        sp = []
        for b0 in bins:
            j = (tp >= b0) & (tp < b0 + 1.0)
            if np.sum(j) > 5:
                p = xyz[j]
                sp.append(np.sum(np.linalg.norm(np.diff(p, axis=0), axis=1)) / 1.0)
        sp = np.array(sp)
        m['speed_cv'] = float(sp.std() / sp.mean()) if len(sp) > 2 and sp.mean() > 0 else math.inf
    else:
        reasons.append('no mocap in steady window')

    if in_place:
        m['speed_cv'] = 0.0  # little translation when turning in place: speed CV means nothing
    if not all(math.isfinite(m.get(k, 0)) for k in ('speed_cv', 'wheel_spread')):
        frozen = not math.isfinite(m.get('speed_cv', 0))
        reasons.append('mocap frozen (stall or lost tracking)' if frozen else 'wheels not turning')
    if m['motion_s'] < 15:
        reasons.append('short run')
    if m['dead_wheel']:
        reasons.append('dead wheel')
    if m['mocap_cov'] < 0.9:
        reasons.append('mocap gaps')
    if m['mocap_jumps'] > 10:
        reasons.append('mocap jumps')
    if m['motor_gap_s'] > 1:
        reasons.append('motor gap')
    if m['imu_gap_s'] > 1:
        reasons.append('imu gap')
    if m['zero_current_frac'] > 0.5:
        reasons.append('current zero')
    if straight and m.get('lateral_rms_m', 0) > 0.05:
        reasons.append('not straight')
    if straight and m.get('yaw_change_deg', 0) > 20:
        reasons.append('heading drift')
    return m, reasons


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('--source-dir', required=True)
    ap.add_argument('--out', default='~/mobility_data/field_quality.csv')
    ap.add_argument('--exclude-regex', default=fm.FIELD_EXCLUDE)
    ap.add_argument('--straight-regex', default=r'(?i)inf|\+inf|-1|-1\.0|999|999\.0|straight')
    args = ap.parse_args()
    root = os.path.expanduser(args.source_dir)
    out = os.path.expanduser(args.out)
    trials = fm.field_trials(root, args.exclude_regex)
    rows, nok = [], 0
    for i, (rel, mt) in enumerate(trials, 1):
        straight = fm.is_straight(mt['radius'], args.straight_regex)
        d = os.path.join(root, rel)
        if not glob.glob(os.path.join(d, 'results*')) and not bags_present(d):
            continue  # not synced or never processed: not ranked
        try:
            in_place = not straight and float(mt['radius']) == 0.0
        except ValueError:
            in_place = False
        m, reasons = score_trial(d, straight, in_place)
        ok = not reasons
        score = ''
        if ok:
            nok += 1
            score = (10 * (1 - m['mocap_cov']) + m['motor_gap_s'] + 2 * m['frozen_frac'] +
                     m['wheel_spread'] + 2 * m['zero_current_frac'] + 0.1 * m['mocap_jumps'] +
                     m['speed_cv'] + (m['lateral_rms_m'] / 0.02 if straight else 0.0))
        row = {'trial': mt.group(0), 'path': rel, 'speed_cm_s': mt['speed'],
               'radius': mt['radius'], 'slope_deg': mt['slope'],
               'kind': 'straight' if straight else 'turning', 'ok': int(ok),
               'reasons': '; '.join(reasons), 'score': f'{score:.3f}' if ok else ''}
        row['source'] = m.get('source', '')
        for k in FIELDS[10:]:
            v = m.get(k, '')
            row[k] = f'{v:.4g}' if isinstance(v, float) else v
        rows.append(row)
        print(f'[{i}/{len(trials)}] {mt.group(0)}: '
              + (f'ok, score {score:.2f}' if ok else ', '.join(reasons)), flush=True)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=FIELDS)
        wr.writeheader()
        wr.writerows(rows)
    print(f'{len(rows)} trials ranked, {nok} pass: {out}')


if __name__ == '__main__':
    main()
