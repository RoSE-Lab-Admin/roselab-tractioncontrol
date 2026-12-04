#!/usr/bin/env python3
"""check_field_trials.py: measure the conventions of the old-stack field trials (Phase 5d Step 3).

    check_field_trials.py ROOT [ROOT ...] [--out ~/mobility_data/checks]

The field trials come from an older software stack, so nothing about them is taken on trust:
not the MotorData comments, not the plan's wheel order, not units, clocks or frames. Every
convention is measured from the data, per trial, and summarized per test day so a change between
days (a re-defined mocap body, a swapped cable, a new firmware scale) shows up as an offset.

Reads each Trial_ folder under the roots (CSV in results*/ or the motor, mocap and IMU bags, as
rank_field_trials.py does; bags need the ROS 2 environment). Per trial:
  timing    onset of motion (first 1 cm of travel) in motor vs mocap receive times, receive minus
            header stamp for mocap and IMU (clock offsets of the sending machines), and, for turns,
            the lag of IMU yaw rate behind mocap yaw rate (cross-correlation)
  wheels    sign of each wheel's speed in straight forward runs; for turns, which wheels pair up
            (equal speeds = same side) and which pair is inner (slower) given the mocap yaw rate,
            which gives left/right; radius sign vs turn direction
  scale     vel vs d(enc)/dt; counts per metre of mocap travel; counts per wheel revolution if the
            wheel turned at the folder speed (r = 0.1515 m); mocap speed / folder speed; rolling
            radius v / omega from the encoder rate (5281.1 counts/rev, Ayo 2026-12-03) and, on
            straight runs, kinematic slip with the shearing radius r_s = r + lambda_s h (Hopkins
            Eq. 3.10: r_s replaces r in the slip ratio of a grousered wheel)
  encoders  backward steps while driving forward, and jumps over 5x the expected step
  current   raw at rest and in the steady window, per wheel; zero fraction; as amps for 1 mA and
            10 mA steps, next to a lower bound from physics, m g sin(slope) r_s / (4 Kt) + I0
            (the shear thrust acts at r_s, Hopkins Eq. 3.3)
  mocap     travel slope from the path (atan dz / horizontal) vs the folder slope; body tilt from
            the quaternion; yaw offset = travel heading - body yaw (0 if body x is the rover's
            forward axis)
  imu       accel norm at rest (near 0 means gravity is removed); from the orientation
            quaternion, the up axis, tilt, and on slopes the forward axis (nose up on +slope);
            for turns, the gyro axis that best follows the mocap yaw rate (gain, lag), and how much
            of the mocap yaw change the integrated gyro z and the IMU yaw show (deadband check)
Writes trials.csv (one row per trial) and report.md (per-day summary) into --out.
"""

import argparse
import csv
import glob
import math
import os
import re
import sys
from collections import defaultdict

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import fetch_mobility_data as fm  # noqa: E402
import rank_field_trials as rf  # noqa: E402

G = 9.81
R_WHEEL = 0.1515
H_LUG = 0.013      # grouser height [m]
LAMBDA_S = 0.5     # lug shearing coefficient, as in config/traction.yaml and Hopkins' code
R_S = R_WHEEL + LAMBDA_S * H_LUG   # shearing radius, 0.158 m
CPR = 5281.1       # encoder counts per wheel revolution (goBILDA 188:1, confirmed by Ayo)
MASS = 16.01
KT = 1.77
I0 = 0.15
STRAIGHT_RE = r'(?i)inf|\+inf|-1|-1\.0|999|999\.0|straight'


def load_csvs(d):
    p = {k: rf.find_csv(d, pat) for k, pat in
         (('motor', '*enc_telem*.csv'), ('mocap', '*_pose.csv'), ('imu', '*imu.csv'))}
    if not all(p.values()):
        return None
    mot = rf.load(p['motor'], [f'enc{i}' for i in range(1, 5)] + [f'vel{i}' for i in range(1, 5)]
                  + [f'm{i}current' for i in range(1, 5)])
    poz = rf.load(p['mocap'], ['pose.position.x', 'pose.position.y', 'pose.position.z',
                               'pose.orientation.x', 'pose.orientation.y', 'pose.orientation.z',
                               'pose.orientation.w', 'header.stamp.sec', 'header.stamp.nanosec'])
    imu = rf.load(p['imu'], ['linear_acceleration.x', 'linear_acceleration.y',
                             'linear_acceleration.z', 'angular_velocity.x', 'angular_velocity.y',
                             'angular_velocity.z', 'header.stamp.sec', 'header.stamp.nanosec',
                             'orientation.x', 'orientation.y', 'orientation.z', 'orientation.w'])
    poz = np.column_stack([poz[:, :8], poz[:, 8] + poz[:, 9] * 1e-9])
    imu = np.column_stack([imu[:, :7], imu[:, 7] + imu[:, 8] * 1e-9, imu[:, 9:13]])
    return 'csv', mot, poz, imu


def load_bags(d):
    import struct
    from rclpy.serialization import deserialize_message
    from geometry_msgs.msg import PoseStamped
    from sensor_msgs.msg import Imu
    mot = [[t] + list(struct.unpack('<12i', b[4:52]))
           for t, b in rf.read_bag(os.path.join(d, 'motor_bag'))]
    poz, imu = [], []
    for t, b in rf.read_bag(os.path.join(d, 'mocap_bag')):
        msg = deserialize_message(b, PoseStamped)
        p, q, h = msg.pose.position, msg.pose.orientation, msg.header.stamp
        poz.append([t, p.x, p.y, p.z, q.x, q.y, q.z, q.w, h.sec + h.nanosec * 1e-9])
    for t, b in rf.read_bag(os.path.join(d, 'imu_bag')):
        msg = deserialize_message(b, Imu)
        a, w, h, o = msg.linear_acceleration, msg.angular_velocity, msg.header.stamp, msg.orientation
        imu.append([t, a.x, a.y, a.z, w.x, w.y, w.z, h.sec + h.nanosec * 1e-9, o.x, o.y, o.z, o.w])
    return ('bags', np.array(mot, float).reshape(-1, 13), np.array(poz, float).reshape(-1, 9),
            np.array(imu, float).reshape(-1, 12))


def rot(q):
    """Rotation matrix (body to world) from x, y, z, w rows; shape (n, 3, 3)."""
    x, y, z, w = q.T
    return np.stack([
        np.stack([1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)], -1),
        np.stack([2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)], -1),
        np.stack([2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)], -1)], -2)


def smooth(x, n):
    if n <= 1 or len(x) < n:
        return x
    return np.convolve(x, np.ones(n) / n, mode='same')


def onset(t, s, frac=0.5):
    """First time the signal passes frac of its 90th percentile."""
    thr = frac * np.percentile(s, 90)
    i = np.nonzero(s > thr)[0]
    return t[i[0]] if len(i) and thr > 0 else math.nan


def xcorr_lag(t, a, b, max_lag=1.0, dt=0.02):
    """Lag [s] of b behind a, and the gain b/a at that lag (least squares)."""
    g = np.arange(t[0], t[1], dt)
    if len(g) < 50:
        return math.nan, math.nan
    a, b = a(g), b(g)
    a0, b0 = a - a.mean(), b - b.mean()
    n = int(max_lag / dt)
    best, lag = -math.inf, 0
    for k in range(-n, n + 1):
        if k >= 0:
            c = np.dot(a0[:len(a0) - k], b0[k:])
        else:
            c = np.dot(a0[-k:], b0[:len(b0) + k])
        if abs(c) > best:
            best, lag = abs(c), k
    if lag >= 0:
        aa, bb = a[:len(a) - lag], b[lag:]
    else:
        aa, bb = a[-lag:], b[:len(b) + lag]
    gain = float(np.dot(aa, bb) / np.dot(aa, aa)) if np.dot(aa, aa) > 0 else math.nan
    return lag * dt, gain


def check_trial(d, name, m):
    r = {}
    try:
        data = load_csvs(d) or (load_bags(d) if rf.bags_present(d) else None)
    except Exception as e:  # noqa: BLE001
        return {'error': f'{type(e).__name__}: {e}'}
    if data is None:
        return {'error': 'no data'}
    r['source'], mot, poz, imu = data
    if min(len(mot), len(poz), len(imu)) < 20:
        return {'error': 'too few samples'}
    straight = fm.is_straight(m['radius'], STRAIGHT_RE)
    radius = math.inf if straight else float(m['radius'])
    slope = float(m['slope'])
    v_cmd = float(m['speed']) / 100.0

    t, enc, vel, cur = mot[:, 0], mot[:, 1:5], mot[:, 5:9], mot[:, 9:13]
    sv = np.abs(vel).mean(axis=1)
    thr = 0.2 * np.percentile(sv, 90)
    mv = np.nonzero(sv > thr)[0] if thr > 0 else []
    if len(mv) < 10:
        return {'error': 'rover never moves'}
    ta, tb = t[mv[0]], t[mv[-1]]
    sa, sb = ta + 0.2 * (tb - ta), tb - 0.2 * (tb - ta)
    st = (t >= sa) & (t <= sb)
    rest = t < ta - 0.5

    # --- wheels: signs, pairing, scale
    w = vel[st].mean(axis=0)
    r['vel_steady'] = ' '.join(f'{x:.0f}' for x in w)
    r['vel_signs'] = ''.join('+' if x > 0 else '-' for x in w)
    ts_ = t[st]
    if len(ts_) > 2 and ts_[-1] > ts_[0]:
        de = (enc[st][-1] - enc[st][0]) / (ts_[-1] - ts_[0])  # end to end, not mean of ratios
        r['vel_over_dencdt'] = float(np.median(w / de))
    # encoder anomalies while driving: steps against the speed sign, or > 5x expected
    exp_step = np.abs(vel[1:]) * np.diff(t)[:, None]
    step = np.diff(enc, axis=0)
    drv = (sv[1:] > thr)[:, None] & (np.abs(vel[1:]) > 0)
    r['enc_backsteps'] = int(np.sum(drv & (np.sign(step) == -np.sign(vel[1:])) & (step != 0)))
    r['enc_jumps'] = int(np.sum(drv & (np.abs(step) > 5 * exp_step + 50)))

    # --- mocap: path, slope, frame
    tp, pos, q, th_p = poz[:, 0], poz[:, 1:4], poz[:, 4:8], poz[:, 8]
    sp = (tp >= sa) & (tp <= sb)
    if np.sum(sp) < 10:
        return {**r, 'error': 'no mocap in steady window'}
    pp = pos[sp]
    disp = pp[-1] - pp[0]
    dur = tp[sp][-1] - tp[sp][0]
    path = np.sum(np.linalg.norm(np.diff(pp, axis=0), axis=1))
    r['mocap_speed'] = float(np.linalg.norm(disp) / dur) if straight else float(path / dur)
    r['speed_ratio'] = r['mocap_speed'] / v_cmd if v_cmd > 0 else math.nan
    if r['mocap_speed'] > 0:
        r['counts_per_m'] = float(np.mean(np.abs(w)) / r['mocap_speed'])
    if r['mocap_speed'] > 0 and r.get('vel_over_dencdt', 0) > 0:
        enc_rate = np.mean(np.abs(w)) / r['vel_over_dencdt']   # counts/s from the encoder
        r['rolling_radius_m'] = float(r['mocap_speed'] / (enc_rate * 2 * math.pi / CPR))
        if straight:
            r['slip_rs'] = 1.0 - r['rolling_radius_m'] / R_S
    r['counts_per_rev_cmd'] = float(np.mean(np.abs(w)) / (v_cmd / R_WHEEL) * 2 * math.pi) \
        if v_cmd > 0 else math.nan
    R = rot(q[sp])
    yaw = np.unwrap(np.arctan2(R[:, 1, 0], R[:, 0, 0]))
    tilt = np.degrees(np.arccos(np.clip(R[:, 2, 2], -1, 1)))
    r['body_tilt_deg'] = float(np.median(tilt))
    horiz = np.linalg.norm(disp[:2])
    if straight and horiz > 0.05:
        r['travel_slope_deg'] = float(math.degrees(math.atan2(disp[2], horiz)))
        head = math.atan2(disp[1], disp[0])
        off = math.degrees(head - np.median(yaw))
        r['yaw_offset_deg'] = float((off + 180) % 360 - 180)
        # body axis pitch: the body x axis' rise, should equal the travel slope if x is forward
        r['bodyx_pitch_deg'] = float(np.degrees(np.arcsin(np.clip(np.median(R[:, 2, 0]), -1, 1))))
        r['bodyy_pitch_deg'] = float(np.degrees(np.arcsin(np.clip(np.median(R[:, 2, 1]), -1, 1))))
    yaw_rate = np.gradient(smooth(yaw, 9), tp[sp])
    r['yaw_rate'] = float(np.median(yaw_rate))
    # clocks: receive minus header stamp
    r['mocap_recv_minus_hdr_s'] = float(np.median(tp - th_p))
    r['imu_recv_minus_hdr_s'] = float(np.median(imu[:, 0] - imu[:, 7]))
    # onset lag: time each stream first shows 1 cm of travel (mocap: from its start position,
    # motor: mean |encoder change| over 1 cm worth of counts)
    p0 = np.median(pos[tp < tp[0] + 2.0], axis=0)
    i_p = np.nonzero(np.linalg.norm(pos - p0, axis=1) > 0.01)[0]
    cpm = r.get('counts_per_m', 5000.0)
    i_m = np.nonzero(np.mean(np.abs(enc - enc[0]), axis=1) > 0.01 * cpm)[0]
    if len(i_p) and len(i_m):
        r['lag_mocap_s'] = float(tp[i_p[0]] - t[i_m[0]])
        r['mocap_moves_before_motor'] = int(tp[i_p[0]] < t[i_m[0]] - 1.0)

    # --- turning: pairing, inner side, radius sign, imu yaw
    if not straight:
        pairs = {'12|34': ((0, 1), (2, 3)), '13|24': ((0, 2), (1, 3)), '14|23': ((0, 3), (1, 2))}

        def within(p):
            return sum(abs(w[a] - w[b]) for a, b in p) / (np.mean(np.abs(w)) + 1e-9)
        best = min(pairs, key=lambda k: within(pairs[k]))
        r['same_side_pairs'] = best
        r['pairing_margin'] = float(sorted(within(p) for p in pairs.values())[1]
                                    - within(pairs[best]))
        a, b = pairs[best]
        ma, mb = np.mean(w[list(a)]), np.mean(w[list(b)])
        ccw = r['yaw_rate'] > 0
        # inner side is slower (for turns in place: the side running backwards)
        inner = a if ma < mb else b
        left = inner if ccw else (b if inner == a else a)
        r['left_wheels'] = ''.join(str(i + 1) for i in left)
        r['turn_dir'] = 'CCW' if ccw else 'CW'
        r['radius_sign_vs_ccw'] = ('+' if radius > 0 else '-' if radius < 0 else '0') + \
            ('CCW' if ccw else 'CW')
        r['pairing_spread'] = float(within(pairs[best]))
        if radius != 0:
            r['radius_from_mocap_m'] = float(r['mocap_speed'] / abs(r['yaw_rate'])) \
                if r['yaw_rate'] != 0 else math.nan
    # --- imu: units, up axis, forward axis on slopes, gyro vs mocap yaw rate
    ti, acc, gyr, qi = imu[:, 0], imu[:, 1:4], imu[:, 4:7], imu[:, 8:12]
    ir = ti < ta - 0.5
    if np.sum(ir) > 10:
        a0 = acc[ir].mean(axis=0)
        r['imu_acc_rest'] = ' '.join(f'{x:.2f}' for x in a0)
        r['imu_acc_norm'] = float(np.linalg.norm(a0))  # ~0: gravity removed (linear accel)
        qn = np.linalg.norm(qi[ir], axis=1)
        if np.median(qn) > 0.5:
            up = np.median(rot(qi[ir] / qn[:, None])[:, 2, :], axis=0)  # world up in IMU frame
            k = int(np.argmax(np.abs(up)))
            r['imu_up_axis'] = ('+' if up[k] > 0 else '-') + 'xyz'[k]
            r['imu_tilt_deg'] = float(math.degrees(math.acos(np.clip(abs(up[k]), -1, 1))))
            if abs(slope) >= 10:
                j = max((i for i in range(3) if i != k), key=lambda i: abs(up[i]))
                sgn = np.sign(up[j]) * np.sign(slope)  # nose up on +slope: forward has +up
                r['imu_forward_axis'] = ('+' if sgn > 0 else '-') + 'xyz'[j]
    if not straight:
        win = (max(sa, ti[0], tp[0]), min(sb, ti[-1], tp[-1]))
        best = None
        for ax in range(3):
            lag, gain = xcorr_lag(win, lambda g: np.interp(g, tp[sp], yaw_rate),
                                  lambda g, ax=ax: np.interp(g, ti, gyr[:, ax]))
            gi = (ti >= win[0]) & (ti <= win[1])
            c = abs(np.corrcoef(np.interp(ti[gi], tp[sp], yaw_rate), gyr[gi, ax])[0, 1]) \
                if np.sum(gi) > 10 else 0
            if best is None or c > best[0]:
                best = (c, ax, lag, gain)
        # does the IMU see the turn at all? yaw change over the motion window, IMU vs mocap
        mw = (tp >= ta) & (tp <= tb)
        iw = (ti >= ta) & (ti <= tb)
        if np.sum(mw) > 10 and np.sum(iw) > 10:
            Rm = rot(q[mw])
            ym = np.unwrap(np.arctan2(Rm[:, 1, 0], Rm[:, 0, 0]))
            dym = ym[-1] - ym[0]
            r['mocap_yaw_change_deg'] = float(math.degrees(dym))
            r['gyro_z_track'] = float(np.sum(gyr[iw][1:, 2] * np.diff(ti[iw])) / dym) \
                if dym else math.nan
            qn = np.linalg.norm(qi[iw], axis=1)
            if np.median(qn) > 0.5:
                Ri = rot(qi[iw] / qn[:, None])
                yi = np.unwrap(np.arctan2(Ri[:, 1, 0], Ri[:, 0, 0]))
                r['imu_yaw_track'] = float((yi[-1] - yi[0]) / dym) if dym else math.nan
        r['imu_rate_hz'] = float(1 / np.median(np.diff(ti)))
        if best:
            r['imu_yaw_axis'] = 'xyz'[best[1]]
            r['imu_yaw_corr'], r['imu_yaw_lag_s'], r['imu_yaw_gain'] = best[0], best[2], best[3]
            r['imu_mean_rate_ratio'] = float(np.median(gyr[(ti >= win[0]) & (ti <= win[1]),
                                                            best[1]]) / r['yaw_rate']) \
                if r['yaw_rate'] else math.nan

    # --- current
    for i in range(4):
        r[f'cur{i + 1}_rest'] = float(np.median(cur[rest, i])) if np.any(rest) else math.nan
        r[f'cur{i + 1}_steady'] = float(np.median(cur[st, i]))
    r['cur_zero_frac'] = ' '.join(f'{x:.2f}' for x in np.mean(cur[st] == 0, axis=0))
    r['cur_neg_frac'] = float(np.mean(cur[st] < 0))
    r['i_min_expected_a'] = float(MASS * G * max(math.sin(math.radians(slope)), 0) * R_S /
                                  (4 * KT) + I0)
    # all four wheels together must at least lift the rover: sum of currents, two unit guesses
    tot = float(np.sum(np.median(cur[st], axis=0)))
    r['cur_sum_raw'] = tot
    r['i_total_min_a'] = 4 * r['i_min_expected_a']
    if not straight:
        r['folder_radius'] = radius
    return r


def fmt(x):
    if isinstance(x, float):
        return '' if math.isnan(x) else f'{x:.4g}'
    return x


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('roots', nargs='+')
    ap.add_argument('--out', default='~/mobility_data/checks')
    args = ap.parse_args()
    out = os.path.expanduser(args.out)
    os.makedirs(out, exist_ok=True)
    rows = []
    for root in args.roots:
        root = os.path.expanduser(root)
        for rel, m in fm.field_trials(root):
            r = check_trial(os.path.join(root, rel), m.group(0), m)
            d = m['date']
            r.update({'trial': m.group(0), 'day': f'{d[4:]}-{d[:2]}-{d[2:4]}',
                      'speed_cm_s': m['speed'], 'radius': m['radius'], 'slope_deg': m['slope']})
            rows.append(r)
            print(f"{m.group(0)}: {r.get('error', 'ok')}", flush=True)
    keys = ['trial', 'day', 'speed_cm_s', 'radius', 'slope_deg']
    for r in rows:
        keys += [k for k in r if k not in keys]
    with open(os.path.join(out, 'trials.csv'), 'w', newline='') as f:
        wr = csv.DictWriter(f, fieldnames=keys)
        wr.writeheader()
        for r in rows:
            wr.writerow({k: fmt(r.get(k, '')) for k in keys})
    write_report(rows, os.path.join(out, 'report.md'))
    print(f'{len(rows)} trials: {out}/trials.csv, {out}/report.md')


def med(rows, k):
    v = [r[k] for r in rows if isinstance(r.get(k), float) and math.isfinite(r[k])]
    return (float(np.median(v)), float(np.min(v)), float(np.max(v)), len(v)) if v else None


def counts(rows, k):
    c = defaultdict(int)
    for r in rows:
        if r.get(k) not in (None, ''):
            c[r[k]] += 1
    return ', '.join(f'{v} x{n}' for v, n in sorted(c.items(), key=lambda x: -x[1])) or '-'


def write_report(rows, path):
    ok = [r for r in rows if 'error' not in r]
    days = sorted({r['day'] for r in ok})
    L = ['# Field-trial convention checks', '',
         f'{len(rows)} trials, {len(ok)} read. Per day: median [min, max] (n).', '']
    num = ['lag_mocap_s', 'mocap_recv_minus_hdr_s', 'imu_recv_minus_hdr_s', 'vel_over_dencdt',
           'counts_per_m', 'counts_per_rev_cmd', 'rolling_radius_m', 'slip_rs', 'speed_ratio',
           'yaw_offset_deg', 'body_tilt_deg',
           'imu_acc_norm', 'imu_tilt_deg', 'imu_yaw_corr', 'imu_yaw_gain', 'imu_mean_rate_ratio',
           'imu_yaw_lag_s', 'mocap_yaw_change_deg', 'gyro_z_track', 'imu_yaw_track', 'imu_rate_hz',
           'pairing_spread', 'pairing_margin', 'enc_backsteps', 'enc_jumps',
           'mocap_moves_before_motor']
    cat = ['vel_signs', 'same_side_pairs', 'left_wheels', 'radius_sign_vs_ccw', 'imu_up_axis',
           'imu_forward_axis', 'imu_yaw_axis']
    for d in days:
        rs = [r for r in ok if r['day'] == d]
        L.append(f'## {d} ({len(rs)} trials)')
        for k in num:
            for r in rs:
                if isinstance(r.get(k), int):
                    r[k] = float(r[k])
            s = med(rs, k)
            if s:
                L.append(f'- {k}: {s[0]:.4g} [{s[1]:.4g}, {s[2]:.4g}] ({s[3]})')
        for k in cat:
            c = counts(rs, k)
            if c != '-':
                L.append(f'- {k}: {c}')
        sl = [r for r in rs if 'travel_slope_deg' in r]
        if sl:
            L.append('- slope: folder vs travel (path) vs body x pitch vs body y pitch vs imu tilt: '
                     + '; '.join(f"{float(r['slope_deg']):+g}: {r['travel_slope_deg']:+.1f} / "
                                 f"{r['bodyx_pitch_deg']:+.1f} / {r['bodyy_pitch_deg']:+.1f} / "
                                 f"{r.get('imu_tilt_deg', math.nan):.1f}" for r in sl[:6]))
        tr = [r for r in rs if 'radius_from_mocap_m' in r]
        if tr:
            L.append('- radius: folder vs mocap [m]: ' + '; '.join(
                f"{r['folder_radius']:+g}: {r['radius_from_mocap_m']:.3f}" for r in tr))
        by_slope = defaultdict(list)
        for r in rs:
            by_slope[float(r['slope_deg'])].append(r)
        for s_, rr in sorted(by_slope.items()):
            cs = np.array([[r[f'cur{i}_steady'] for i in range(1, 5)] for r in rr])
            cr = np.array([[r[f'cur{i}_rest'] for i in range(1, 5)] for r in rr])
            L.append(f'- current raw, slope {s_:+g} ({len(rr)}): rest '
                     + ' '.join(f'{x:.0f}' for x in np.nanmedian(cr, axis=0)) + '; steady '
                     + ' '.join(f'{x:.0f}' for x in np.nanmedian(cs, axis=0))
                     + f"; steady sum {np.median([r['cur_sum_raw'] for r in rr]):.0f} raw"
                     + f" vs physics total >= {rr[0]['i_total_min_a']:.2f} A")
        L.append('')
    errs = [r for r in rows if 'error' in r]
    if errs:
        L.append('## Not read')
        L += [f"- {r['trial']}: {r['error']}" for r in errs]
    with open(path, 'w') as f:
        f.write('\n'.join(L) + '\n')


if __name__ == '__main__':
    main()
