#!/usr/bin/env python3
"""analyze_run.py: compare traction slip estimates with ground truth from mocap.

    ros2 run rosey_traction analyze_run.py <replay_output_folder> [options]

Reads the CSV files that replay_bag writes (traction.csv, and mocap.csv if the bag had a mocap
topic). Needs numpy and matplotlib only; no ROS.

Steps:
  1. Ground speed from mocap: smooth the position with a centered moving average, differentiate,
     and project the velocity onto the rover's forward axis (body x from the mocap orientation,
     rotated by --heading-offset-deg if the mocap rigid body is not aligned with the rover).
  2. Kinematic slip per wheel: s = 1 - v / (r_s * omega), r_s from the replay's summary.txt (the
     model's r + lambda_s*h: 0.158 m for rosey1 and the 2025 dataset rover, 0.1565 m for fitrosey_urdf), only where
     omega > omega_min (forward driving).
  3. slip_est vs kinematic slip, per wheel: bias and RMSE, overall and where kinematic slip
     <= --s-ok (0.35). Per tick: false alarms (the limiter would act, e > 0, while every wheel's
     kinematic slip is below its s_max) and misses (some wheel above s_max, e <= 0).
  4. Plots: slip per wheel vs time, k vs time, effort vs the torque the node used.
Without mocap.csv, steps 1 to 3 are skipped and the plots show the estimates only.

Outputs go to <folder>/analysis/: report.txt, slip.png, scale.png, effort_vs_torque.png.
"""

import argparse
import csv
import math
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


def read_csv(path):
    """Columns of a CSV file as numpy arrays (float where possible, otherwise str)."""
    with open(path, newline='') as f:
        reader = csv.reader(f)
        header = next(reader)
        rows = list(reader)
    cols = {}
    for i, name in enumerate(header):
        values = [r[i] for r in rows]
        try:
            cols[name] = np.array([float(v) for v in values])
        except ValueError:
            cols[name] = np.array(values)
    return cols


def moving_average(x, n):
    """Centered moving average over n samples (edges padded with the end values)."""
    if n <= 1 or len(x) < n:
        return x.copy()
    kernel = np.ones(n) / n
    padded = np.concatenate([np.full(n // 2, x[0]), x, np.full(n - 1 - n // 2, x[-1])])
    return np.convolve(padded, kernel, mode='valid')


def forward_axis(qx, qy, qz, qw):
    """Body x axis in the mocap frame, from unit quaternions."""
    fx = 1.0 - 2.0 * (qy * qy + qz * qz)
    fy = 2.0 * (qx * qy + qw * qz)
    fz = 2.0 * (qx * qz - qw * qy)
    return fx, fy, fz


def ground_speed(mocap, lowpass_s, heading_offset_deg):
    """Forward ground speed [m/s] at the mocap sample times."""
    t = mocap['t']
    if len(t) < 3:
        raise ValueError('mocap.csv has fewer than 3 rows')
    dt = np.median(np.diff(t))
    n = max(1, int(round(lowpass_s / dt))) if dt > 0 else 1
    x = moving_average(mocap['x'], n)
    y = moving_average(mocap['y'], n)
    z = moving_average(mocap['z'], n)
    vx, vy, vz = np.gradient(x, t), np.gradient(y, t), np.gradient(z, t)
    q = np.stack([mocap['qx'], mocap['qy'], mocap['qz'], mocap['qw']])
    q = q / np.linalg.norm(q, axis=0)
    fx, fy, fz = forward_axis(*q)
    if heading_offset_deg:
        # Rotate the forward axis about the mocap vertical (z) axis.
        a = math.radians(heading_offset_deg)
        fx, fy = fx * math.cos(a) - fy * math.sin(a), fx * math.sin(a) + fy * math.cos(a)
    v = vx * fx + vy * fy + vz * fz
    # Within half a window of either end the average runs off the data: no speed there.
    edge = n // 2 + 1
    v[:edge] = np.nan
    v[-edge:] = np.nan
    return t, v


def stats(err):
    """Count, bias and RMSE of the finite values."""
    err = err[np.isfinite(err)]
    if len(err) == 0:
        return None
    return {'n': len(err), 'bias': float(np.mean(err)), 'rmse': float(np.sqrt(np.mean(err ** 2)))}


def fmt_stats(s):
    """One line of stats() output."""
    if s is None:
        return 'no samples'
    return f"n={s['n']:5d}  bias={s['bias']:+.4f}  rmse={s['rmse']:.4f}"


def r_s_from_summary(folder):
    """Shearing radius written by replay_bag into summary.txt."""
    path = os.path.join(folder, 'summary.txt')
    try:
        with open(path) as f:
            for line in f:
                m = re.match(r'shearing radius r_s: ([0-9.eE+-]+) m', line)
                if m:
                    return float(m.group(1))
    except OSError:
        pass
    sys.exit(f'no "shearing radius r_s" in {path}; pass --r-s (0.158 m for rosey1)')


def main():
    """Command-line entry point."""
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('folder', help='replay_bag output folder (traction.csv, mocap.csv)')
    ap.add_argument('--out', help='output folder (default: <folder>/analysis)')
    ap.add_argument('--r-s', type=float, default=None,
                    help='shearing radius r_s [m] (default: from summary.txt)')
    ap.add_argument('--omega-min', type=float, default=0.05, help='[rad/s]')
    ap.add_argument('--lowpass-s', type=float, default=0.2,
                    help='moving-average window on mocap position [s]')
    ap.add_argument('--mocap-delay-s', type=float, default=0.0,
                    help='subtract from mocap times (mocap latency) [s]')
    ap.add_argument('--heading-offset-deg', type=float, default=0.0,
                    help='rover forward axis relative to the mocap body x axis [deg]')
    ap.add_argument('--s-ok', type=float, default=0.35,
                    help='upper slip for the "control range" statistics')
    args = ap.parse_args()
    if args.r_s is None:
        args.r_s = r_s_from_summary(args.folder)

    tr_path = os.path.join(args.folder, 'traction.csv')
    if not os.path.exists(tr_path):
        sys.exit(f'analyze_run: no traction.csv in {args.folder}')
    out_dir = args.out or os.path.join(args.folder, 'analysis')
    os.makedirs(out_dir, exist_ok=True)

    tr = read_csv(tr_path)
    joints = list(dict.fromkeys(tr['joint']))  # first-seen order
    by_joint = {j: {k: v[tr['joint'] == j] for k, v in tr.items()} for j in joints}
    ticks = by_joint[joints[0]]
    t = ticks['t']

    report = [f'replay folder: {args.folder}', f'ticks: {len(t)}, wheels: {", ".join(joints)}']

    # 1, 2. Ground speed and kinematic slip.
    mocap_path = os.path.join(args.folder, 'mocap.csv')
    kin = {}
    if os.path.exists(mocap_path):
        mocap = read_csv(mocap_path)
        tm, v = ground_speed(mocap, args.lowpass_s, args.heading_offset_deg)
        tm = tm - args.mocap_delay_s
        v_ticks = np.interp(t, tm, v, left=np.nan, right=np.nan)
        report.append(
            f'mocap: {len(tm)} rows, lowpass {args.lowpass_s} s, delay {args.mocap_delay_s} s, '
            f'heading offset {args.heading_offset_deg} deg, r_s {args.r_s} m')
        for j in joints:
            w = by_joint[j]['omega']
            with np.errstate(divide='ignore', invalid='ignore'):
                s = 1.0 - v_ticks / (args.r_s * w)
            s[~(w > args.omega_min)] = np.nan
            kin[j] = s
    else:
        report.append('mocap: no mocap.csv, so no kinematic slip and no error statistics')

    # 3. Comparison.
    if kin:
        report.append('')
        report.append('slip_est - kinematic slip (valid estimates only)')
        for j in joints:
            d = by_joint[j]
            est = np.where(d['valid'] > 0, d['slip_est'], np.nan)
            err = est - kin[j]
            in_range = kin[j] <= args.s_ok
            report.append(f'  {j}')
            report.append(f'    all            {fmt_stats(stats(err))}')
            in_range_stats = stats(np.where(in_range, err, np.nan))
            report.append(f'    s_kin <= {args.s_ok:.2f}  {fmt_stats(in_range_stats)}')

        acted = ticks['e'] > 0
        over = np.zeros(len(t), dtype=bool)
        known = np.zeros(len(t), dtype=bool)
        for j in joints:
            s = kin[j]
            ok = np.isfinite(s)
            known |= ok
            over |= ok & (s > by_joint[j]['s_max'])
        n = int(known.sum())
        false_alarms = int((acted & ~over & known).sum())
        misses = int((~acted & over & known).sum())
        report.append('')
        report.append(f'ticks with kinematic slip on at least one wheel: {n}')
        if n:
            report.append(f'  false alarms (e > 0, all wheels below s_max): {false_alarms} '
                          f'({false_alarms / n:.1%})')
            report.append(f'  misses (a wheel above s_max, e <= 0): {misses} ({misses / n:.1%})')

    # 4. Plots.
    fig, axes = plt.subplots(len(joints), 1, figsize=(10, 2.2 * len(joints) + 0.6), sharex=True,
                             squeeze=False)
    for ax, j in zip(axes[:, 0], joints):
        d = by_joint[j]
        est = np.where(d['valid'] > 0, d['slip_est'], np.nan)
        ax.plot(t, est, '.', ms=2.5, color='#1F3A5F', label='slip_est')
        if j in kin:
            ax.plot(t, kin[j], '-', lw=1.0, color='#888888', label='kinematic (mocap)')
        ax.plot(t, d['s_max'], ':', lw=1.0, color='#D9822B', label='s_max')
        ax.set_ylabel(j.replace('_wheel_joint', ''))
        ax.set_ylim(-0.2, 1.0)
        ax.grid(alpha=0.3)
    axes[0, 0].legend(loc='upper right', fontsize=8)
    axes[-1, 0].set_xlabel('t [s]')
    fig.suptitle('Slip per wheel')
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'slip.png'), dpi=120)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(10, 3))
    ax.plot(t, ticks['k'], color='#D9822B', label='k')
    ax.plot(t, ticks['cmd_linear_x'], color='#888888', lw=0.8, label='cmd linear.x [m/s]')
    ax.plot(t, ticks['out_linear_x'], color='#1F3A5F', lw=0.8, label='out linear.x [m/s]')
    ax.set_xlabel('t [s]')
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'scale.png'), dpi=120)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(5.5, 5))
    any_effort = False
    for j in joints:
        d = by_joint[j]
        ok = np.isfinite(d['effort']) & (d['omega'] > args.omega_min)
        if ok.any():
            any_effort = True
            ax.plot(np.abs(d['torque'][ok]), np.abs(d['effort'][ok]), '.', ms=3,
                    label=j.replace('_wheel_joint', ''))
    if any_effort:
        lim = ax.get_xlim()[1]
        ax.plot([0, lim], [0, lim], 'k:', lw=0.8, label='equal')
        ax.legend(fontsize=8)
    else:
        ax.text(0.5, 0.5, 'no effort values (or no forward driving)', ha='center',
                transform=ax.transAxes)
        report.append('effort: no effort values while driving forward')
    ax.set_xlabel('|torque| used by the node [N m]')
    ax.set_ylabel('|effort| reported by the hardware [N m]')
    ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(os.path.join(out_dir, 'effort_vs_torque.png'), dpi=120)
    plt.close(fig)

    report.append('')
    report.append(f'plots: {out_dir}/slip.png, scale.png, effort_vs_torque.png')
    text = '\n'.join(report) + '\n'
    with open(os.path.join(out_dir, 'report.txt'), 'w') as f:
        f.write(text)
    print(text, end='')


if __name__ == '__main__':
    main()
