#!/usr/bin/env python3
"""check_mobility_data.py: sanity checks on the RoSE Lab mobility dataset CSVs (Phase 5 Step 2).

    check_mobility_data.py [~/mobility_data] [--out DIR] [--current-scale 0.01]

Reads every Trial_Data/<Speed>_<Radius>_<Direction>_<Inclination>/Trial_i/Processed_Data.csv
under the root and reports, per trial and summarized:
  1. Current: raw values at rest (first seconds) and in the steady window, and the same times
     --current-scale (default 0.01, the RoboClaw 10 mA step) to compare with what we expect
     (no-load about 0.15 to 0.25 A; flat 5 cm/s a few tenths of an amp to about 1 A).
  2. Wheel order and sign: forward trials should give positive vel1..4; in a turning trial the
     inner wheels (left 1, 3 for "Left"/CCW, right 2, 4 for "Right"/CW) turn slower.
  3. Frames: pos_x increases forward; pos_z rises uphill; pitch of the rover's x axis from the
     mocap quaternion matches the folder's inclination.
  4. Timing: sample interval, largest gap, and the steady window found from wheel speed
     (and mocap speed), compared with the 20 s / 5 s / steady / 5 s / 20 s timeline.
  5. True slip per wheel in the steady window, s = 1 - v / (r_s * omega), r_s = 0.158 m, with v
     the mocap velocity along the rover's x axis (3D, so slopes count distance along the incline).
Writes summary.csv (one row per trial), slip_table.md (mean true slip by speed and incline),
report.txt and a few plots into --out (default <root>/checks). Needs numpy and matplotlib only.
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

R_S = 0.158
WHEELS = ['FL', 'FR', 'BL', 'BR']
STRAIGHT_RE = r'(?i)inf|\+inf|-1|-1\.0|999|999\.0|straight'


def read_csv(path):
    """Columns of a CSV as float arrays (non-numeric cells become NaN)."""
    with open(path, newline='') as f:
        reader = csv.reader(f)
        header = [h.strip() for h in next(reader)]
        rows = list(reader)
    cols = {}
    for i, name in enumerate(header):
        vals = []
        for r in rows:
            try:
                vals.append(float(r[i]))
            except (ValueError, IndexError):
                vals.append(math.nan)
        cols[name] = np.array(vals)
    return cols


def parse_config(name):
    """(speed cm/s, radius text, direction, incline deg, straight) or None."""
    parts = name.split('_')
    if len(parts) != 4:
        return None
    try:
        speed, incline = float(parts[0]), float(parts[3])
    except ValueError:
        return None
    straight = bool(re.fullmatch(STRAIGHT_RE, parts[1]) or re.fullmatch(STRAIGHT_RE, parts[2]))
    return speed, parts[1], parts[2], incline, straight


def body_x_axis(qx, qy, qz, qw):
    """Rover x axis in the trial frame from unit quaternions."""
    n = np.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    qx, qy, qz, qw = qx / n, qy / n, qz / n, qw / n
    return (1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy + qw * qz), 2.0 * (qx * qz - qw * qy))


def longest_run(mask):
    """(start, end) indices (end exclusive) of the longest run of True."""
    best = (0, 0)
    start = None
    for i, m in enumerate(np.append(mask, False)):
        if m and start is None:
            start = i
        elif not m and start is not None:
            if i - start > best[1] - best[0]:
                best = (start, i)
            start = None
    return best


def check_trial(path, cfg, current_scale):
    """Dict of results for one trial."""
    d = read_csv(path)
    speed, radius, direction, incline, straight = cfg
    t = d['time_s']
    res = {'speed_cm_s': speed, 'radius': radius, 'direction': direction, 'incline_deg': incline,
           'straight': int(straight), 'samples': len(t)}
    dt = np.diff(t)
    res['dt_median_s'] = float(np.median(dt))
    res['dt_max_s'] = float(np.max(dt))
    res['duration_s'] = float(t[-1] - t[0])

    vel = np.stack([d[f'vel{i}_rad_s'] for i in range(1, 5)])
    cur = np.stack([d[f'current{i}'] for i in range(1, 5)])
    mean_w = np.nanmean(vel, axis=0)

    # Mocap velocity along the rover's x axis (3D).
    fx, fy, fz = body_x_axis(d['quat_x'], d['quat_y'], d['quat_z'], d['quat_w'])
    vx, vy, vz = (np.gradient(d[k], t) for k in ('pos_x', 'pos_y', 'pos_z'))
    v_fwd = vx * fx + vy * fy + vz * fz
    pitch_deg = np.degrees(np.arcsin(np.clip(fz, -1.0, 1.0)))  # nose up positive

    # Steady window: longest run where the mean wheel speed is within 15% of its median while
    # moving, trimmed by 1 s at each end.
    moving = np.abs(mean_w) > 0.2 * np.nanmax(np.abs(mean_w))
    if moving.any():
        med = np.median(mean_w[moving])
        steady = moving & (np.abs(mean_w - med) <= 0.15 * abs(med))
        a, b = longest_run(steady)
        trim = int(round(1.0 / res['dt_median_s']))
        a, b = a + trim, b - trim
    else:
        a = b = 0
    ok = b - a > 5
    res['steady_start_s'] = float(t[a]) if ok else math.nan
    res['steady_s'] = float(t[b - 1] - t[a]) if ok else 0.0
    first_move = np.argmax(moving) if moving.any() else 0
    res['rest_before_s'] = float(t[first_move] - t[0])
    s = slice(a, b)

    # 1. Current.
    rest = slice(0, max(1, first_move - int(round(2.0 / res['dt_median_s']))))
    for i in range(4):
        res[f'cur_rest_raw_{WHEELS[i]}'] = float(np.nanmean(cur[i, rest]))
        res[f'cur_steady_raw_{WHEELS[i]}'] = float(np.nanmean(cur[i, s])) if ok else math.nan
    res['cur_steady_A_mean'] = float(np.nanmean(cur[:, s]) * current_scale) if ok else math.nan
    res['cur_rest_A_mean'] = float(np.nanmean(cur[:, rest]) * current_scale)

    # 2. Wheel order and sign.
    for i in range(4):
        res[f'omega_{WHEELS[i]}'] = float(np.nanmean(vel[i, s])) if ok else math.nan
    if ok and not straight:
        left = np.nanmean(np.abs(vel[[0, 2], s]))
        right = np.nanmean(np.abs(vel[[1, 3], s]))
        res['left_over_right'] = float(left / right)

    # 3. Frames.
    if ok:
        res['dx_steady_m'] = float(d['pos_x'][b - 1] - d['pos_x'][a])
        res['dz_steady_m'] = float(d['pos_z'][b - 1] - d['pos_z'][a])
        res['pitch_deg'] = float(np.nanmean(pitch_deg[s]))
        res['v_fwd_m_s'] = float(np.nanmean(v_fwd[s]))
        res['v_cmd_m_s'] = speed / 100.0
        # 5. True slip per wheel.
        for i in range(4):
            w = vel[i, s]
            with np.errstate(divide='ignore', invalid='ignore'):
                si = 1.0 - v_fwd[s] / (R_S * w)
            si[~(w > 0.05)] = np.nan
            res[f'slip_{WHEELS[i]}'] = float(np.nanmean(si))
        res['slip_mean'] = float(np.nanmean([res[f'slip_{w}'] for w in WHEELS]))
    return res, (t, mean_w, v_fwd, pitch_deg, (a, b))


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('root', nargs='?', default='~/mobility_data')
    ap.add_argument('--out')
    ap.add_argument('--current-scale', type=float, default=0.01,
                    help='raw current to amps (0.01 = RoboClaw 10 mA step)')
    args = ap.parse_args()
    root = os.path.expanduser(args.root)
    out = os.path.expanduser(args.out or os.path.join(root, 'checks'))
    trial_root = os.path.join(root, 'Trial_Data')
    if not os.path.isdir(trial_root):
        sys.exit(f'check_mobility_data: no Trial_Data/ under {root}')
    os.makedirs(out, exist_ok=True)

    rows = []
    example = None
    for cname in sorted(os.listdir(trial_root)):
        cfg = parse_config(cname)
        cdir = os.path.join(trial_root, cname)
        if cfg is None or not os.path.isdir(cdir):
            continue
        for tname in sorted(os.listdir(cdir)):
            path = os.path.join(cdir, tname, 'Processed_Data.csv')
            if not os.path.exists(path):
                continue
            try:
                res, trace = check_trial(path, cfg, args.current_scale)
            except (KeyError, ValueError, IndexError) as e:
                print(f'skip {cname}/{tname}: {e}', file=sys.stderr)
                continue
            res = {'config': cname, 'trial': tname, **res}
            rows.append(res)
            if example is None and cfg[4] and cfg[3] == 0.0:
                example = (f'{cname}/{tname}', trace)
    if not rows:
        sys.exit('check_mobility_data: no Processed_Data.csv found')

    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(os.path.join(out, 'summary.csv'), 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)

    def col(name, sel=lambda r: True):
        return np.array([r.get(name, math.nan) for r in rows if sel(r)], dtype=float)

    straight = [r for r in rows if r['straight']]
    rep = [f'root: {root}', f'trials: {len(rows)} ({len(straight)} straight)']

    rep += ['', '1. Current (raw, and x %g)' % args.current_scale]
    rest_raw = col('cur_rest_A_mean') / args.current_scale
    rep.append(f'   at rest: raw mean {np.nanmean(rest_raw):.1f} '
               f'-> {np.nanmean(col("cur_rest_A_mean")):.3f} A')
    for v in sorted({r['speed_cm_s'] for r in straight}):
        sel = [r for r in straight if r['speed_cm_s'] == v and r['incline_deg'] == 0.0]
        if sel:
            a = np.nanmean([r['cur_steady_A_mean'] for r in sel])
            rep.append(f'   flat {v:g} cm/s steady: {a:.3f} A ({a / args.current_scale:.1f} raw)')

    rep += ['', '2. Wheel order and sign']
    neg = [f"{r['config']}/{r['trial']}" for r in straight
           if any(r.get(f'omega_{w}', 0) < 0 for w in WHEELS)]
    rep.append(f'   straight trials with a negative mean wheel speed: {len(neg)} {neg[:5]}')
    for r in rows:
        if not r['straight'] and 'left_over_right' in r:
            inner = 'left' if r['direction'].lower().startswith(('l', 'ccw')) else 'right'
            ok = (r['left_over_right'] < 1.0) == (inner == 'left')
            rep.append(f"   {r['config']}/{r['trial']}: |left|/|right| = {r['left_over_right']:.2f}"
                       f" ({r['direction']}: {inner} wheels should be slower -> "
                       f"{'OK' if ok else 'MISMATCH'})")

    rep += ['', '3. Frames']
    dx = col('dx_steady_m', lambda r: r['straight'])
    rep.append(f'   straight trials with pos_x increasing over the steady window: '
               f'{int(np.sum(dx > 0))}/{np.sum(np.isfinite(dx))}')
    rep.append('   incline [deg]: mocap pitch mean (min..max), dz sign')
    for inc in sorted({r['incline_deg'] for r in straight}):
        p = col('pitch_deg', lambda r: r['straight'] and r['incline_deg'] == inc)
        dz = col('dz_steady_m', lambda r: r['straight'] and r['incline_deg'] == inc)
        rep.append(f'     {inc:+5.0f}: {np.nanmean(p):+6.1f} ({np.nanmin(p):+.1f}..{np.nanmax(p):+.1f})'
                   f', dz > 0 in {int(np.sum(dz > 0))}/{np.sum(np.isfinite(dz))}')

    rep += ['', '4. Timing']
    rep.append(f"   sample interval median {np.nanmedian(col('dt_median_s')):.3f} s, "
               f"largest gap {np.nanmax(col('dt_max_s')):.2f} s")
    rep.append(f"   rest before moving: median {np.nanmedian(col('rest_before_s')):.1f} s "
               f"(timeline: 20 s)")
    for inc_kind, sel in (('flat', lambda r: r['straight'] and r['incline_deg'] == 0.0),
                          ('slope', lambda r: r['straight'] and r['incline_deg'] != 0.0)):
        st = col('steady_s', sel)
        if len(st):
            rep.append(f'   steady window ({inc_kind}): median {np.nanmedian(st):.1f} s, '
                       f'min {np.nanmin(st):.1f} s')

    rep += ['', '5. Mean true slip (all wheels, steady window) by speed and incline: see slip_table.md']
    speeds = sorted({r['speed_cm_s'] for r in straight})
    incs = sorted({r['incline_deg'] for r in straight})
    lines = ['| speed [cm/s] | ' + ' | '.join(f'{i:+g} deg' for i in incs) + ' |',
             '|---|' + '---|' * len(incs)]
    for v in speeds:
        cells = []
        for i in incs:
            sl = col('slip_mean', lambda r, v=v, i=i: r['straight'] and r['speed_cm_s'] == v and
                     r['incline_deg'] == i)
            sl = sl[np.isfinite(sl)]
            cells.append(f'{np.mean(sl):.3f} ± {np.std(sl):.3f} (n={len(sl)})' if len(sl) else '')
        lines.append(f'| {v:g} | ' + ' | '.join(cells) + ' |')
    with open(os.path.join(out, 'slip_table.md'), 'w') as f:
        f.write('\n'.join(lines) + '\n')
    rep += lines

    if example:
        name, (t, mean_w, v_fwd, pitch, (a, b)) = example
        fig, axes = plt.subplots(2, 1, figsize=(9, 5), sharex=True)
        axes[0].plot(t, mean_w, label='mean wheel speed [rad/s]')
        axes[0].plot(t, v_fwd / R_S, label='mocap v / r_s [rad/s]')
        if b > a:
            for ax in axes:
                ax.axvspan(t[a], t[b - 1], color='#D9822B', alpha=0.15, lw=0)
        axes[0].legend(fontsize=8)
        axes[1].plot(t, pitch, label='mocap pitch [deg]')
        axes[1].legend(fontsize=8)
        axes[1].set_xlabel('t [s]')
        fig.suptitle(f'{name} (shaded: steady window)')
        fig.tight_layout()
        fig.savefig(os.path.join(out, 'example_trial.png'), dpi=110)
        plt.close(fig)

    text = '\n'.join(rep) + '\n'
    with open(os.path.join(out, 'report.txt'), 'w') as f:
        f.write(text)
    print(text, end='')
    print(f'outputs: {out}')


if __name__ == '__main__':
    main()
