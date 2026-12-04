#!/usr/bin/env python3
"""fetch_mobility_data.py: get a subset of the RoSE Lab mobility dataset (Hopkins et al., iSpaRo 2025).

    fetch_mobility_data.py list  [--bucket B] [--region R] [--source-dir DIR]
    fetch_mobility_data.py fetch [--dry-run] [--yes] [--dest ~/mobility_data] [selection options]
    fetch_mobility_data.py list|fetch --layout field --source-dir DIR [--dry-run] [--yes]

Data goes to ~/mobility_data by default (outside the repo and OneDrive). Only Processed_Data.csv
files are fetched unless asked otherwise. Sources:
  - the public S3 bucket, read anonymously over HTTPS (no AWS CLI or credentials needed), or
  - --source-dir: a local or mounted copy with the same Trial_Data/ layout (lab drive, USB disk).

`list` prints the configuration folders (Speed_Radius_Direction_Inclination), how they parse,
trials per configuration, and the size of Off_Nominal_Data. `fetch` selects by default:
  - every flat (0 deg) straight-line configuration, all speeds,
  - straight-line slopes at -10, -5, +5, +10, +15, +20 deg, all speeds,
  - one turning configuration (5.0_120.0_Right_0.0) for the wheel-order check,
  - one raw Raw_Data/motor_data.mcap (first flat straight trial at 5 cm/s) for the unit check.
It prints the total size first and refuses more than --limit-gb (default 10) without --yes.

--layout field reads the lab's raw field-trial folders instead (the NAS copy, old RoSEy stack):
  Trial_<v>cm_<radius>radius_<slope>slope_Trial<i>_<MMDDYYYY>_<hh>_<mm>_<ss>/
    motor_bag/ imu_bag/ mocap_bag/   (MCAP + metadata.yaml: copied)
    cam_bag/ overhead_cam_bag/ <lidar ip>/   (skipped)
    results*/**/*.csv   (copied; mp4 and png skipped)
found anywhere under DIR. Files go to <dest>/field_trials/<path relative to DIR>. Folders that do
not match the Trial_ pattern (for example the 2024 UH Manoa bags) are ignored, and so are paths
matching --exclude-regex (BADTRIALS, Burnt_Motor_Data, test, MISC and calibration folders).
Selection, from folder names and the folder tree only, so it does not change while OneDrive syncs:
  - straight runs (radius inf) at each --field-slopes slope: --per-config trials per
    (speed, slope), spread across the sorted trial list (first, middle, last for 3), taking only
    trials whose tree has motor_bag, imu_bag, mocap_bag and a results folder;
  - turning runs at 0 deg: one trial per speed:radius pair in --turns (radius as in the folder
    name; 0 is turning in place), then, up to --turn-count, one trial each from other
    speed:radius pairs, spreading over the radii with the fewest picks so far.
--per-config 0 takes every straight trial per (speed, slope) that passes the other filters
(exclude, slopes, --rank-csv). Files not yet synced are
reported and picked up by a re-run.
--rank-csv FILE (from rank_field_trials.py) picks the cleanest instead: only trials that pass,
lowest score first, per (speed, slope) and per turning pair; unranked trials are left out.
--dest is used as given; without it field files go to ~/mobility_data/field_trials/. Each copy
writes selected_trials.csv in the destination and lists trial folders there that are no longer
selected; --prune deletes those (only inside the destination).

Straight-line configurations are recognized by --straight-regex on the radius and direction
fields (default: radius "inf"/"Inf"/"-1"/"999" or direction "Straight"); check with `list`.
"""

import argparse
import csv
import math
import os
import re
import shutil
import sys
import urllib.error
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

DEFAULT_BUCKET = 'rover-mobility-in-a-lunar-analogue-dataset'
DEFAULT_REGION = 'us-west-2'
LIMIT_BYTES = 10 * 1000 ** 3  # ask Ayo above this (raised from 5 GB on 2026-12-03)
S3_NS = '{http://s3.amazonaws.com/doc/2006-03-01/}'


class Config:
    """A configuration folder name, Speed_Radius_Direction_Inclination."""

    def __init__(self, name, straight_regex):
        self.name = name
        parts = name.split('_')
        self.ok = len(parts) == 4
        self.speed = self.radius = self.incline = math.nan
        self.direction = ''
        self.radius_text = ''
        if self.ok:
            try:
                self.speed = float(parts[0])
                self.radius_text = parts[1]
                self.direction = parts[2]
                self.incline = float(parts[3])
            except ValueError:
                self.ok = False
        self.straight = self.ok and bool(
            re.fullmatch(straight_regex, self.radius_text) or
            re.fullmatch(straight_regex, self.direction))

    def __repr__(self):
        return self.name


class S3Source:
    """Anonymous read access to a public S3 bucket."""

    def __init__(self, bucket, region):
        self.base = f'https://{bucket}.s3.{region}.amazonaws.com'

    def _list(self, prefix, delimiter=None):
        token = None
        while True:
            q = {'list-type': '2', 'prefix': prefix}
            if delimiter:
                q['delimiter'] = delimiter
            if token:
                q['continuation-token'] = token
            url = self.base + '/?' + urllib.parse.urlencode(q)
            try:
                with urllib.request.urlopen(url, timeout=60) as r:
                    root = ET.fromstring(r.read())
            except urllib.error.HTTPError as e:
                body = e.read().decode(errors='replace')
                code = re.search(r'<Code>(.*?)</Code>', body)
                sys.exit(f'S3 error {e.code} {code.group(1) if code else ""} for {self.base}. '
                         'Check --bucket/--region, or use --source-dir with a local copy.')
            yield root
            if root.findtext(S3_NS + 'IsTruncated') != 'true':
                return
            token = root.findtext(S3_NS + 'NextContinuationToken')

    def folders(self, prefix):
        out = []
        for root in self._list(prefix, '/'):
            out += [p.findtext(S3_NS + 'Prefix') for p in root.iter(S3_NS + 'CommonPrefixes')]
        return out

    def objects(self, prefix):
        """(key, size) for every object under prefix."""
        for root in self._list(prefix):
            for c in root.iter(S3_NS + 'Contents'):
                yield c.findtext(S3_NS + 'Key'), int(c.findtext(S3_NS + 'Size'))

    def download(self, key, dest):
        url = self.base + '/' + urllib.parse.quote(key)
        tmp = dest + '.part'
        with urllib.request.urlopen(url, timeout=120) as r, open(tmp, 'wb') as f:
            shutil.copyfileobj(r, f, 1 << 20)
        os.replace(tmp, dest)


class DirSource:
    """A local or mounted copy with the same layout."""

    def __init__(self, root):
        self.root = os.path.expanduser(root)
        if not os.path.isdir(self.root):
            sys.exit(f'--source-dir {self.root} is not a directory')

    def folders(self, prefix):
        d = os.path.join(self.root, prefix)
        if not os.path.isdir(d):
            return []
        return [prefix + n + '/' for n in sorted(os.listdir(d))
                if os.path.isdir(os.path.join(d, n))]

    def objects(self, prefix):
        base = os.path.join(self.root, prefix)
        for dirpath, _, files in os.walk(base):
            for f in files:
                p = os.path.join(dirpath, f)
                yield os.path.relpath(p, self.root), os.path.getsize(p)

    def download(self, key, dest):
        # Copy, never move. Write to .part first so an interrupted copy (for example a OneDrive
        # cloud-only file that fails to download) is not mistaken for a finished one.
        tmp = dest + '.part'
        shutil.copyfile(os.path.join(self.root, key), tmp)
        os.replace(tmp, dest)


FIELD_TRIAL_RE = re.compile(
    r'Trial_(?P<speed>[0-9.]+)cm_(?P<radius>.+?)radius_(?P<slope>-?[0-9.]+)slope_'
    r'Trial(?P<n>[0-9]+)_(?P<date>[0-9]{8})_[0-9_]+')
FIELD_BAGS = ('motor_bag', 'imu_bag', 'mocap_bag')
FIELD_DEST = 'field_trials'
FIELD_EXCLUDE = r'(?i)BADTRIALS|Burnt|testtrail|testbag|MISC|Calibration'
FIELD_SLOPES = '-25,-20,-15,-10,-5,0,5,10,15,20,25'
# 20 turning runs for the turn-bypass check: 3 speeds x 6 radii, plus 2 turns in place.
FIELD_TURNS = ','.join([f'{v}:{r}' for v in (1, 5, 10) for r in (-120, -80, -40, 40, 80, 120)] +
                       ['5:0', '10:0'])


def field_trials(root, exclude=None):
    """(relative trial dir, regex match) for every Trial_ folder under root, sorted by path.
    Paths matching exclude are skipped; a trial name seen twice is kept once (first path)."""
    out, seen = [], set()
    for dirpath, dirs, _ in os.walk(root):
        rel = os.path.relpath(dirpath, root)
        if exclude and rel != '.' and re.search(exclude, rel):
            dirs[:] = []
            continue
        dirs.sort()
        m = FIELD_TRIAL_RE.fullmatch(os.path.basename(dirpath))
        if m:
            dirs[:] = []  # a trial folder holds no further trials
            if m.group(0) not in seen:
                seen.add(m.group(0))
                out.append((rel, m))
    return sorted(out, key=lambda t: t[0])


def field_time_key(m):
    """Sort key: recording date and time from the folder name (MMDDYYYY_hh_mm_ss), then trial."""
    d = m['date']
    return (d[4:] + d[:4], m.group(0).rsplit(m['date'], 1)[1], int(m['n']))


def field_complete(root, rel):
    """True if the trial's folder tree has the three bags and a results folder."""
    try:
        subs = set(os.listdir(os.path.join(root, rel)))
    except OSError:
        return False
    return all(b in subs for b in FIELD_BAGS) and any(x.startswith('results') for x in subs)


def is_straight(radius_text, regex):
    """inf-style radius, or a radius so large (>= 1000) that it is a straight run."""
    if re.fullmatch(regex, radius_text):
        return True
    try:
        return abs(float(radius_text)) >= 1000
    except ValueError:
        return False


def spread(items, n):
    """n items spread evenly over the list (first, middle, last for n = 3)."""
    if len(items) <= n:
        return list(items)
    if n == 1:
        return [items[len(items) // 2]]
    return [items[round(i * (len(items) - 1) / (n - 1))] for i in range(n)]


def field_files(root, trial_rel):
    """(key, size) of the files to copy from one trial: motor/imu/mocap bags and results CSVs."""
    keys = []
    base = os.path.join(root, trial_rel)
    for dirpath, _, files in os.walk(base):
        top = os.path.relpath(dirpath, base).split(os.sep)[0]
        for f in files:
            take = top in FIELD_BAGS or (top.startswith('results') and f.lower().endswith('.csv'))
            if take:
                p = os.path.join(dirpath, f)
                keys.append((os.path.relpath(p, root), os.path.getsize(p)))
    return sorted(keys)


def field_list(src, args):
    trials = field_trials(src.root)
    if not trials:
        sys.exit(f'no Trial_ folders under {src.root}')
    print(f'{len(trials)} field trials')
    print(f'{"speed":>6} {"radius":>14} {"slope":>6} {"trial":>5} {"date":>9}  bags  csv  copy size')
    for rel, m in trials:
        keys = field_files(src.root, rel)
        bags = sorted({k.split(os.sep)[-2] for k, _ in keys if k.split(os.sep)[-2] in FIELD_BAGS})
        ncsv = sum(1 for k, _ in keys if k.endswith('.csv'))
        print(f'{m["speed"]:>6} {m["radius"]:>14} {m["slope"]:>6} {m["n"]:>5} {m["date"]:>9}  '
              f'{len(bags)}/3  {ncsv:>3}  {human(sum(s for _, s in keys)):>9}')


def field_pick(src, args):
    """List of selected trial dirs (relative), with a printed summary."""
    trials = [(rel, m) for rel, m in field_trials(src.root, args.exclude_regex)
              if field_complete(src.root, rel)]
    rank = None
    if args.rank_csv:
        with open(os.path.expanduser(args.rank_csv), newline='') as f:
            rank = {r['path']: float(r['score']) for r in csv.DictReader(f) if r['ok'] == '1'}
        trials = [(rel, m) for rel, m in trials if rel in rank]
        print(f'ranked: {len(trials)} passing trials from {args.rank_csv}')

    def choose(items, n):
        """n trials (0 = all), cleanest first with a rank, else spread over recording time."""
        if n == 0:
            return sorted(items, key=lambda rel: rank[rel]) if rank else list(items)
        return sorted(items, key=lambda rel: rank[rel])[:n] if rank else spread(items, n)

    slopes = [float(x) for x in args.field_slopes.split(',')]
    straight, turning = {}, {}
    for rel, m in sorted(trials, key=lambda t: field_time_key(t[1])):
        try:
            speed, slope = float(m['speed']), float(m['slope'])
        except ValueError:
            continue
        if is_straight(m['radius'], args.straight_regex):
            if slope in slopes:
                straight.setdefault((speed, slope), []).append(rel)
        elif slope == 0.0:
            try:
                turning.setdefault((speed, float(m['radius'])), []).append(rel)
            except ValueError:
                pass
    picked = []
    speeds = sorted({v for v, _ in straight})
    print(f'straight runs, up to {args.per_config} per (speed, slope); rows slope [deg], '
          f'columns speed [cm/s] {[int(v) if v.is_integer() else v for v in speeds]}')
    short = []
    for sl in slopes:
        row = []
        for v in speeds:
            got = choose(straight.get((v, sl), []), args.per_config)
            picked += got
            row.append(len(got))
            if args.per_config and len(got) < args.per_config:
                short.append(f'{v:g} cm/s {sl:+g} deg: {len(got)}')
        print(f'  {sl:+6.1f}  ' + ' '.join(f'{n:2d}' for n in row))
    if short:
        print('  fewer than asked: ' + '; '.join(short))
    used, missing = set(), []
    for pair in filter(None, args.turns.split(',')):
        v, r = (float(x) for x in pair.split(':'))
        got = choose(turning.get((v, r), []), 1)
        if got and (v, r) not in used:
            picked += got
            used.add((v, r))
        elif not got:
            missing.append(pair)
    nplan = len(used)
    while len(used) < args.turn_count:
        per_r = {}
        for v, r in used:
            per_r[r] = per_r.get(r, 0) + 1
        free = [k for k in turning if k not in used and turning[k]]
        if not free:
            break
        k = min(free, key=lambda k: (per_r.get(k[1], 0), k[1], k[0]))
        picked += choose(turning[k], 1)
        used.add(k)
    print(f'turning runs: {len(used)} ({nplan} from --turns'
          + (f'; not available: {", ".join(missing)}' if missing else '') + '); '
          + ', '.join(f'{v:g}:{r:g}' for v, r in sorted(used, key=lambda k: (k[1], k[0]))))
    return picked


def field_select(src, args):
    keys, unsynced = [], []
    trials = field_pick(src, args)
    args.selected_trials = trials
    for rel in trials:
        files = field_files(src.root, rel)
        if not any(k.endswith('.mcap') and os.sep + 'motor_bag' + os.sep in k for k, _ in files):
            unsynced.append(rel)
        keys += files
    print(f'{len(trials)} trials selected; {len(unsynced)} have no motor_bag MCAP yet '
          '(not synced, or not recorded): re-run later to pick them up')
    return keys


def human(n):
    for unit in ('B', 'KB', 'MB', 'GB', 'TB'):
        if n < 1000 or unit == 'TB':
            return f'{n:.1f} {unit}'
        n /= 1000.0


def configs(src, regex):
    return [Config(f.rstrip('/').split('/')[-1], regex) for f in src.folders('Trial_Data/')]


def cmd_list(src, args):
    cfgs = configs(src, args.straight_regex)
    if not cfgs:
        sys.exit('no configuration folders under Trial_Data/')
    bad = [c.name for c in cfgs if not c.ok]
    straight = [c for c in cfgs if c.straight]
    turning = [c for c in cfgs if c.ok and not c.straight]
    print(f'{len(cfgs)} configuration folders under Trial_Data/ '
          f'({len(straight)} straight, {len(turning)} turning, {len(bad)} unparsed)')
    print('examples:', ', '.join(c.name for c in cfgs[:8]))
    print('radius values:', sorted({c.radius_text for c in cfgs if c.ok}))
    print('direction values:', sorted({c.direction for c in cfgs if c.ok}))
    print('inclines:', sorted({c.incline for c in cfgs if c.ok}))
    print('speeds:', sorted({c.speed for c in cfgs if c.ok}))
    if bad:
        print('unparsed:', bad[:20])
    if args.trials:
        for c in cfgs:
            trials = src.folders(f'Trial_Data/{c.name}/')
            print(f'  {c.name}: {len(trials)} trials')
    off = list(src.objects('Off_Nominal_Data/'))
    print(f'Off_Nominal_Data: {len(off)} files, {human(sum(s for _, s in off))}')


def select(src, args):
    """List of (key, size) to fetch."""
    cfgs = [c for c in configs(src, args.straight_regex) if c.ok]
    inclines = [float(x) for x in args.inclines.split(',')] if args.inclines else []
    chosen = [c for c in cfgs if c.straight and (c.incline == 0.0 or c.incline in inclines)]
    chosen += [c for c in cfgs if c.name == args.turning]
    if not any(c.name == args.turning for c in cfgs):
        print(f'warning: turning configuration {args.turning} not found', file=sys.stderr)
    keys = []
    for c in chosen:
        for key, size in src.objects(f'Trial_Data/{c.name}/'):
            if key.endswith('/Processed_Data.csv'):
                keys.append((key, size))
    if args.motor_mcap:
        flat5 = sorted(c.name for c in cfgs if c.straight and c.incline == 0.0 and c.speed == 5.0)
        if flat5:
            for key, size in src.objects(f'Trial_Data/{flat5[0]}/'):
                if key.endswith('Raw_Data/motor_data.mcap'):
                    keys.append((key, size))
                    break
        else:
            print('warning: no flat straight 5 cm/s configuration for the motor_data.mcap',
                  file=sys.stderr)
    return keys


def cmd_fetch(src, args):
    keys = field_select(src, args) if args.layout == 'field' else select(src, args)
    total = sum(s for _, s in keys)
    print(f'{len(keys)} files, {human(total)}')
    if args.dry_run:
        for k, s in keys:
            print(f'  {human(s):>10}  {k}')
        return
    limit = args.limit_gb * 1000 ** 3
    if total > limit and not args.yes:
        sys.exit(f'{human(total)} is over {args.limit_gb:g} GB: rerun with --yes once Ayo has agreed')
    if args.dest:
        dest_root = os.path.expanduser(args.dest)
    else:
        dest_root = os.path.expanduser('~/mobility_data')
        if args.layout == 'field':
            dest_root = os.path.join(dest_root, FIELD_DEST)
    copied = skipped = 0
    for i, (key, size) in enumerate(keys, 1):
        dest = os.path.join(dest_root, key)
        if os.path.exists(dest) and os.path.getsize(dest) == size:
            skipped += 1
            continue
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        print(f'[{i}/{len(keys)}] {key} ({human(size)})')
        src.download(key, dest)
        copied += 1
    print(f'done: {dest_root} ({copied} copied, {skipped} already present)')
    if args.layout == 'field':
        field_manifest(dest_root, args)


def field_manifest(dest_root, args):
    """Write selected_trials.csv; report (and with --prune delete) trials no longer selected."""
    sel = set(args.selected_trials)
    with open(os.path.join(dest_root, 'selected_trials.csv'), 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['path'])
        for rel in sorted(sel):
            w.writerow([rel])
    stale = [rel for rel, _ in field_trials(dest_root) if rel not in sel]
    if not stale:
        return
    print(f'{len(stale)} trial folders in {dest_root} are no longer selected'
          + ('' if args.prune else ' (rerun with --prune to delete them):'))
    for rel in stale:
        print('  ' + rel)
        if args.prune:
            target = os.path.realpath(os.path.join(dest_root, rel))
            if target.startswith(os.path.realpath(dest_root) + os.sep):
                shutil.rmtree(target)


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('command', choices=['list', 'fetch'])
    ap.add_argument('--bucket', default=DEFAULT_BUCKET)
    ap.add_argument('--region', default=DEFAULT_REGION)
    ap.add_argument('--source-dir', help='local or mounted copy instead of S3')
    ap.add_argument('--layout', choices=['s3', 'field'], default='s3',
                    help='s3: Trial_Data/ dataset layout; field: raw lab Trial_ folders '
                         '(needs --source-dir)')
    ap.add_argument('--dest', help='default ~/mobility_data (field: ~/mobility_data/field_trials)')
    ap.add_argument('--straight-regex', default=r'(?i)inf|\+inf|-1|-1\.0|999|999\.0|straight')
    ap.add_argument('--inclines', default='-10,-5,5,10,15,20',
                    help='slope inclines to fetch besides 0 [deg], comma separated')
    ap.add_argument('--turning', default='5.0_120.0_Right_0.0')
    ap.add_argument('--no-motor-mcap', dest='motor_mcap', action='store_false')
    ap.add_argument('--trials', action='store_true', help='list: count trials per configuration')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--yes', action='store_true', help='allow more than --limit-gb')
    ap.add_argument('--limit-gb', type=float, default=LIMIT_BYTES / 1000 ** 3,
                    help='refuse a copy larger than this without --yes (Ayo: 10 GB local, '
                         '15 GB for the VIPER clean-runs copy)')
    ap.add_argument('--rank-csv', help='field: rank_field_trials.py output; pick the cleanest')
    ap.add_argument('--prune', action='store_true',
                    help='field: delete trial folders in --dest that are no longer selected')
    ap.add_argument('--per-config', type=int, default=3,
                    help='field: straight trials per (speed, slope); 0 = all of them')
    ap.add_argument('--field-slopes', default=FIELD_SLOPES,
                    help='field: straight-run slopes [deg], comma separated')
    ap.add_argument('--turns', default=FIELD_TURNS,
                    help='field: turning runs at 0 deg as speed:radius pairs, comma separated')
    ap.add_argument('--turn-count', type=int, default=20,
                    help='field: total turning runs (fills beyond --turns from other pairs)')
    ap.add_argument('--exclude-regex', default=FIELD_EXCLUDE,
                    help='field: skip trial paths matching this')
    args = ap.parse_args()
    if args.layout == 'field' and not args.source_dir:
        ap.error('--layout field needs --source-dir')
    src = DirSource(args.source_dir) if args.source_dir else S3Source(args.bucket, args.region)
    if args.layout == 'field' and args.command == 'list':
        field_list(src, args)
    else:
        (cmd_list if args.command == 'list' else cmd_fetch)(src, args)


if __name__ == '__main__':
    main()
