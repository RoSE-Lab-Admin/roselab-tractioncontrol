#!/usr/bin/env python3
"""fetch_mobility_data.py: get a subset of the RoSE Lab mobility dataset (Hopkins et al., iSpaRo 2025).

    fetch_mobility_data.py list  [--bucket B] [--region R] [--source-dir DIR]
    fetch_mobility_data.py fetch [--dry-run] [--yes] [--dest ~/mobility_data] [selection options]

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
It prints the total size first and refuses more than 5 GB without --yes.

Straight-line configurations are recognized by --straight-regex on the radius and direction
fields (default: radius "inf"/"Inf"/"-1"/"999" or direction "Straight"); check with `list`.
"""

import argparse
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
LIMIT_BYTES = 5 * 1000 ** 3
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
        shutil.copyfile(os.path.join(self.root, key), dest)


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
    keys = select(src, args)
    total = sum(s for _, s in keys)
    print(f'{len(keys)} files, {human(total)}')
    if args.dry_run:
        for k, s in keys:
            print(f'  {human(s):>10}  {k}')
        return
    if total > LIMIT_BYTES and not args.yes:
        sys.exit(f'{human(total)} is over 5 GB: rerun with --yes once Ayo has agreed')
    dest_root = os.path.expanduser(args.dest)
    for i, (key, size) in enumerate(keys, 1):
        dest = os.path.join(dest_root, key)
        if os.path.exists(dest) and os.path.getsize(dest) == size:
            continue
        os.makedirs(os.path.dirname(dest), exist_ok=True)
        print(f'[{i}/{len(keys)}] {key} ({human(size)})')
        src.download(key, dest)
    print(f'done: {dest_root}')


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n\n')[0])
    ap.add_argument('command', choices=['list', 'fetch'])
    ap.add_argument('--bucket', default=DEFAULT_BUCKET)
    ap.add_argument('--region', default=DEFAULT_REGION)
    ap.add_argument('--source-dir', help='local or mounted copy instead of S3')
    ap.add_argument('--dest', default='~/mobility_data')
    ap.add_argument('--straight-regex', default=r'(?i)inf|\+inf|-1|-1\.0|999|999\.0|straight')
    ap.add_argument('--inclines', default='-10,-5,5,10,15,20',
                    help='slope inclines to fetch besides 0 [deg], comma separated')
    ap.add_argument('--turning', default='5.0_120.0_Right_0.0')
    ap.add_argument('--no-motor-mcap', dest='motor_mcap', action='store_false')
    ap.add_argument('--trials', action='store_true', help='list: count trials per configuration')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--yes', action='store_true', help='allow more than 5 GB')
    args = ap.parse_args()
    src = DirSource(args.source_dir) if args.source_dir else S3Source(args.bucket, args.region)
    (cmd_list if args.command == 'list' else cmd_fetch)(src, args)


if __name__ == '__main__':
    main()
