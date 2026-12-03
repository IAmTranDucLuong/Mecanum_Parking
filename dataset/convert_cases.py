"""Convert accepted MentorPi ROS2 bags to LiDAR/action NPZ on Windows.
No ROS installation is required. Raw bags are never modified.
Encoding matches the original bag_to_npz.py: 100 range bins + validity mask.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import random
import sys

import numpy as np

GROUPS = ('forward_right', 'reverse_right', 'lateral_right',
          'forward_left', 'reverse_left', 'lateral_left')
TOPICS = {'/scan_raw': 'sensor_msgs/msg/LaserScan',
          '/controller/cmd_vel': 'geometry_msgs/msg/Twist'}


def encode_scan(msg, bins=100, clip=3.0):
    ranges = np.asarray(msg.ranges, dtype=float)
    angles = (msg.angle_min + np.arange(len(ranges)) * msg.angle_increment) % (2*np.pi)
    ids = np.minimum((angles / (2*np.pi) * bins).astype(int), bins-1)
    good = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
    values = np.full(bins, clip, dtype=float)
    mask = np.zeros(bins)
    np.minimum.at(values, ids[good], np.clip(ranges[good], 0, clip))
    mask[ids[good]] = 1
    return np.r_[values/clip, mask].astype(np.float32)


def convert(bag, entry, args):
    from rosbags.highlevel import AnyReader
    from rosbags.typesys import Stores, get_typestore
    scans, actions = [], []
    with AnyReader([bag], default_typestore=get_typestore(Stores.ROS2_HUMBLE)) as reader:
        connections = [c for c in reader.connections if c.topic in TOPICS]
        if {c.topic for c in connections} != set(TOPICS):
            raise ValueError('Missing scan or commanded Twist topic')
        for c in connections:
            if c.msgtype != TOPICS[c.topic]:
                raise ValueError('Unexpected message type: '+c.msgtype)
        for c, ns, raw in reader.messages(connections=connections):
            m = reader.deserialize(raw, c.msgtype)
            if c.topic == '/scan_raw':
                scans.append((ns, encode_scan(m)))
            else:
                actions.append((ns, [m.linear.x, m.linear.y, m.angular.z]))
    if not scans or not actions:
        raise ValueError('Empty scan/action stream')
    # Subtract the integer timestamp origin before floating-point conversion.
    origin = max(scans[0][0], actions[0][0])
    st = (np.array([s[0] for s in scans], dtype=np.int64)-origin)/1e9
    at = (np.array([a[0] for a in actions], dtype=np.int64)-origin)/1e9
    grid = np.arange(0, st[-1], 1/args.fps)
    if len(grid) < 2:
        raise ValueError('Fewer than two aligned frames')
    si = np.searchsorted(st, grid, side='right')-1
    ai = np.searchsorted(at, grid, side='right')-1
    ages = grid-st[si]
    if np.any(ages > args.max_scan_age):
        raise ValueError('Stale LiDAR interval; maximum age %.3fs' % ages.max())
    obs = np.stack([scans[i][1] for i in si])
    act = np.array([actions[i][1] for i in ai], dtype=np.float32)
    if not np.isfinite(obs).all() or not np.isfinite(act).all():
        raise ValueError('Non-finite observation/action')
    zero = np.all(np.abs(act) < 1e-6, axis=1)
    moving = np.any(np.abs(act) > 0.005, axis=1)
    i = len(zero)
    while i and zero[i-1]:
        i -= 1
    stop_s = float(grid[-1]-grid[i]) if i < len(grid) else 0.0
    meta = dict(source=str(bag), bag=entry['bag'], group=entry['group'],
                fps=args.fps, bins=100, clip_m=3.0, clock='bag_receipt',
                encoding='range_min_per_angle_bin_normalized_then_valid_mask',
                action='commanded_twist_zero_order_hold',
                action_fields=['vx','vy','wz'], duration_s=float(grid[-1]),
                max_scan_age_s=float(ages.max()),
                warning='Publisher identity is unknown. Commands must be joystick-only. '
                        'No TF rotation or camera synchronization is applied. '
                        'A held zero command does not prove physical parking success.')
    for key in ('layout_id', 'layout_note', 'bay_side_at_start', 'requires_rotation'):
        if key in entry:
            meta[key] = entry[key]
    row = dict(group=entry['group'], episode=bag.name, frames=len(grid),
               moving_frames=int(moving.sum()), duration_s=float(grid[-1]),
               zero_end_s=stop_s, invalid_fraction=float(1-obs[:,100:].mean()),
               max_scan_age_s=float(ages.max()), max_action_age_s=float((grid-at[ai]).max()))
    for j, name in enumerate(('vx','vy','wz')):
        row['min_'+name] = float(act[:,j].min())
        row['max_'+name] = float(act[:,j].max())
    return obs, act, grid, ages, grid-at[ai], meta, row


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--fps', type=int, default=10)
    p.add_argument('--max-scan-age', type=float, default=0.25)
    p.add_argument('--allow-failures', action='store_true', help='Explicitly split successfully converted bags even if other selected bags fail.')
    args = p.parse_args()
    if args.fps <= 0 or args.max_scan_age <= 0:
        p.error('FPS and maximum scan age must be positive')
    root = args.source.resolve()
    manifest_path = root/'collection_manifest.json'
    manifest_bytes = manifest_path.read_bytes()
    manifest = json.loads(manifest_bytes.decode('utf-8-sig'))
    entries = [e for e in manifest['episodes'] if e['status'] == 'accepted' and e['group'] in GROUPS]
    counts = {g: sum(e['group'] == g for e in entries) for g in GROUPS}
    print('Accepted counts:', counts, flush=True)
    if any(n < 7 for n in counts.values()):
        p.error('Need at least seven accepted episodes per normal-bay case')
    bags = []
    for e in entries:
        bag = (root/e['bag']).resolve()
        if root not in bag.parents or not (bag/'metadata.yaml').is_file():
            p.error('Invalid/missing bag: '+str(bag))
        bags.append(bag)
    if len(set(bags)) != len(bags):
        p.error('Duplicate accepted bag entries')
    # Use a new output folder to avoid mixing datasets or overwriting prior runs.
    if args.output.exists():
        p.error('Output already exists. Choose a new output directory.')
    args.output.mkdir(parents=True)
    (args.output/'collection_manifest.json').write_bytes(manifest_bytes)
    records, failures = [], []
    by_group = {g: [] for g in GROUPS}
    for number, (entry, bag) in enumerate(zip(entries, bags), 1):
        relative = Path(entry['group'])/(bag.name+'.npz')
        try:
            obs, act, t, sa, aa, meta, row = convert(bag, entry, args)
            dest = args.output/relative
            dest.parent.mkdir(exist_ok=True)
            np.savez_compressed(dest, observation=obs, action=act, t=t,
                                scan_age=sa, action_age=aa, metadata=json.dumps(meta))
            records.append(row)
            by_group[entry['group']].append(relative.as_posix())
            print('[%d/%d] %s | frames=%d moving=%d zero_end=%.1fs' %
                  (number, len(entries), relative, len(t), row['moving_frames'], row['zero_end_s']), flush=True)
        except Exception as exc:
            failures.append(dict(bag=entry['bag'], error=str(exc)))
            print('FAILED: %s: %s' % (bag.name, exc), flush=True)
    if records:
        with (args.output/'quality_report.csv').open('w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(records[0]))
            w.writeheader()
            w.writerows(records)
    (args.output/'failures.json').write_text(json.dumps(failures, indent=2), encoding='utf-8')
    if failures and not args.allow_failures:
        print('INCOMPLETE: %d failed. Inspect failures.json; no split was created.' % len(failures))
        return 1
    if any(len(names) < 7 for names in by_group.values()):
        print('INCOMPLETE: fewer than seven successful episodes in a case; no split created.')
        return 1
    split = dict(seed=42, manifest_sha256=hashlib.sha256(manifest_bytes).hexdigest(),
                 train=[], val=[], test=[])
    rng = random.Random(42)
    for group in GROUPS:
        names = sorted(by_group[group])
        rng.shuffle(names)
        split['val'].extend(names[:3])
        split['test'].extend(names[3:6])
        split['train'].extend(names[6:])
    (args.output/'split.json').write_text(json.dumps(split, indent=2), encoding='utf-8')
    print('DONE: %d episodes. Split: %d train / %d validation / %d test. Failed bags: %d.' %
          (len(records),len(split['train']),len(split['val']),len(split['test']),len(failures)))
    print('Review quality_report.csv before exporting to LeRobot.')
    print('Raw camera images remain in the bags; NPZ uses LiDAR and Twist only.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
