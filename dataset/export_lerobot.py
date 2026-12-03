"""Export MentorPi NPZ episodes using an existing, immutable episode split.
Compatible with the LeRobot 0.4.3 dataset creation API. No Hub upload.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import numpy as np


def inspect_episode(path):
    with np.load(path, allow_pickle=False) as d:
        o = d['observation']
        a = d['action']
        t = d['t']
        m = json.loads(str(d['metadata']))
        if o.ndim != 2 or o.shape[1] != 200 or a.shape != (len(o), 3):
            raise ValueError(f'Invalid observation/action shapes: {path}')
        if len(t) != len(o) or len(t) < 2 or not np.all(np.diff(t) > 0):
            raise ValueError(f'Invalid time vector: {path}')
        if not np.isfinite(o).all() or not np.isfinite(a).all() or not np.isfinite(t).all():
            raise ValueError(f'Non-finite data: {path}')
        if (m['fps'], m['bins'], m['clip_m']) != (10, 100, 3.0):
            raise ValueError(f'Unexpected preprocessing: {path}')
        if not np.all((o[:, :100] >= 0) & (o[:, :100] <= 1)):
            raise ValueError(f'Range bins outside [0,1]: {path}')
        if not np.isin(o[:, 100:], [0, 1]).all():
            raise ValueError(f'Invalid validity mask: {path}')
        return len(o), a.min(axis=0), a.max(axis=0)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path)
    p.add_argument('output', type=Path)
    p.add_argument('--repo-id', default='local/mentorpi_parking6')
    p.add_argument('--check-only', action='store_true')
    args = p.parse_args()
    root = args.source.resolve()
    raw_split = (root/'split.json').read_bytes()
    split = json.loads(raw_split)
    subsets = ('train', 'val', 'test')
    seen = set()
    resolved = {}
    hashes = {}
    for subset in subsets:
        names = split[subset]
        if not names:
            p.error('Empty split: '+subset)
        resolved[subset] = []
        frames = 0
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for name in names:
            path = (root/name).resolve()
            if root not in path.parents or path in seen or not path.is_file():
                p.error('Duplicate, missing or invalid episode path: '+name)
            seen.add(path)
            n, amin, amax = inspect_episode(path)
            frames += n
            lo, hi = np.minimum(lo, amin), np.maximum(hi, amax)
            hashes[name] = hashlib.sha256(path.read_bytes()).hexdigest()
            resolved[subset].append((name, path))
        print(f'{subset}: {len(names)} episodes, {frames} frames', flush=True)
        print('  action min [vx,vy,wz]:', lo, flush=True)
        print('  action max [vx,vy,wz]:', hi, flush=True)
    print('PRECHECK PASSED. No overlapping episodes.', flush=True)
    if args.check_only:
        return
    if args.output.exists():
        p.error('Output already exists. Choose a new output directory.')
    from lerobot.datasets.lerobot_dataset import LeRobotDataset
    args.output.mkdir(parents=True)
    features = {
        'observation.environment_state': {
            'dtype': 'float32', 'shape': (200,),
            'names': [f'range_{i}' for i in range(100)]+[f'valid_{i}' for i in range(100)]},
        'action': {'dtype': 'float32', 'shape': (3,), 'names': ['vx', 'vy', 'wz']},
    }
    index = {}
    for subset in subsets:
        ds = LeRobotDataset.create(
            repo_id=args.repo_id+'_'+subset, fps=10, root=args.output/subset,
            robot_type='mentorpi_m1', features=features, use_videos=False)
        index[subset] = []
        for episode_id, (name, path) in enumerate(resolved[subset]):
            with np.load(path, allow_pickle=False) as d:
                for obs, action in zip(d['observation'], d['action']):
                    ds.add_frame({
                        'observation.environment_state': obs.astype(np.float32),
                        'action': action.astype(np.float32),
                        'task': 'Park the Mecanum robot completely in the demonstrated bay and stop.',
                    })
                meta = json.loads(str(d['metadata']))
            ds.save_episode()
            index[subset].append(dict(episode_index=episode_id, source_npz=name,
                                      group=meta.get('group', Path(name).parts[0])))
            print(f'{subset}: {episode_id+1}/{len(resolved[subset])} saved', flush=True)
        ds.finalize()
    (args.output/'split.json').write_bytes(raw_split)
    (args.output/'episode_sources.json').write_text(json.dumps(index, indent=2), encoding='utf-8')
    (args.output/'source_hashes.json').write_text(json.dumps(hashes, indent=2), encoding='utf-8')
    for name in ('quality_report.csv', 'failures.json', 'collection_manifest.json'):
        if (root/name).is_file():
            shutil.copyfile(root/name, args.output/name)
    print('EXPORTED:', args.output.resolve())
    print('Train only on train/. Use val/ for checkpoint selection; reserve test/ for final evaluation.')
    print('Case/task text is metadata, not an ACT goal-conditioning input.')


if __name__ == '__main__':
    main()
