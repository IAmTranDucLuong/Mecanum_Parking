"""Offline ACT checkpoint selection on a fixed validation split.
Reports physical-unit MAE versus an always-zero baseline. Never drives a robot.
"""
import argparse
import csv
import json
import os
from pathlib import Path
import numpy as np

AXES = ('vx', 'vy', 'wz')


def metrics(truth, pred):
    moving = np.any(np.abs(truth) > np.array([0.005, 0.005, 0.02]), axis=1)
    err = np.abs(pred-truth)
    base = np.abs(truth)
    result = {'frames': len(truth), 'moving_frames': int(moving.sum())}
    for name, mask in (('all', np.ones(len(truth), bool)), ('moving', moving), ('stopped', ~moving)):
        for j, axis in enumerate(AXES):
            result[f'mae_{name}_{axis}'] = float(err[mask,j].mean()) if mask.any() else None
            result[f'zero_{name}_{axis}'] = float(base[mask,j].mean()) if mask.any() else None
    # Dimensionless comparison: each axis is scaled by its own zero baseline.
    ratios = []
    for axis in AXES:
        denominator = result[f'zero_moving_{axis}']
        if denominator is not None and denominator > 1e-6:
            ratios.append(result[f'mae_moving_{axis}']/denominator)
    result['moving_relative_score'] = float(np.mean(ratios)) if ratios else None
    return result


def write_csv(path, rows):
    if rows:
        with path.open('w', newline='', encoding='utf-8') as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0]))
            w.writeheader()
            w.writerows(rows)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('episodes', type=Path)
    p.add_argument('training_run', type=Path)
    p.add_argument('--device', default='cuda', choices=('cpu', 'cuda'))
    p.add_argument('--output', type=Path, default=Path('outputs/validation_parking6'))
    p.add_argument('--exported', required=True, type=Path, help='Exact LeRobot export root used for training.')
    args = p.parse_args()
    os.environ['HF_HUB_OFFLINE'] = '1'
    import torch
    from lerobot.policies.act.modeling_act import ACTPolicy
    from lerobot.policies.factory import make_pre_post_processors
    if args.device == 'cuda' and not torch.cuda.is_available():
        p.error('CUDA is unavailable. Activate the lerobot environment or use --device cpu.')
    source = args.episodes.resolve()
    split = json.loads((source/'split.json').read_text(encoding='utf-8'))
    val = split['val']
    if not val or len(set(val)) != len(val):
        p.error('Validation split is empty or duplicated')
    if set(val) & (set(split['train']) | set(split['test'])):
        p.error('Validation overlaps another split')
    # Confirm that export and validation use precisely the same source split.
    config_path = args.training_run/'checkpoints'
    checkpoints = sorted(d/'pretrained_model' for d in config_path.iterdir()
                         if d.is_dir() and d.name.isdigit() and (d/'pretrained_model/model.safetensors').is_file())
    if not checkpoints:
        p.error('No numbered ACT checkpoints found')
    exported_split = args.exported/'split.json'
    if not exported_split.is_file() or json.loads(exported_split.read_text()) != split:
        p.error('Source split differs from exported split, or exported split is missing')
    samples = []
    for name in val:
        path = (source/name).resolve()
        if source not in path.parents:
            p.error('Invalid episode path')
        with np.load(path, allow_pickle=False) as d:
            obs, act = d['observation'].copy(), d['action'].copy()
        if obs.shape != (len(act), 200) or act.shape != (len(obs), 3):
            p.error('Invalid shapes: '+name)
        if not np.isfinite(obs).all() or not np.isfinite(act).all():
            p.error('Non-finite data: '+name)
        samples.append((name, obs, act))
    if args.output.exists():
        p.error('Output already exists; use a new --output directory')
    args.output.mkdir(parents=True)
    (args.output/'split_used.json').write_text(json.dumps(split, indent=2), encoding='utf-8')
    print(f'Validation: {len(samples)} episodes, {sum(len(x[2]) for x in samples)} frames', flush=True)
    print('Units: vx,vy=m/s; wz=rad/s. Moving thresholds: .005,.005,.02.', flush=True)
    summary, details = [], []
    for checkpoint in checkpoints:
        step = int(checkpoint.parent.name)
        torch.manual_seed(42)
        policy = ACTPolicy.from_pretrained(str(checkpoint.resolve()))
        policy.to(args.device).eval()
        policy.config.device = args.device
        if policy.config.n_action_steps != 1:
            raise ValueError('This evaluator expects n_action_steps=1, matching deployment.')
        pre, post = make_pre_post_processors(
            policy.config, pretrained_path=str(checkpoint.resolve()),
            preprocessor_overrides={'device_processor': {'device': args.device},
                                    'normalizer_processor': {'device': args.device}},
            postprocessor_overrides={'unnormalizer_processor': {'device': args.device}})
        actual, predicted, per_group = [], [], {}
        for index, (name, obs, truth) in enumerate(samples, 1):
            policy.reset()
            for processor in (pre, post):
                reset = getattr(processor, 'reset', None)
                if callable(reset):
                    reset()
            predictions = []
            with torch.inference_mode():
                for frame in obs:
                    batch = pre({'observation.environment_state': torch.from_numpy(frame.astype(np.float32))})
                    action = post(policy.select_action(batch))
                    a = action.detach().cpu().numpy().reshape(-1)
                    if a.shape != (3,) or not np.isfinite(a).all():
                        raise ValueError('Invalid predicted action')
                    predictions.append(a)
            pred = np.stack(predictions)
            actual.append(truth)
            predicted.append(pred)
            group = Path(name).parts[0]
            per_group.setdefault(group, []).append((truth, pred))
            details.append(dict(step=step, scope='episode', name=name, **metrics(truth, pred)))
            print(f'Checkpoint {step}: episode {index}/{len(samples)}', flush=True)
        result = metrics(np.concatenate(actual), np.concatenate(predicted))
        summary.append(dict(step=step, checkpoint=str(checkpoint.resolve()), **result))
        for group, pairs in sorted(per_group.items()):
            details.append(dict(step=step, scope='case', name=group,
                **metrics(np.concatenate([x[0] for x in pairs]), np.concatenate([x[1] for x in pairs]))))
        print(f'\nCHECKPOINT {step}', flush=True)
        for label in ('all', 'moving', 'stopped'):
            print(label, [result[f'mae_{label}_{a}'] for a in AXES], flush=True)
        print('Always-zero moving:', [result[f'zero_moving_{a}'] for a in AXES], flush=True)
        print('Moving relative score (lower is better):', result['moving_relative_score'], flush=True)
        write_csv(args.output/'checkpoint_metrics.csv', summary)
        write_csv(args.output/'case_and_episode_metrics.csv', details)
        del policy, pre, post
        if args.device == 'cuda':
            torch.cuda.empty_cache()
    ranked = sorted((r for r in summary if r['moving_relative_score'] is not None),
                    key=lambda r: r['moving_relative_score'])
    write_csv(args.output/'ranking.csv', ranked)
    print('\nRANKING: step / moving relative score', flush=True)
    for r in ranked:
        print(r['step'], round(r['moving_relative_score'], 4), flush=True)
    print('Offline action error is not closed-loop parking success. Review case metrics before simulation.')
    print('Saved:', args.output.resolve())


if __name__ == '__main__':
    main()
