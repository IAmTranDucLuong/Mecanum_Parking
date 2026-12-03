"""Compare the simulated LiDAR input with real training observations.
Run only after stopping the Isaac ACT test. The localhost server stays open.
No motor commands, configuration edits, or policy training are performed.
"""
import argparse
from datetime import datetime
import json
from pathlib import Path
import sys
import urllib.request
import numpy as np


def rpc(url, endpoint, payload=None):
    data = None if payload is None else json.dumps(payload, allow_nan=False).encode()
    req = urllib.request.Request(url.rstrip('/')+endpoint, data=data,
                                 headers={'Content-Type':'application/json'})
    with urllib.request.urlopen(req, timeout=15) as response:
        return json.load(response)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--data', type=Path, default=Path('data/processed_parking6'))
    p.add_argument('--setup', type=Path, default=Path('isaac_parking/setup.json'))
    args = p.parse_args()
    setup = args.setup.resolve()
    sys.path.insert(0, str(setup.parent))
    from parking_math import lidar, encode_scan
    cfg = json.loads(setup.read_text(encoding='utf-8-sig'))
    url = cfg.get('server_url','http://127.0.0.1:8765')
    health = rpc(url, '/health')
    print('SERVER:', health, flush=True)
    print('Setup:', setup, flush=True)
    print('Start:', cfg['start'], flush=True)
    scan, _, _ = lidar(np.asarray(cfg['start'], float), cfg)
    sim = encode_scan(scan, cfg)
    if sim.shape != (200,) or not np.isfinite(sim).all():
        raise ValueError('Expected finite 200-D simulated observation')

    def predict(obs):
        # Each comparison is an independent single observation, not a rollout.
        rpc(url, '/reset', {})
        reply = rpc(url, '/predict', {'observation':obs.tolist(),'sequence':1})
        a = np.asarray(reply['action'], float)
        if a.shape != (3,) or not np.isfinite(a).all():
            raise ValueError('Invalid server action')
        return a.tolist()

    sim_action = predict(sim)
    print('SIM START ACT [vx,vy,wz]:', sim_action, flush=True)
    print('SIM invalid fraction:', float(1-sim[100:].mean()), flush=True)
    split = json.loads((args.data/'split.json').read_text(encoding='utf-8'))
    nearest, controls = [], {}
    for name in split['train']:
        with np.load(args.data/name, allow_pickle=False) as d:
            obs, acts = d['observation'], d['action']
            if obs.shape != (len(acts),200):
                raise ValueError('Unexpected shape: '+name)
            error = np.abs(obs-sim).mean(axis=1)
            group = Path(name).parts[0]
            # Keep a few nearest frames from each episode, including stopped frames.
            for i in np.argsort(error)[:3]:
                i = int(i)
                both_valid = (obs[i,100:] > .5) & (sim[100:] > .5)
                nearest.append(dict(
                    episode=name, group=group, frame=i, time_s=float(d['t'][i]),
                    observation_mae=float(error[i]),
                    valid_mask_disagreement=float(np.abs(obs[i,100:]-sim[100:]).mean()),
                    range_mae_m_valid=float(np.abs(obs[i,:100][both_valid]-sim[:100][both_valid]).mean()*3) if both_valid.any() else None,
                    real_invalid_fraction=float(1-obs[i,100:].mean()),
                    expert=acts[i].tolist(), observation=obs[i].copy()))
            # One clearly active training frame per case, to check model behavior on real inputs.
            moving = np.any(np.abs(acts)>np.array([.005,.005,.02]), axis=1)
            ids = np.flatnonzero(moving)
            if len(ids) and group not in controls:
                i = int(ids[len(ids)//2])
                controls[group] = dict(episode=name, frame=i, expert=acts[i].tolist(), observation=obs[i].copy())
    nearest.sort(key=lambda x:x['observation_mae'])
    report = dict(server=health, setup=cfg, sim_action=sim_action,
                  sim_invalid_fraction=float(1-sim[100:].mean()), nearest=[], real_controls=[])
    print('\nNEAREST REAL TRAINING FRAMES:', flush=True)
    for item in nearest[:8]:
        obs = item.pop('observation')
        item['act'] = predict(obs)
        report['nearest'].append(item)
        print(json.dumps(item), flush=True)
    print('\nACT ON ACTIVE REAL INPUTS (one frame per case):', flush=True)
    for group, item in sorted(controls.items()):
        obs = item.pop('observation')
        item.update(group=group, act=predict(obs))
        report['real_controls'].append(item)
        print(json.dumps(item), flush=True)
    rpc(url, '/reset', {})
    dest = Path('outputs/input_diagnostics')/datetime.now().strftime('%Y%m%d_%H%M%S_%f')
    dest.mkdir(parents=True)
    (dest/'diagnosis.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    np.savez_compressed(dest/'sim_input.npz', observation=sim)
    print('\nSaved:', dest.resolve(), flush=True)
    print('This is an input diagnostic, not a closed-loop success test.')


if __name__ == '__main__':
    main()
