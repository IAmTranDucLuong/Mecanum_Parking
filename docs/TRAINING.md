# Training and evaluation notes

## Representation

Features: `observation.environment_state` float32 `(200,)`, `action` float32 `(3,)`. The first 100 values are clipped normalized min ranges; the last 100 are validity flags. The action order is vx, vy, wz, in m/s, m/s, rad/s. LeRobot processors and normalization artifacts are saved with the checkpoint and must travel with the weights. Do not normalize the vector a second time in deployment.

The export uses one generic task string. Case IDs are provenance, **not** an ACT conditioning input. Without additional inputs the model is not told whether to choose one of several valid maneuvers from an identical scan.

## CLI equivalent

From the repo root in the existing `lerobot` environment:

```powershell
python training/train_act.py `
  --dataset.repo_id=local/mentorpi_parking6_train `
  --dataset.root=data/lerobot_parking6/train `
  --policy.type=act --policy.device=cuda --policy.push_to_hub=false `
  --policy.chunk_size=10 --policy.n_action_steps=1 `
  --batch_size=16 --steps=20000 --save_freq=2000 --log_freq=200 `
  --num_workers=0 --output_dir=outputs/act_parking6_001 --wandb.enable=false
```

These arguments describe a new run, not a claim that it has been completed. Preserve package versions and the full train configuration. Export calculates each split's metadata; training must use only `train/` statistics, and evaluation must use the checkpoint's saved processors, not newly computed validation/test normalizers.

## Windows checkpoint symlinks

LeRobot 0.4.3 may raise WinError 1314 while creating `checkpoints/last` on Windows. A numbered checkpoint may already have been saved. Prefer enabling Windows Developer Mode with the computer owner's authorization, or running a terminal with the required symlink privilege. This repo does not silently change system permissions or replace files in site-packages.

After fixing the symlink permission, resume from the numbered checkpoint's saved configuration, for example:

```powershell
python training/train_act.py `
  --config_path=outputs/act_parking6_001/checkpoints/002000/pretrained_model/train_config.json `
  --resume=true
```

Use the actual checkpoint directory from your run. A resume keeps the same experiment/dataset. A new six-case dataset is not a resume of the historical mixed-case model.

## Offline validation interpretation

The validator reads all numbered checkpoints and the fixed validation list. Moving frames have any command beyond `[0.005,0.005,0.02]`; stopped frames are the complement. It reports per-axis MAE and a relative score comparing moving MAE to the always-zero baseline. Units must not be summed directly. Very small per-axis baselines can dominate the ratio; consult `case_and_episode_metrics.csv`.

No physical success, collisions, or true final pose can be inferred from these offline errors. Select a checkpoint on validation, freeze its configuration and hash, then evaluate once on the held-out test episodes and separately on independent robot trials. The current CLI is intentionally a validation selector; do not repoint validation to test while tuning.
