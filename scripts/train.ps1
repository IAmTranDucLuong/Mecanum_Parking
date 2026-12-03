param(
    [string]$Dataset = "data/lerobot_parking6/train",
    [string]$RepoId = "local/mentorpi_parking6_train",
    [string]$Output = "outputs/act_parking6_001",
    [int]$Steps = 20000
)
$ErrorActionPreference = "Stop"
$ProjectRoot = Split-Path $PSScriptRoot -Parent
Push-Location $ProjectRoot
try {
    python training/train_act.py `
      "--dataset.repo_id=$RepoId" `
      "--dataset.root=$Dataset" `
      --policy.type=act --policy.device=cuda --policy.push_to_hub=false `
      --policy.chunk_size=10 --policy.n_action_steps=1 `
      --batch_size=16 "--steps=$Steps" --save_freq=2000 --log_freq=200 `
      --num_workers=0 "--output_dir=$Output" --wandb.enable=false
    if ($LASTEXITCODE -ne 0) { throw "Training failed. Inspect the Python error above." }
} finally { Pop-Location }
