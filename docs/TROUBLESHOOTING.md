# Troubleshooting

| Symptom | Check / action |
|---|---|
| `ros2: command not found` | Enter Docker `MentorPi`, then source `/opt/ros/humble/setup.bash` and `/home/ubuntu/ros2_ws/install/setup.bash`. Host `pi` is not container `ubuntu`. |
| `docker: command not found` inside Docker | `exit` to the Pi host before Docker commands. |
| Both `.venv-sim` and `lerobot` appear | `deactivate` the venv, then `conda activate lerobot`; inspect `sys.executable`. |
| Empty scan/action stream | The bag has no usable messages on a required topic. Exclude it and inspect recording/startup; do not fabricate labels. |
| Converter stops after some failures | Inspect `failures.json`. Start a new output directory with `--allow-failures` only if intentionally accepting the successful subset. It never silently overwrites an old dataset. |
| Script cannot find the project | Run from repo root. The historical folder used `code__files`, with two underscores. A new clone may be elsewhere. |
| `KeyError: observation.state` in ACT | Use `training/train_act.py`; it applies the known environment-state device-access fix in memory for this LiDAR-only setup. |
| `WinError 1314` at checkpoint saving | See training notes; inspect the numbered checkpoint before resuming. |
| `Other cmd_vel publishers still running` | Stop the named behavior/joystick processes using current PIDs; keep base/LiDAR drivers. Do not bypass the guard. |
| `No fresh /scan_raw` / invalid bins | Check live scans, driver and USB power/connection. The guard uses receipt age and validity; do not relax it to make a failing trial move. |
| `Action expired` / inference >250 ms | Inspect CPU load and log timings. The hold budget starts when a fresh response is accepted. These faults stop the trial; they are not LiDAR position errors. |
| Simulation rotates but real robot differs | Compare encoded scans and model predictions with `dataset/diagnose_input.py --data <processed>`. Use the same LiDAR orientation, geometry, clipping and processors. |
| Isaac command `python -m isaacsim` exits | In the installed Isaac env use `isaacsim isaacsim.exp.full.kit`. Do not run `isaaclab.bat` from a folder that does not contain it. |
| Isaac setup edit not reflected | Stop the ACT test, save JSON and rerun `run_in_isaac.py` in Script Editor. Reset trial alone does not reread JSON. |
| USB path shows `overlay` | The removable disk is not mounted there. Stop recording; inspect `lsblk` and use `--require-mount`. |
| NTFS `volume is dirty` | Safely detach and repair with Windows disk checking after backup. Do not force-mount a corrupt volume to collect data. |
| `zsh: corrupt history file` | Shell history issue independent of ROS; it is not evidence that ROS or the recorder failed. |
