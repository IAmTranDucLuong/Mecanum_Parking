# MentorPi M1 Parking with Imitation Learning

[Tiếng Việt](README.vi.md)

LiDAR-based parking on the **Hiwonder MentorPi M1 Mecanum robot**, learned from the team's own joystick demonstrations with **LeRobot ACT**. This repository documents the procedure from robot setup and demonstrations to dataset conversion, training, checkpoint selection and deployment on the real KIT.

**Current task:** normal-bay parking from forward, reverse and lateral starting positions, with the bay on either side. **Six cases** are supported by the recording workflow. Rotate-and-reverse parking in a narrow bay is deferred to future work.

**Status:** the operator reported successful normal-bay trials on the real robot, including left-side trials. A controlled success-rate study and public demo video are still pending. The simplified Isaac scene failed to reproduce the same behavior; it is a diagnostic environment, not a validated digital twin.

> This repository does not contain the 30 GB raw dataset, trained weights, vendor ROS workspace or USD/mesh assets. [Historical experiment provenance](docs/RESULTS.md) distinguishes the existing mixed-case checkpoint from the new six-case workflow. No narrow-bay collection procedure is included.

## Contents

1. [Task and pipeline](#1-task-and-pipeline)
2. [Hardware and environments](#2-hardware-and-environments)
3. [PC installation](#3-pc-installation)
4. [Robot and storage setup](#4-robot-and-storage-setup)
5. [Joystick limits](#5-joystick-limits)
6. [Record and review demonstrations](#6-record-and-review-demonstrations)
7. [Convert and export](#7-convert-and-export)
8. [Train ACT](#8-train-act)
9. [Validate checkpoints](#9-validate-checkpoints)
10. [Deploy on the robot](#10-deploy-on-the-robot)
11. [Optional simulation](#11-optional-simulation)
12. [Report and reproduce](#12-report-and-reproduce)

## 1. Task and pipeline

The policy receives a 200-dimensional LiDAR vector and predicts body-frame velocity commands `[vx, vy, wz]`. It is a continuous-command mobile robot policy, not a joint-position arm policy. The ROS controller converts Twist commands to the base's wheel actuation.

```mermaid
flowchart TD
    A[Joystick demonstrations on real M1] --> B[ROS bags and acceptance manifest]
    B --> C[LiDAR encoding and command alignment at 10 Hz]
    C --> D[Whole-episode train / validation / test split]
    D --> E[LeRobot ACT training]
    E --> F[Checkpoint selection on validation]
    F --> G[CPU inference on Pi with ROS command guard]
    G --> H[Real KIT trials and evidence]
```

| Case | Starting condition | Demonstration |
|---|---|---|
| `forward_right`, `forward_left` | Robot has not yet reached the bay | Drive forward to align, move sideways into bay, stop |
| `reverse_right`, `reverse_left` | Robot has passed the bay | Reverse to align, move sideways into bay, stop |
| `lateral_right`, `lateral_left` | Robot is alongside the bay | Move sideways into bay, correct, stop |

Left/right describes the bay side relative to the robot at the start. Each episode is a **complete parking attempt**, not an isolated motion command. Proposed success: the entire footprint is inside the marked bay, no contact, and the robot remains stopped for at least three seconds.

Measure bay length, depth, box dimensions, rear clearance, robot footprint and start poses. The observed robot footprint is about 25 × 18 cm; a 35 cm gap alone does not establish sufficient bay depth. Wall thickness and usable bay depth are different measurements.

## 2. Hardware and environments

| Location | Environment | Purpose |
|---|---|---|
| Windows PC | Conda `lerobot`, Python 3.10 | Conversion, LeRobot, CUDA training/validation, optional ACT simulation server |
| Windows PC | Existing `env_isaaclab`, Isaac Sim 5.1 | Optional simulator UI; separate from LeRobot |
| Raspberry Pi host | Vendor system, account `pi` | SSH, Docker and removable disk |
| Docker `MentorPi` | Ubuntu / ROS 2 Humble, account `ubuntu` | Drivers, joystick, rosbag, ROS command process |
| Inside Docker | Existing `.venv-act`, Python 3.10 aarch64 | CPU ACT inference worker |

Relevant topics:

| Topic | Use |
|---|---|
| `/scan_raw` | `sensor_msgs/msg/LaserScan`, policy observation |
| `/controller/cmd_vel` | `geometry_msgs/msg/Twist`, demonstration action and policy output |
| `/joy` | Gamepad evidence |
| `/tf`, `/tf_static` | Recorded geometry evidence |
| `/ascamera/camera_publisher/rgb0/image` | Recorded RGB evidence; **not an input to this LiDAR-only ACT model** |

This assumes the existing vendor ROS installation works. See [robot setup](docs/ROBOT_SETUP.md) and [troubleshooting](docs/TROUBLESHOOTING.md).

## 3. PC installation

Clone this repository, then open its root in VS Code:

```powershell
git clone https://github.com/IAmTranDucLuong/Mecanum_Parking.git
cd Mecanum_Parking
```

Reuse the existing `lerobot` environment if it works; do not activate `.venv-sim` at the same time.

```powershell
conda create -n lerobot python=3.10 -y
conda activate lerobot
python -m pip install torch==2.7.1 torchvision==0.22.1 --index-url https://download.pytorch.org/whl/cu128
python -m pip install -r requirements-pc.txt
python -c "import sys, torch; print(sys.executable); print(torch.__version__, torch.cuda.is_available())"
```

The CUDA wheel command matches the Windows RTX 5070 Ti setup used in this project. Select an appropriate official PyTorch build for another GPU/OS; keep the recorded package versions for reproduction. A GPU is not required just to convert bags.

## 4. Robot and storage setup

Connect to the robot's current IP, for example:

```powershell
ssh pi@192.168.149.1
```

On the **Pi host**, enter the existing container:

```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi /bin/bash
```

Inside Docker:

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
ros2 topic list -t
```

For a 256 GB SD card connected through a USB reader, mount it into the privileged container as `/mnt/usb_data`. See the [storage guide](docs/ROBOT_SETUP.md#removable-data-disk). Confirm `df -h /mnt/usb_data` shows the removable disk (about 238 GiB), **not the 57 GiB overlay**. Do not format or mount a guessed device name.

Copy `dataset/record_cases.py` from this repository into `/home/ubuntu/mentorpi_parking_project/dataset/` inside Docker. The recorder uses only the Python standard library and the installed ROS CLI.

## 5. Joystick limits

Stop ACT before teleoperation. Do not run two joystick-control nodes. Find the existing joystick process inside Docker, stop its actual PID with `kill -INT <PID>`, then start one limited node:

```bash
export MACHINE_TYPE=MentorPi_Mecanum
ros2 run peripherals joystick_control --ros-args \
  -r __node:=joystick_control \
  -p max_linear:=0.10 \
  -p max_angular:=0.30 \
  -p disable_servo_control:=true
```

Leave that terminal open. In another Docker terminal with ROS sourced, verify full-stick commands on `/controller/cmd_vel`; do not assume the parameters took effect. Expected limits: about ±0.10 m/s on each linear axis and ±0.30 rad/s yaw. The historical dataset contains some commands up to 0.20 m/s; that inconsistency is documented, not silently relabeled.

## 6. Record and review demonstrations

Set up the right bay first. Keep the layout fixed within a case and vary starting poses slightly. Do not record reset movements. In Docker with ROS sourced:

```bash
python3 /home/ubuntu/mentorpi_parking_project/dataset/record_cases.py \
  --output /mnt/usb_data/raw_parking6 --require-mount /mnt/usb_data
```

- Target: 20 accepted episodes per case, **120 total**. Automatic order: forward/reverse/lateral RIGHT, layout-change pause, forward/reverse/lateral LEFT.
- Enter starts recording. Wait for rosbag to announce recording and topic subscription before moving.
- Finish parking, release the joystick, stand still 3–4 s, then Enter closes the bag.
- Enter keeps a successful episode; `r` rejects and retries; `q` exits at a prompt.
- A rejected bag remains on disk but is excluded by the acceptance manifest.
- Resume left-side collection with `--side left`. `--list` lists cases without ROS.

The recorder does not command the robot. Closing a bag does not stop motion. The `.recorder.lock`, manifest and all accepted bag folders must travel together when copying a collection.

At the end, close the recorder, run `sync`, exit Docker and unmount the disk before removal. Copy the complete collection to the PC; do not commit raw camera bags to GitHub.

## 7. Convert and export

On Windows, from this repository root:

```powershell
conda activate lerobot
python dataset/convert_cases.py D:/collectdata/raw_parking6 data/processed_parking6
python dataset/export_lerobot.py data/processed_parking6 data/lerobot_parking6
```

The converter selects **only six normal-bay groups** from accepted manifest entries. It can read the historical `raw_cases_160` folder without converting the deferred groups:

```powershell
python dataset/convert_cases.py D:/collectdata/raw_cases_160 data/processed_parking6 --allow-failures
```

Use `--allow-failures` only after reviewing the failure report. In the historical collection, two normal-bay bags had empty scan/action streams. Filtering the original collection to the six current groups should yield **118 usable episodes**, split **82 train / 18 validation / 18 test**. These are derived counts; verify the actual converter report. A new complete 120-episode collection yields 84/18/18.

Preprocessing is causal: bag-receipt timestamps, latest available scan and Twist on a 10 Hz grid; 100 angular min-range bins clipped at 3 m and divided by 3, followed by a 100-value validity mask. Invalid readings are not zero distance. No scan TF rotation, camera synchronization or odometry feedback is added. Commands are held between publications; command age is reported. A trailing held-zero command alone is not proof of physical parking success.

Review `quality_report.csv`, `failures.json` and `split.json`. Exports contain `train/`, `val/`, `test/`, exact source mappings and NPZ hashes. Splits are whole-episode, fixed seed 42, with three validation and three test episodes per group. Similar neighboring collection trials may still be correlated; independent-session testing is future work.

## 8. Train ACT

```powershell
powershell -ExecutionPolicy Bypass -File scripts/train.ps1
```

The process-scoped script invocation does not change the machine's permanent execution policy. Alternatively run the equivalent CLI through `python training/train_act.py`.

Defaults: ACT, LiDAR environment state 200, action 3, CUDA, chunk 10, one action executed per inference, batch 16, 20,000 steps, checkpoint every 2,000, lr 1e-5, seed 1000, workers 0, no Hub upload. `training/train_act.py` applies the known LiDAR-only device-access compatibility fix **in memory**, without editing the installed LeRobot files. The ResNet default is not evidence that images are consumed: this model is LiDAR-only.

A new run is written to `outputs/act_parking6_001`. Use a new output name for subsequent experiments. It is a new six-case training run; it is not identical to the historical mixed-case checkpoint. See [training notes](docs/TRAINING.md) for checkpoint saving on Windows and restart behavior.

## 9. Validate checkpoints

```powershell
python training/validate_act.py data/processed_parking6 outputs/act_parking6_001 `
  --exported data/lerobot_parking6 --device cuda --output outputs/validation_parking6
```

This uses validation only, checks the exact export split, resets policy state between episodes and reports MAE for moving/stopped frames and each case. It compares against always-zero commands. The ranking averages dimensionless per-axis moving MAE ratios; tiny baseline values can inflate a case score. Read physical-unit errors as well. Reserve the test split for final evaluation after checkpoint selection. The current validator does not automatically score the final test set.

The historical mixed-case run selected step 18,000 (relative score 0.4389). That result must not be presented as a six-case-only training or success-rate result.

## 10. Deploy on the robot

Use the existing `.venv-act` inference environment inside Docker; keep system Python for ROS. The worker loads the checkpoint processors and computes actions on CPU. Online installation is not needed on an already configured Pi. [Pi environment notes](docs/ROBOT_SETUP.md#inference-environment) explain the offline setup constraints.

Copy the **entire** selected `pretrained_model` directory contents to a model folder inside Docker, e.g. `/home/ubuntu/mentorpi_parking_project/models/act_018000/`. Include JSON/processor files, not just `model.safetensors`. Copy `deployment/mentorpi_act_cases` to `/home/ubuntu/mentorpi_parking_project/mentorpi_act_cases`.

Stop other `/controller/cmd_vel` publishers (joystick and application behavior nodes); keep LiDAR and base drivers. The guard refuses drive mode while another publisher exists. It is not a joystick takeover multiplexer.

```bash
# Inside Docker; preview prints predictions without creating a motor publisher.
bash /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases/run_robot.sh \
  --model /home/ubuntu/mentorpi_parking_project/models/act_018000

# Real movement; first trial lasts at most 15 seconds.
bash /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases/run_robot.sh \
  --model /home/ubuntu/mentorpi_parking_project/models/act_018000 --drive
```

For a newly trained model choose its own folder and pass `--model` explicitly. The `act_018000` name identifies the historical experiment, not a bundled checkpoint. Default limits: ±0.10 m/s **per linear axis**, ±0.30 rad/s yaw; diagonal speed can therefore reach about 0.141 m/s. CPU inference in previous trials was about 66–123 ms; 10 Hz is a target, not a guaranteed achieved rate.

Ctrl+C requests zero commands; normal shutdown also publishes zeros. Scan receipt, pending inference and action-hold limits are 250 ms, and at least 80/100 LiDAR bins must be valid. Faults end the trial. These software checks are not a hardware emergency stop or proof of obstacle clearance; keep the physical stop accessible. The model can still choose a wrong action with valid sensors. Logs include raw and clamped action separately in `outputs/real_eval/` inside Docker. A 45 s limit can be requested with `--duration 45` after initial behavior is observed.

## 11. Optional simulation

Isaac is not required to train or run the policy. The included scene uses ideal planar kinematics, rectangular collision checks and synthetic LiDAR, not a calibrated wheel/contact model. Robot USD/meshes must be supplied separately under `assets/mentorpi_m1/` with all referenced configuration files.

- In `lerobot`, start `python isaac_parking/act_server.py --checkpoint <pretrained_model> --device cuda`.
- In a separate `env_isaaclab` terminal, launch `isaacsim isaacsim.exp.full.kit`.
- In Isaac's Script Editor, set `p` to the **absolute path** of `isaac_parking/run_in_isaac.py`, set `__file__ = p`, then run `exec(compile(open(p, encoding='utf-8').read(), p, 'exec'))`.
- Use the ACT Parking buttons; the test does not require timeline Play. Stop the test and rerun the editor after setup changes.

Outer room boundaries are disabled by default in visualization, LiDAR and collision checks. The floor is still drawn. Only configured obstacle rectangles participate in analytic scans/collisions; manually adding a mesh does not update the sensor model. Bay depth is illustrative until measured. Removing outer walls does not recreate an open lab full of furniture. In the recorded investigation, simulated and nearest real observations differed by about 0.46 m averaged over clipped valid range bins; the real policy behaved differently. Do not claim simulated success or failure as real KIT evidence.

## 12. Report and reproduce

- [Results and provenance](docs/RESULTS.md): observed results, historical split, limitations and deferred narrow-bay work.
- [Development procedure](docs/DEVELOPMENT_PROCEDURE.md): evidence checklist for the six-step imitation-learning report.
- [Robot setup](docs/ROBOT_SETUP.md), [training](docs/TRAINING.md), [troubleshooting](docs/TROUBLESHOOTING.md).
- `evidence/real_trials_template.csv`: record case, fixed checkpoint hash, layout, success criteria, video and log for each independent trial. Do not infer success from action MAE.

Hardware-free checks:

```powershell
python -m pip install -r requirements-test.txt
python -m pytest -q
```

| Folder | Contents |
|---|---|
| `dataset/` | Six-case recorder, accepted-only conversion, export, input diagnostics |
| `training/`, `scripts/train.ps1` | ACT compatibility entry point, training and validation |
| `deployment/mentorpi_act_cases/` | ROS process and separate CPU inference worker |
| `isaac_parking/` | Optional illustrative simulator and ACT localhost server |
| `configs/`, `docs/`, `evidence/` | Case plan, reproducibility notes, result records |
| `tests/` | Hardware-free regression checks; no claim of robot integration coverage |

Code: [MIT](LICENSE). See [third-party notices](THIRD_PARTY_NOTICES.md) for LeRobot, ACT, Hiwonder and the reference tutorial. Team: Tran Duc Luong and Chien; detailed individual contributions remain to be completed by the team.
