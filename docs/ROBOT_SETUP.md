# Robot setup and removable storage

## Existing vendor system

Use the working MentorPi M1 vendor image, container `MentorPi`, ROS Humble workspace `/home/ubuntu/ros2_ws`, and user `ubuntu`. Do not rebuild or replace the vendor workspace merely to run this project. The ROS drivers and gamepad must work before collection.

On the Pi host:

```bash
docker exec -it -u ubuntu -w /home/ubuntu MentorPi /bin/bash
```

Inside Docker:

```bash
source /opt/ros/humble/setup.bash
source /home/ubuntu/ros2_ws/install/setup.bash
ros2 run joy joy_enumerate_devices
```

The observed controller was `SHANWAN PS3/PC Gamepad`, ID 0. USB hub changes do not require GPIO remapping. Check `/dev/input/js*` on the host and joystick enumeration inside Docker; do not assume IDs persist.

Before every recording session, stop ACT and ensure only the intended joystick controls the base. Set the limits in the README, then inspect full-stick `/controller/cmd_vel` messages. Parameters alone are not verification.

Before policy drive mode, stop conflicting command publishers. Inside Docker:

```bash
ps -eo pid,args | grep -E '[p]eripherals/joystick_control|[/]app/(line_following|object_tracking|hand_gesture|lidar_controller)'
```

Use `kill -INT` with the actual PIDs shown. `lidar_controller` here is an application behavior node; it is not the raw LiDAR driver. Keep the base controller and the LiDAR driver running. Do not kill all processes containing the word lidar. Check `ros2 topic info /controller/cmd_vel --verbose`. The deployment program also checks conflicting publishers before and during motion.

## Removable data disk

The project used an extra SD card in a USB reader, not the operating-system card. It was formatted exFAT on Windows after NTFS errors were observed. Formatting erases data and is **not** part of normal session setup.

On the Pi host:

```bash
lsblk -o NAME,SIZE,FSTYPE,MOUNTPOINTS
docker inspect MentorPi --format '{{.HostConfig.Privileged}}'
```

The following commands apply **only after verifying** that the removable exFAT partition is `/dev/sda1`, its host mount is `/media/pi/SD`, and the existing container is privileged. Device names can change. The observed OS card was `/dev/mmcblk0`; leave it alone. Close file-manager windows on the removable disk first.

```bash
sudo umount /media/pi/SD
docker exec -u root MentorPi mkdir -p /mnt/usb_data
docker exec -u root MentorPi mount -t exfat -o rw,uid=1000,gid=1000,umask=0002 /dev/sda1 /mnt/usb_data
docker exec MentorPi df -h /mnt/usb_data
docker exec -u ubuntu MentorPi touch /mnt/usb_data/.write_test
docker exec -u ubuntu MentorPi rm /mnt/usb_data/.write_test
```

Do not mount the same filesystem read/write independently in host and container. If it is already mounted inside Docker, do not repeat the mount. The project used UID/GID 1000; confirm with `docker exec MentorPi id ubuntu` on another image.

The `df` output must identify the actual removable filesystem, not `overlay`. Use `--require-mount /mnt/usb_data` with the recorder to prevent silently recording into an unmounted directory on the small OS disk. The recorder also stops before a new episode if less than 512 MiB is free. Check again after every reboot; the mount is not automatically persistent.

After closing the recorder and all files, on the host:

```bash
docker exec -u root MentorPi sync
docker exec -u root MentorPi umount /mnt/usb_data
```

Wait for success before removing the reader. Copy the entire collection on Windows, including `collection_manifest.json`:

```powershell
robocopy F:\raw_parking6 D:\collectdata\raw_parking6 /E /Z /R:2 /W:2
```

Replace `F:` with the actual card drive. Verify copied counts and retain the original until backup is checked. Do not use `robocopy /MIR` for a backup because it can delete destination files.

## Inference environment

The working Pi environment is `/home/ubuntu/mentorpi_parking_project/.venv-act` inside Docker. ROS uses `/usr/bin/python3`; the policy worker uses `.venv-act/bin/python`. Keep them separate to avoid NumPy/ROS binary conflicts.

For a fresh Pi with Internet, create a Python 3.10 virtual environment after installing the matching OS `venv` package, then install compatible aarch64 Torch, torchvision and LeRobot dependencies. `requirements-pi-inference.txt` records the known versions, but it is not a complete cross-platform offline installer. Test `from lerobot.policies.act.modeling_act import ACTPolicy` before deployment.

For an offline Pi, collect **aarch64 Linux Python 3.10** wheels and their transitive dependencies while online; Windows wheels cannot be used. The prior setup used the official PyPA `virtualenv.pyz` bootstrap because `ensurepip` was missing. `pip --no-index --find-links=<wheelhouse>` then installs only local files. LeRobot's full dependency set may include packages unrelated to ACT with no suitable offline wheel (e.g. evdev); do not assume `--no-deps` is a complete installation. Preserve the already working ACT inference environment if present. No wheelhouse is bundled here.

Deployment does not need the extra data disk mounted unless you also choose to store logs/models there. Default models and logs are inside the existing project directory in Docker.
