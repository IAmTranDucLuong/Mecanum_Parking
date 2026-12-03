MentorPi M1 ACT cases deployment: checkpoint 018000

Use the existing ROS Humble Docker container MentorPi and .venv-act environment.
No online installation is needed if the previous ACT deployment still works.
Copy the COMPLETE pretrained_model directory contents (not only model.safetensors)
to /home/ubuntu/mentorpi_parking_project/models/act_018000 inside Docker.
Copy this package beside the old mentorpi_act_robot package. Old model/code remain.

Preview (no motor publisher):
bash /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases/run_robot.sh

Drive for up to 15 seconds, per-axis linear limits 0.10 m/s, yaw 0.30 rad/s:
bash /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases/run_robot.sh --drive

Longer trial, only after observing initial behavior:
bash /home/ubuntu/mentorpi_parking_project/mentorpi_act_cases/run_robot.sh --drive --duration 45

Ctrl+C sends zero commands before ROS shutdown under normal process operation.
All other /controller/cmd_vel publishers must be stopped for drive mode.
Stop application/joystick command nodes only; keep the base controller and LiDAR.
This is NOT a joystick takeover/multiplexer: joystick node must not publish during drive.
Keep the physical stop/power control accessible and use clear space for the first trial.

LiDAR scan receipt, request/response and command-hold deadlines remain 250 ms.
At least 80/100 valid LiDAR bins are required. Faults stop the trial, not silently bypassed.
These are software checks; they do not protect against a frozen host or power loss.
Logs: /home/ubuntu/mentorpi_parking_project/outputs/real_eval/*.csv
Observe raw_vx/raw_vy/raw_wz and clamped vx/vy/wz separately.

The new policy supports yaw. The former driver always forced yaw to zero.
This driver DOES NOT automatically judge successful parking or correct model errors.
Some new demonstrations exceeded 0.10 m/s; clamping changes those commanded motions.
The first real trial should start close to a demonstrated pose in the same setup.
