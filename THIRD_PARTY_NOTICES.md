# Third-party software and attribution

This repository is an independent student project, not an official Hiwonder or NVIDIA product.

- [Hiwonder MentorPi-ROS, MentorPi-M1 branch](https://github.com/Hiwonder/MentorPi-ROS/tree/MentorPi-M1): existing robot firmware, ROS drivers, bringup and joystick teleoperation. These packages are not redistributed here; keep their upstream notices and license terms.
- [LeRobot](https://github.com/huggingface/lerobot), version 0.4.3: dataset format, processors, ACT model, optimizer and training CLI. Apache-2.0; follow its license and dependency notices. This team did not invent ACT or implement the upstream transformer.
- [Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware](https://arxiv.org/abs/2304.13705), Zhao et al., 2023: original ACT work. The project adapts its action representation to a mobile Mecanum base.
- [Rosbags](https://gitlab.com/ternaris/rosbags): cross-platform ROS bag reading and CDR deserialization. Follow upstream licensing.
- [Isaac Sim](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/): separately installed proprietary runtime; no NVIDIA runtime or robot USD/STL assets are shipped.
- [SpiderPi Pro imitation-learning project](https://github.com/SangHuynhVan272/spiderpi-pro-imitation-learning): reference for the organization of an end-to-end tutorial and bilingual documentation. Its robot-specific code is not copied into this repository.

The project's own contribution is the mobile parking task, joystick demonstrations, LiDAR encoding and alignment, recording/review workflow, dataset conversion, experiment organization, validation tooling, CPU deployment bridge, robot trials and analysis of simulation mismatch. Upstream weights, raw demonstrations, meshes and runtime dependencies are not included.
