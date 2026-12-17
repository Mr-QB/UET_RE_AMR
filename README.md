# UET_RE_AMR — Autonomous Mobile Robot

[![ROS2 Jazzy](https://img.shields.io/badge/ROS2-Jazzy-blue?logo=ros)](https://docs.ros.org/en/jazzy/)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)

Autonomous Mobile Robot (AMR) project developed by the Department of Robotics, University of Engineering and Technology, Vietnam National University, Hanoi.

---

## Requirements

Everything runs in Docker (ROS 2 Jazzy, Python 3.12, NVIDIA Isaac ROS); nothing else is installed on the host.

| | Robot | Dev PC |
|---|---|---|
| Hardware | Jetson Orin NX | x86_64, NVIDIA GPU |
| System | JetPack 7.2 | NVIDIA driver 595+ |
| Disk | 128+ GB NVMe | 32+ GB free |

On both:
- `git-lfs`
- [Docker Engine](https://docs.docker.com/engine/install/) and [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)

Check a machine with `./amr doctor`.

## Quick Start

```bash
git clone --recurse-submodules https://github.com/UET-RE/UET_RE_AMR.git
cd UET_RE_AMR

./amr setup     # udev rules, pull NVIDIA's image, build ours
./amr build     # colcon build inside the container
./amr run ros2 launch uet_amr_bringup bringup.launch.py
```

Add `foxglove:=true` to watch the robot from [Foxglove](https://foxglove.dev) on another machine: open a connection to `ws://<robot-ip>:8765`. It is view-only. Change the port with `foxglove_port:=<port>`.

Gamepad teleop starts with the robot: hold L2 and push the left stick (0.5 m/s and 0.8 rad/s at full deflection). Releasing L2 stops the robot. The pad overrides navigation through `twist_mux`, so anything else that drives the robot must publish to `/cmd_vel_nav`; control returns to it 0.5 s after L2 is released. Turn teleop off with `teleop:=false`. Speeds, buttons and priorities are in `ros2/src/uet_amr_teleop/config/`.

### Navigation

With bringup running, start Nav2 on a saved map (made with `slam.launch.py` and `save_map.launch.py`):

```bash
./amr run ros2 launch uet_amr_navigation navigation.launch.py map:=/workspaces/isaac_ros-dev/maps/304_gd2.yaml rviz:=true
```

In RViz, set where the robot is with *2D Pose Estimate*, then send a *Nav2 Goal*. Holding L2 takes over from Nav2 at any time.

### Simulation

Nav2 can be tested in [Isaac Sim](https://catalog.ngc.nvidia.com/orgs/nvidia/containers/isaac-sim) on a PC with an NVIDIA GPU. The sim uses its own ROS domain and middleware, so it cannot drive a real robot.

```bash
scripts/sim/isaac.sh --obstacle     # terminal 1; add --gui to watch
scripts/sim/ros.sh ros2 launch uet_amr_bringup bringup.launch.py sim:=true          # terminal 2
scripts/sim/ros.sh python3 /workspaces/scripts/sim/make_map.py /workspaces/isaac_ros-dev/maps
scripts/sim/ros.sh ros2 launch uet_amr_navigation navigation.launch.py sim:=true \
  map:=/workspaces/isaac_ros-dev/maps/sim_room.yaml                                  # terminal 3
scripts/sim/ros.sh python3 /workspaces/scripts/sim/test_nav2.py --obstacle           # terminal 4
```

Restart all of them together: the robot stack cannot follow sim time jumping back.

Other commands: `./amr doctor` (check requirements), `./amr shell` (open a shell in the container), `./amr gen-config` (after editing `common/config.yaml`), `./amr down` (remove it), `./amr` (usage).

---

## Repository Structure

```
UET_RE_AMR/
├── amr          # setup / build / run the robot software in Docker
├── common/      # shared by the ESP32 firmware and ROS 2: config.yaml and the link protocol
├── ros2/src/
│   ├── uet_amr_base/         # base launch: controllers, IMU bias fix + EKF, on top of the description and the ESP32 plugin
│   ├── uet_amr_bringup/      # top-level bringup: the base + RPLIDAR A3 + RealSense D435i
│   ├── uet_amr_description/  # URDF/xacro of the robot
│   ├── uet_amr_hardware/     # ros2_control plugin that talks to the ESP32
│   ├── uet_amr_navigation/   # SLAM, map saving and Nav2
│   ├── uet_amr_teleop/       # gamepad teleop and the mux that shares the motors with Nav2
│   └── uet_amr_protocol      # symlink to common/protocol/
├── firmware/
│   ├── uet_amr_hoverboard_controller/  # STM32 motor control & wheel odometry firmware
│   └── uet_amr_hardware_interface/     # ESP32 hardware bridge firmware (PlatformIO)
├── hardware/    # udev rules, electrical schematics, PCB layouts, mechanical CAD designs
├── docs/        # Guides
├── scripts/     # helpers used by amr
└── docker/      # Isaac ROS image layer and RMW settings
```

---

## Contributing and License

For details on branching, commit messages, and contribution guidelines, see [`CONTRIBUTING.md`](CONTRIBUTING.md)

This project is licensed under the MIT License. See the [`LICENSE`](LICENSE) file for details.

Copyright (c) 2026 Department of Robotics, University of Engineering and Technology, Vietnam National University, Hanoi.
