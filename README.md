# UET_RE_AMR — Autonomous Mobile Robot

[![ROS2 Jazzy](https://img.shields.io/badge/ROS2-Jazzy-blue?logo=ros)](https://docs.ros.org/en/humble/)
[![License](https://img.shields.io/badge/License-MIT-green)](LICENSE)

Autonomous Mobile Robot (AMR) project developed by the Department of Robotics, University of Engineering and Technology, Vietnam National University, Hanoi.

---

## Repository Structure

```
UET_RE_AMR/
├── ros2/src/
├── firmware/
│   └── amr_hardware_interface/     # ESP32 UART bridge for sensors/status
├── hardware/    # udev rules, electrical schematics, PCB layouts, mechanical CAD designs
├── docs/        # Setup and usage guides
├── scripts/     # amr: the one entry point (setup/build/shell/run/down), lib/
└── docker/      # Isaac ROS image layers, DDS settings, zenoh bridge, systemd unit
```

---

## Contributing and License

For details on branching, commit messages, and contribution guidelines, see [`CONTRIBUTING.md`](CONTRIBUTING.md)

This project is licensed under the MIT License. See the [`LICENSE`](LICENSE) file for details.

Copyright (c) 2026 Department of Robotics, University of Engineering and Technology, Vietnam National University, Hanoi.
