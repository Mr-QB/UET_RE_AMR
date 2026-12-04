# Docker

Used through `./amr`.

Image: NVIDIA's Isaac ROS image (`isaac-ros-base`) + RealSense layer (Jetson only) + `Dockerfile.uet_amr`.

- `amr.env`: ROS domain and RMW, same on every machine
- `isaac-ros-cli/`: submodule, NVIDIA release 4.6

## Upgrade Isaac ROS

```bash
git -C docker/isaac-ros-cli checkout <release tag>
scripts/update-base
./amr --rebuild build
```
