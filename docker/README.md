# Docker

Used through `./amr` (see the root README).

Image layers:

```
NVIDIA's published Isaac ROS image   (pulled)
└─ RealSense layer                   (Jetson only)
   └─ Dockerfile.uet_amr             (rmw_zenoh_cpp + workspace apt deps)
```

| File | Purpose |
|---|---|
| `Dockerfile.uet_amr` | Our layer. |
| `isaac-ros-base` | Tag of NVIDIA's image. `./amr` adds `-amd64` or `-arm64-jetpack`. |
| `amr.env` | `ROS_DOMAIN_ID` and `RMW_IMPLEMENTATION`. Same on every machine. |
| `isaac-ros-cli/` | Submodule, NVIDIA `isaac-ros-cli` release 4.6. Used by `scripts/update-base` and the Jetson RealSense layer. |
| `.pkgxml/` | Generated stub `package.xml` files (name + dependencies only), so version edits don't rebuild the image. |

The container is `uet_amr_dev`. Its main process is the zenoh router (port 7447). `ros2/` is mounted into it.

## Upgrade Isaac ROS

```bash
git -C docker/isaac-ros-cli fetch
git -C docker/isaac-ros-cli checkout <release tag>
scripts/update-base
./amr --rebuild build
```
