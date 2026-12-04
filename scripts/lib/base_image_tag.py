"""Print the tag of NVIDIA's published Isaac ROS image that matches the isaac-ros-cli checkout.

Usage: base_image_tag.py <isaac-ros-cli dir>

NVIDIA tags the image with a hash of its Dockerfile and its apt build arguments (config/config.yaml),
so the tag can only be computed with NVIDIA's own code. Called by scripts/update-base inside a container
(the Isaac ROS image has yaml and termcolor). The architecture suffix (-amd64, -arm64-jetpack) is left off.
"""
import sys
from pathlib import Path

import yaml

cli_dir = Path(sys.argv[1])
sys.path.insert(0, str(cli_dir / "scripts" / "run_dev"))
import build_image_layers  # noqa: E402  (NVIDIA's script, path added above)

apt = yaml.safe_load((cli_dir / "config" / "config.yaml").read_text())["apt"]
build_args = [
    f"ISAAC_DEBIAN_KEY_URL={apt['key_url']}",
    f"ISAAC_DEBIAN_REPOSITORY={apt['repository']}",
    "ISAAC_DEBIAN_COMPONENTS=" + " ".join(apt["components"]),
]
if apt["distro"] != "auto":
    build_args.append(f"ISAAC_DEBIAN_DIST={apt['distro']}")

name = build_image_layers.get_image_name(
    "nvcr.io/nvidia/isaac/ros", ["isaac_ros"], "amd64", include_hash=True, build_args=build_args
)
print(name.removesuffix("-amd64"))
