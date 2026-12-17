#!/usr/bin/env bash
# Run the UET AMR sim in NVIDIA's Isaac Sim container: isaac.sh [--gui] [--obstacle] [--debug]
# Caches and logs are kept in ISAAC_SIM_HOME, so only the first start is slow.
set -euo pipefail
repo="$(cd "$(dirname "$(readlink -f "$0")")/../.." && pwd)"
home="${ISAAC_SIM_HOME:-$HOME/isaac-sim}"
image="nvcr.io/nvidia/isaac-sim:${ISAAC_SIM_TAG:-6.2.0}"

# The container runs as UID 1234, so its cache folders must be writable by anyone.
for dir in cache/kit cache/dotcache cache/computecache logs data documents; do
  [ -d "$home/$dir" ] || { mkdir -p "$home/$dir" && chmod 777 "$home/$dir"; }
done
for argument in "$@"; do
  [ "$argument" = --gui ] && xhost +local: >/dev/null
done

# Domain 37 and FastDDS keep the sim apart from the real robot (domain 36, zenoh). UDP only, because
# shared memory breaks between containers that run as different users.
exec docker run --rm --name isaac-sim --runtime=nvidia --gpus all --network=host \
  -e ACCEPT_EULA=Y -e PRIVACY_CONSENT=Y -e NVIDIA_DRIVER_CAPABILITIES=all -e NVIDIA_VISIBLE_DEVICES=all \
  -e ROS_DOMAIN_ID=37 -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e FASTDDS_BUILTIN_TRANSPORTS=UDPv4 \
  -e DISPLAY="${DISPLAY:-:0}" -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$home/cache/kit:/isaac-sim/kit/cache:rw" \
  -v "$home/cache/dotcache:/isaac-sim/.cache:rw" \
  -v "$home/cache/computecache:/isaac-sim/.nv/ComputeCache:rw" \
  -v "$home/logs:/isaac-sim/.nvidia-omniverse/logs:rw" \
  -v "$home/data:/isaac-sim/.local/share/ov/data:rw" \
  -v "$home/documents:/isaac-sim/Documents:rw" \
  -v "$repo:/repo:ro" \
  -u 1234:1234 -e HOME=/isaac-sim --entrypoint bash "$image" \
  -c "umask 000; ./python.sh /repo/scripts/sim/uet_amr_sim.py $*"
