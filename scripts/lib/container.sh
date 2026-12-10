# The dev container: one long-lived container, started from the image in image.sh.
#
# Its main process is the zenoh router (rmw_zenohd) that every ROS node on this machine connects to.
# ros2/ is mounted into it, so build/ install/ log/ stay on the host. RMW and domain: docker/amr.env.

CONTAINER_NAME=uet_amr_dev
WORKSPACE=/workspaces/isaac_ros-dev                  # where ros2/ appears inside the container
ENV_FILE="$REPO_ROOT/docker/amr.env"
ROS_BASE_SETUP='source /opt/ros/jazzy/setup.bash'
ROS_SETUP="$ROS_BASE_SETUP; [ -f install/setup.bash ] && source install/setup.bash"
ROUTER_COMMAND='exec ros2 run rmw_zenoh_cpp rmw_zenohd'


# --- Host quirks the container has to work around ----------------------------------------------------

# The container runs as the host user, so it needs the host's GPU device groups.
gpu_group_ids() { getent group video render | cut -d: -f3 | sort -u; }

# The NVIDIA runtime injects the host's driver libraries at the host's own path. On Arch-style hosts
# (CachyOS) that is /usr/lib, but the image's older copies in /usr/lib/x86_64-linux-gnu win the linker
# search ("Driver/library version mismatch"). There the container must search /usr/lib first.
host_driver_libs_in_usr_lib() {
  [ -e /usr/lib/libnvidia-ml.so.1 ] && [ ! -e /usr/lib/x86_64-linux-gnu/libnvidia-ml.so.1 ]
}


# --- Is the running container still right? -----------------------------------------------------------

# A fingerprint of everything the container was created from. It is stored as a label, and a running
# container is reused only while the label still matches. (The image ID changes on every build even
# when nothing changed, so we hash the image's layer list instead.)
container_fingerprint() {
  local image_layers env_file options gpu_groups usr_lib=0
  image_layers=$(docker image inspect -f '{{json .RootFS.Layers}}' "$IMAGE_NAME" | sha256sum | cut -c1-12)
  env_file=$(sha256sum < "$ENV_FILE" | cut -c1-8)
  options=$(sha256sum < "${BASH_SOURCE[0]}" | cut -c1-8)    # this file: changing the run options recreates the container
  gpu_groups=$(gpu_group_ids | paste -sd,)
  host_driver_libs_in_usr_lib && usr_lib=1
  echo "image:$image_layers env:$env_file options:$options groups:$gpu_groups usrlib:$usr_lib"
}

container_is_current() {
  local running label
  running=$(docker inspect -f '{{.State.Running}}' "$CONTAINER_NAME" 2>/dev/null) || return 1
  label=$(docker inspect -f '{{index .Config.Labels "uet_amr.fingerprint"}}' "$CONTAINER_NAME")
  [ "$running" = true ] && [ "$label" = "$(container_fingerprint)" ]
}


# --- Starting ----------------------------------------------------------------------------------------

start_container() {
  local options=(
    --detach --restart unless-stopped
    --init    # a small init as PID 1, so `docker stop` (SIGTERM) shuts the router down at once
    --name "$CONTAINER_NAME" --label "uet_amr.fingerprint=$(container_fingerprint)"

    # Hardware access: all devices, the GPU, the host network (ROS discovery), shared memory.
    --privileged --network host --ipc=host --gpus all --ulimit rtprio=99
    -e NVIDIA_DRIVER_CAPABILITIES=all

    # Run as the host user, so files written to ros2/ belong to you.
    --user "$(id -u):$(id -g)" -e HOME=/tmp

    # ros2/ as the workspace, RMW and domain, display (RViz), and the host's time zone.
    -v "$REPO_ROOT/ros2:$WORKSPACE" -w "$WORKSPACE" -e ISAAC_ROS_WS="$WORKSPACE"
    # common/ holds the protocol, which is a ROS package too (ros2/src/uet_amr_protocol is a symlink
    # to ../../common/protocol), and config.yaml. Its build checks config.hpp with scripts/gen_config.py.
    -v "$REPO_ROOT/common:/workspaces/common:ro"
    -v "$REPO_ROOT/scripts:/workspaces/scripts:ro"
    --env-file "$ENV_FILE"
    -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix
    -v /dev:/dev -v /etc/localtime:/etc/localtime:ro

    --entrypoint bash
  )

  local group_id
  for group_id in $(gpu_group_ids); do options+=(--group-add "$group_id"); done

  host_driver_libs_in_usr_lib && options+=(-e LD_LIBRARY_PATH=/usr/lib)

  # Jetson: the same host mounts NVIDIA's own run_dev.py adds.
  # (A missing host path would be created by Docker as a root-owned directory, so only mount what exists.)
  if is_jetson; then
    options+=(--pid=host)
    local jetson_path
    for jetson_path in /usr/bin/tegrastats /sys/kernel/debug /usr/lib/aarch64-linux-gnu/tegra /usr/src/jetson_multimedia_api; do
      [ -e "$jetson_path" ] && options+=(-v "$jetson_path:$jetson_path")
    done
  fi

  docker rm -f "$CONTAINER_NAME" >/dev/null 2>&1 || true
  docker run "${options[@]}" "$IMAGE_NAME" -c "$ROS_SETUP; $ROUTER_COMMAND" >/dev/null
}

# Make sure a current image and a current, running container exist.
# REBUILD=1 forces the image to be rebuilt.
ensure_container() {
  if [ -n "$REBUILD" ] || ! image_is_up_to_date; then
    build_image
  fi
  if ! container_is_current; then
    info "Starting $CONTAINER_NAME..."
    start_container
  fi
}


# --- Using -------------------------------------------------------------------------------------------

# Run a shell snippet in the container, with ROS sourced and the workspace as working directory.
# The workspace's own install/ is sourced too, unless CONTAINER_SETUP says otherwise.
# $1 is the snippet; any further arguments reach it as "$@".
run_in_container() {
  local tty_flag=-i
  [ -t 0 ] && tty_flag=-it
  docker exec $tty_flag -w "$WORKSPACE" "$CONTAINER_NAME" bash -c "${CONTAINER_SETUP:-$ROS_SETUP}; $1" _ "${@:2}"
}

remove_container() {
  docker rm -f "$CONTAINER_NAME" 2>/dev/null || true
}
