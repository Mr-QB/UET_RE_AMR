# `./amr gen-config`: copy common/config.yaml into the C++ header that the ESP32 firmware and the ROS
# plugin build against (see common/README.md). scripts/gen_config.py does the work; it runs in a
# throwaway container, so the host needs no Python.

# Extra arguments go to the script: --check only compares and exits 1 when the header is out of date.
generate_shared_config() {
  local runner="$IMAGE_NAME"

  # Any image of ours has python3. Before the first build, use the base image it is made from.
  if ! docker image inspect "$runner" >/dev/null 2>&1; then
    runner="$BASE_IMAGE"
    if ! docker image inspect "$runner" >/dev/null 2>&1; then
      info "Pulling $runner..."
      docker pull "$runner" || return 1
    fi
  fi

  docker run --rm --user "$(id -u):$(id -g)" -v "$REPO_ROOT:/repo" --entrypoint python3 "$runner" \
    -B /repo/scripts/gen_config.py "$@"
}
