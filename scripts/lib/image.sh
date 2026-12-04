# The dev image, in layers:
#
#   1. NVIDIA's published Isaac ROS image  (tag in docker/isaac-ros-base, pulled, never built here)
#   2. NVIDIA's RealSense layer            (Jetson only; compiled once, then reused)
#   3. docker/Dockerfile.uet_amr           (rmw_zenoh_cpp + the workspace's apt dependencies)

IMAGE_NAME="uet_amr:jazzy-$(uname -m)"
CLI_DIR="$REPO_ROOT/docker/isaac-ros-cli"            # git submodule: NVIDIA's isaac-ros-cli
PKGXML_DIR="$REPO_ROOT/docker/.pkgxml"               # generated build context of our layer
IMAGE_STAMP="${XDG_CACHE_HOME:-$HOME/.cache}/uet_amr_image.stamp"

if is_jetson; then PLATFORM=arm64-jetpack; else PLATFORM=amd64; fi
BASE_IMAGE="$(cat "$REPO_ROOT/docker/isaac-ros-base")-$PLATFORM"


# --- Build context -----------------------------------------------------------------------------------
# Our layer installs the workspace's apt dependencies with rosdep. rosdep reads package.xml files, but
# copying the real ones into the image would rebuild it on every version edit or new package. So we
# write ONE stub package.xml that lists the combined, sorted set of external dependencies. The image
# then rebuilds only when that set changes.

PACKAGE_XML_FILTER='<(buildtool_depend|build_depend|build_export_depend|depend|exec_depend|test_depend)[^>]*>[^<]*</[a-z_]+>'

# The workspace's package.xml files (relative to ros2/), without those under test/ folders.
workspace_package_xmls() {
  (cd "$REPO_ROOT/ros2" && find -L src -name package.xml -not -path '*/test/*' | LC_ALL=C sort)
}

# Names of the workspace's own packages joined with '|' (a regex), so we can skip dependencies between them.
workspace_package_names() {
  local file
  while IFS= read -r file; do
    sed -n 's:.*<name>\(.*\)</name>.*:\1:p' "$REPO_ROOT/ros2/$file" | head -1
  done < <(workspace_package_xmls) | paste -sd'|'
}

# Every external dependency of the workspace, one rosdep key per line, sorted, without duplicates. The kind of
# dependency (build, exec, test) is dropped, and so are dependencies on the workspace's own packages (rosdep
# skips those anyway). One key can appear several times with different kinds; the parser rejects that, so
# the stub lists each key exactly once.
workspace_dependency_keys() {
  local file own_packages
  own_packages=$(workspace_package_names)
  while IFS= read -r file; do
    grep -o -E "$PACKAGE_XML_FILTER" "$REPO_ROOT/ros2/$file" || true
  done < <(workspace_package_xmls) |
    sed -E 's:<[^>]*>([^<]*)</[a-z_]+>:\1:' | grep -v -x -E "${own_packages:-NONE}" | LC_ALL=C sort -u || true
}

generate_package_stub() {
  local key
  rm -rf "$PKGXML_DIR"
  mkdir -p "$PKGXML_DIR"
  {
    echo '<?xml version="1.0"?>'
    echo '<package format="3">'
    echo '  <name>uet_amr_dependencies</name>'
    echo '  <version>0.0.0</version>'
    echo '  <description>stub</description>'
    echo '  <maintainer email="stub@example.com">stub</maintainer>'
    echo '  <license>stub</license>'
    for key in $(workspace_dependency_keys); do echo "  <depend>$key</depend>"; done
    echo '</package>'
  } > "$PKGXML_DIR/package.xml"
}


# --- Is the image up to date? ------------------------------------------------------------------------

# A hash of everything that goes into the image: our Dockerfile, the base image tag, the dependency stub
# (and on the Jetson NVIDIA's RealSense Dockerfile).
# (Other files in docker/, like the README or amr.env, do not change the image.)
image_inputs_hash() {
  local inputs=("$REPO_ROOT/docker/Dockerfile.uet_amr" "$REPO_ROOT/docker/isaac-ros-base" "$PKGXML_DIR/package.xml")
  is_jetson && inputs+=("$CLI_DIR/docker/Dockerfile.realsense")
  generate_package_stub
  cat "${inputs[@]}" | sha256sum | cut -c1-16
}

image_is_up_to_date() {
  docker image inspect "$IMAGE_NAME" >/dev/null 2>&1 &&
    [ "$(cat "$IMAGE_STAMP" 2>/dev/null)" = "$(image_inputs_hash)" ]
}


# --- Building ----------------------------------------------------------------------------------------

# Jetson only. Compiling librealsense takes 15+ minutes, so the result is tagged with a hash of its inputs
# and reused while that tag exists (unlike Docker's build cache, it survives `docker builder prune`).
# Prints the name of the resulting image.
build_realsense_layer() {
  local base="$1" dockerfile="$CLI_DIR/docker/Dockerfile.realsense" tag

  [ -f "$dockerfile" ] || git -C "$REPO_ROOT" submodule update --init docker/isaac-ros-cli
  tag="uet_amr_realsense:$({ echo "$base"; cat "$dockerfile"; } | sha256sum | cut -c1-12)"

  if ! docker image inspect "$tag" >/dev/null 2>&1; then
    docker build --network host -f "$dockerfile" --build-arg BASE_IMAGE="$base" -t "$tag" "$CLI_DIR/docker" >&2 || return 1
  fi
  echo "$tag"
}

build_image() {
  local base="$BASE_IMAGE"

  generate_package_stub

  # The tag is a content hash, so a copy on disk is exactly the right image: pull only when it is missing.
  if ! docker image inspect "$base" >/dev/null 2>&1; then
    info "Pulling $base..."
    docker pull "$base" || return 1
  fi

  if is_jetson; then
    base=$(build_realsense_layer "$base") || return 1
  fi

  docker build --network host -f "$REPO_ROOT/docker/Dockerfile.uet_amr" --build-arg BASE_IMAGE="$base" \
    -t "$IMAGE_NAME" "$REPO_ROOT/docker" || return 1

  mkdir -p "$(dirname "$IMAGE_STAMP")"
  image_inputs_hash > "$IMAGE_STAMP"
}
