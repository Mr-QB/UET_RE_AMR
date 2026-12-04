# `./amr doctor`: check that this machine meets the requirements.
#
# Output is one line per group. A group that passes is a single tick; one with a problem shows what is
# wrong and how to fix it:
#
#   ✓ Docker
#   ✗ Host
#       the isaac-ros-cli submodule is not checked out
#         → git submodule update --init

DOCTOR_FAILS=0
DOCTOR_WARNINGS=0
GROUP_NAME=
GROUP_LEVEL=ok          # ok, warn or fail: the worst result in the current group
GROUP_PROBLEMS=()       # "what is wrong|how to fix it"

# check  <problem if it fails> <fix> <command...>   a failure makes the doctor fail
# advise <problem if it fails> <fix> <command...>   a failure is only a warning
check() {
  local problem="$1" fix="$2"; shift 2
  "$@" >/dev/null 2>&1 && return 0
  GROUP_PROBLEMS+=("$problem|$fix")
  GROUP_LEVEL=fail
  DOCTOR_FAILS=$((DOCTOR_FAILS + 1))
}

advise() {
  local problem="$1" fix="$2"; shift 2
  "$@" >/dev/null 2>&1 && return 0
  GROUP_PROBLEMS+=("$problem|$fix")
  [ "$GROUP_LEVEL" = fail ] || GROUP_LEVEL=warn
  DOCTOR_WARNINGS=$((DOCTOR_WARNINGS + 1))
}

# Print the group that was just checked, then start a new one.
finish_group() {
  local problem symbol
  [ -n "$GROUP_NAME" ] || return 0

  case "$GROUP_LEVEL" in
    ok)   symbol="${GREEN}✓${NO_COLOR}" ;;
    warn) symbol="${YELLOW}!${NO_COLOR}" ;;
    fail) symbol="${RED}✗${NO_COLOR}" ;;
  esac
  printf "  %b %s\n" "$symbol" "$GROUP_NAME"

  for problem in "${GROUP_PROBLEMS[@]}"; do
    printf "      %s\n" "${problem%%|*}"
    printf "        ${DIM}→ %s${NO_COLOR}\n" "${problem#*|}"
  done
}

group() {
  finish_group
  GROUP_NAME="$1"
  GROUP_LEVEL=ok
  GROUP_PROBLEMS=()
}


# --- The individual tests ----------------------------------------------------------------------------

docker_is_new_enough() { [ "$(docker version -f '{{.Server.Version}}' | cut -d. -f1)" -ge 23 ]; }

# Docker can start a container with GPU access. On a PC nvidia-smi must also work inside it (that catches
# driver mismatches); the Jetson's containers have no nvidia-smi, so there we only test that the runtime
# sets the GPU up. Uses the dev image if it is built, else a tiny one.
gpu_works_in_docker() {
  local image=ubuntu:24.04 command=nvidia-smi
  docker image inspect "$IMAGE_NAME" >/dev/null 2>&1 && image="$IMAGE_NAME"
  is_jetson && command=true
  docker run --rm --gpus all --entrypoint "$command" "$image"
}

# The submodule must be checked out at the commit this repo expects (git pull does not move it).
submodule_in_sync() {
  local status
  status=$(git -C "$REPO_ROOT" submodule status docker/isaac-ros-cli) || return 1
  [ "${status:0:1}" != "+" ] && [ "${status:0:1}" != "-" ]
}

enough_disk_space() {
  local needed_gb=32 free_gb
  is_jetson && needed_gb=128
  free_gb=$(df --output=avail -BG /var/lib/docker 2>/dev/null | tail -1 | tr -dc 0-9)
  [ "${free_gb:-0}" -ge "$needed_gb" ]
}

udev_rules_installed() {
  local rule
  for rule in "$REPO_ROOT"/hardware/udev/*.rules; do
    cmp -s "$rule" "/etc/udev/rules.d/$(basename "$rule")" || return 1
  done
}

user_in_group() { id -nG "$USER" | grep -qw "$1"; }


# --- The report --------------------------------------------------------------------------------------

run_doctor() {
  local machine="x86 PC"
  is_jetson && machine="Jetson"
  printf "${BOLD}UET AMR doctor${NO_COLOR} ${DIM}(%s)${NO_COLOR}\n\n" "$machine"

  group "Docker"
  check  "Docker is not running"                      "install Docker Engine and start it"                  docker info
  # The rest only makes sense (and is only worth reporting) when Docker answers.
  if docker info >/dev/null 2>&1; then
    check "Docker is older than version 23"            "upgrade Docker"                                      docker_is_new_enough
    check "the buildx plugin is missing"               "install docker-buildx"                               docker buildx version
    check "your user cannot use Docker without sudo"   "sudo usermod -aG docker \$USER, then log in again"   docker ps
    check "containers cannot use the GPU"              "set up the NVIDIA Container Toolkit (Jetson: JetPack's NVIDIA runtime)"  gpu_works_in_docker
  fi

  group "Host"
  check  "git is missing"                             "install git"                                         git --version
  check  "the isaac-ros-cli submodule is not at the pinned commit"  "git submodule update --init"           submodule_in_sync
  check  "not enough disk space for the image"        "free up space (Jetson 128 GB, PC 32 GB)"             enough_disk_space

  group "Robot hardware"
  advise "the udev rules are not installed"           "run ./amr setup"                                     udev_rules_installed
  advise "you are not in the dialout group (serial)"  "run ./amr setup, then log in again"                  user_in_group dialout

  finish_group

  echo
  if [ "$DOCTOR_FAILS" -gt 0 ]; then
    printf "%b%d required check(s) failed.%b\n" "$RED" "$DOCTOR_FAILS" "$NO_COLOR"
    return 1
  fi
  printf "%bReady.%b" "$GREEN" "$NO_COLOR"
  [ "$DOCTOR_WARNINGS" -eq 0 ] || printf " ${DIM}(%d optional item(s) to look at)${NO_COLOR}" "$DOCTOR_WARNINGS"
  echo
}
