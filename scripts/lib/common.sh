# Basics shared by every script. Source this first; it is not run directly.

SCRIPTS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_ROOT="$(dirname "$SCRIPTS_DIR")"

# Colors only when writing to a terminal.
if [ -t 1 ]; then
  YELLOW='\033[1;33m' GREEN='\033[1;32m' RED='\033[1;31m' DIM='\033[2m' BOLD='\033[1m' NO_COLOR='\033[0m'
else
  YELLOW='' GREEN='' RED='' DIM='' BOLD='' NO_COLOR=''
fi

info() { echo -e "${YELLOW}$*${NO_COLOR}"; }
warn() { echo -e "${YELLOW}$*${NO_COLOR}" >&2; }

# The robot is the only ARM machine we run on. (Not /etc/nv_tegra_release: JetPack 7 may not create it.)
is_jetson() { [ "$(uname -m)" = aarch64 ]; }
