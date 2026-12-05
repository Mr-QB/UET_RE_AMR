#!/usr/bin/env python3
"""Generate (or check) the C++ constants from common/config.yaml.

The YAML is the one place the shared numbers are written. The firmware and the ROS packages cannot
read it at run time, so this writes them into
common/protocol/include/uet_amr_protocol/config.hpp, which is committed so that every build sees
the same file.

Run it through the launcher, which needs no Python on the host:

    ./amr gen-config            rewrite config.hpp
    ./amr gen-config --check    exit 1 if config.hpp does not match config.yaml

Only the Python standard library is used, so config.yaml stays a flat list of "name: number" lines.
"""
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
COMMON = ROOT / "common"
CONFIG = COMMON / "config.yaml"
HEADER = COMMON / "protocol" / "include" / "uet_amr_protocol" / "config.hpp"

# name in config.yaml -> (C++ name, C++ type, comment)
KEYS = {
    "wheel_radius": ("kWheelRadiusM", "double", "metres"),
    "wheel_separation": ("kWheelSeparationM", "double", "metres, between the two wheels"),
    "ticks_per_rev": ("kTicksPerRev", "int", "hall ticks per wheel revolution"),
    "baud_rate": ("kBaudRate", "int", "Jetson <-> ESP32 serial link"),
    "command_timeout_ms": (
        "kCommandTimeoutMs", "int",
        "the ESP32 stops the robot after this long without a command"),
}


def rel(path: Path) -> str:
    """A path from the repo root, so messages read the same on the host and in a container."""
    return str(path.relative_to(ROOT))


LINE = re.compile(r"^([a-z_]+):\s*([0-9.]+)\s*(#.*)?$")


def read_config() -> dict:
    values = {}
    for number, line in enumerate(CONFIG.read_text().splitlines(), 1):
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        match = LINE.match(line)
        if not match:
            sys.exit(f"{rel(CONFIG)}:{number}: expected 'name: number', got: {line!r}")
        name, value = match.group(1), match.group(2)
        if name not in KEYS:
            sys.exit(f"{rel(CONFIG)}:{number}: unknown setting '{name}' (known: {', '.join(KEYS)})")
        values[name] = value
    missing = [name for name in KEYS if name not in values]
    if missing:
        sys.exit(f"{rel(CONFIG)}: missing {', '.join(missing)}")
    return values


def render(values: dict) -> str:
    lines = [
        "/**",
        " * @file config.hpp",
        " * @brief The robot's shared settings. GENERATED from common/config.yaml: do not edit.",
        " *",
        " * Change a number in common/config.yaml and run ./amr gen-config.",
        " */",
        "",
        "#ifndef UET_AMR_PROTOCOL__CONFIG_HPP_",
        "#define UET_AMR_PROTOCOL__CONFIG_HPP_",
        "",
        "namespace uet_amr {",
        "namespace config {",
        "",
    ]
    for name, (cpp_name, cpp_type, comment) in KEYS.items():
        lines.append(f"// {comment[0].upper()}{comment[1:]}.")
        lines.append(f"inline constexpr {cpp_type} {cpp_name} = {values[name]};")
        lines.append("")
    lines += ["}  // namespace config", "}  // namespace uet_amr", "",
              "#endif  // UET_AMR_PROTOCOL__CONFIG_HPP_", ""]
    return "\n".join(lines)


def main() -> int:
    text = render(read_config())
    if "--check" in sys.argv:
        if not HEADER.exists() or HEADER.read_text() != text:
            print(f"{rel(HEADER)} does not match {rel(CONFIG)}: run ./amr gen-config",
                  file=sys.stderr)
            return 1
        return 0
    HEADER.write_text(text)
    print(f"wrote {rel(HEADER)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
