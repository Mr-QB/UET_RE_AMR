#!/usr/bin/env python3
"""Flash the STM32 firmware via ST-Link SWD using PlatformIO's OpenOCD.

Works on Windows, macOS and Linux. Usage: upload.py [path/to/firmware.elf]
"""
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
elf = Path(sys.argv[1]) if len(sys.argv) > 1 else Path(".pio/build/FOC_SPEED/firmware.elf")
if not elf.is_absolute():
    elf = ROOT / elf
if not elf.exists():
    sys.exit(f"Firmware not found: {elf} (run `pio run` first)")

pio_home = Path(os.environ.get("PLATFORMIO_CORE_DIR", Path.home() / ".platformio"))
tool = pio_home / "packages" / "tool-openocd"
exe = tool / "bin" / ("openocd.exe" if os.name == "nt" else "openocd")
if exe.exists():
    scripts = ["-s", str(tool / "openocd" / "scripts")]
else:
    found = shutil.which("openocd")
    if not found:
        sys.exit(f"OpenOCD not found at {exe} or on PATH")
    exe, scripts = Path(found), []

cmd = [
    str(exe), *scripts,
    "-f", "interface/stlink.cfg",
    "-c", "transport select swd",
    "-f", "target/stm32f1x.cfg",
    "-c", "adapter speed 950",
    "-c", "init",
    "-c", "reset init",
    "-c", "halt",
    "-c", f"program {elf.as_posix()} verify reset exit",
]
sys.exit(subprocess.call(cmd, cwd=ROOT))
