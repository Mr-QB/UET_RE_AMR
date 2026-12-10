# common

What the ESP32 firmware and the ROS 2 packages share, so the two sides cannot drift apart.

| | |
|---|---|
| [`protocol/`](protocol) | The Jetson <-> ESP32 link protocol: packet format, parser, tests. Start with its README. |
| [`hover_link/wheels.h`](hover_link/wheels.h) | Wheel speed cap and motor direction, for the ESP32 <-> STM32 link. Plain C, edited by hand. |
| `config.yaml` | Numbers both sides must agree on: wheel radius, wheel separation, ticks per revolution, baud rate, command timeout. |
| `config.hpp` (in `protocol/include/uet_amr_protocol/`) | Generated from `config.yaml` by `./amr gen-config`. Do not edit it. |

---

## Changing a shared number

1. Edit `config.yaml`.
2. Run `./amr gen-config`.
3. Rebuild (`./amr build`).

The ROS controller and the URDF read `config.yaml` directly during the build. The C++ code (ESP32 firmware
and the ROS plugin) reads the generated `config.hpp`, which is committed so a firmware build needs nothing
else. If you forget step 2, the build stops and tells you to run `./amr gen-config`. (`./amr gen-config --check`
only compares and says whether the header is up to date.)

`config.yaml` is a plain list of `name: number` lines on purpose: the tool and the CMake files read it
without any YAML library.
