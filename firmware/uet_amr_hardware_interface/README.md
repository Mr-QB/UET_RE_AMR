# UET AMR Hardware Interface (ESP32 Firmware)

ESP32 (`esp32dev`, Arduino / PlatformIO) serial bridge connecting the **ROS 2 host** (`Serial` USB-UART using `uet_amr_protocol` @ `460800` 8N1) to the **STM32 hoverboard motor controller** (`UART1` @ `921600` 8N1).

---

## Hardware & Pinout

| Interface | Pins / Port | Settings | Notes |
|---|---|---|---|
| **ROS 2 Host** | USB-UART (`Serial`) | `460800` 8N1 | 32-byte `uet_amr_protocol` frames (`0xA5 0x5A`, `100 Hz`) |
| **Hoverboard (`UART1`)** | `GPIO16` (RX), `GPIO17` (TX) | `921600` 8N1 | 10 B command / 14 B feedback (`0xABCD`, `500 Hz`) |
| **Power Latch** | `GPIO23` (`kPowerPin`) | Output -> Input | Pulsed `HIGH` for `2 s` on boot, then `INPUT` |
| **ROS Activity LED** | `GPIO2` (`kLedPin`) | Output | `HIGH` while ROS commands are active (within `100 ms`) |
| **Trigger** | `GPIO22` (`kTrigPin`) | Output | Driven `LOW` |

---

## Protocol Mapping

- **ROS 2 -> ESP32 (`Command`, `32 B`):**
  - Uses `uet_amr::robot::to_wheels()` (shared geometry from `common/config.yaml`) to convert `(linear_mm_s, angular_mrad_s)` to wheel RPM, capped at `±kMaxCmdRpm` (`100` rpm, from `common/hover_link/limits.h`, shared with the STM32).
  - Enforces `command_flag::kEnable`, `command_flag::kBrakeHold` (`LOCK` vs `COAST`), latched `command_flag::kEstop` (cleared only on `0 -> 1` edge of `command_flag::kClearFault`), and `uet_amr::config::kCommandTimeoutMs` (`100 ms`).
- **Hoverboard <-> ESP32 (`UART1`, `921600` 8N1):**
  - Sends 10-byte `SerialCommand` (`0xABCD`) immediately on new ROS commands and refreshes at `100 Hz`.
  - Parses 14-byte `SerialFeedback` (`0xABCD` @ `500 Hz`), negates left-wheel raw speed so positive = forward, unwraps `mod 9000` Hall ticks into cumulative `int32_t` counts (rebaselining safely across hoverboard link drops), and converts wheel speeds to `mrad/s`.
- **ESP32 -> ROS 2 (`Feedback`, `32 B` @ `100 Hz`):**
  - Sends cumulative `left_ticks`/`right_ticks`, `left_speed_mrad_s`/`right_speed_mrad_s`, `command_seq`, status flags (`kMotorsEnabled`, `kEstop`, `kCommandTimeout`, `kBaseLinkLost`), and measurement `timestamp_us`.
  - `battery_mv`, `battery_ma`, and `temperature_c` are currently `0` placeholders until ESP32 ADC / BMS sensors are wired.

---

## STM32 Link Counters

The STM32 numbers its feedback frames from `0` at start-up (500 per second, wrapping at 65535). `HoverParser` compares that number with the time since the previous frame:

| Seen | Counted as |
|---|---|
| Jump forward of up to 1000, after less than 2 s | `dropped_packets()` |
| Longer silence, and the number advanced by about the time passed | `dropped_packets()` |
| The number does not match the time, and is low enough to be a fresh start | `restarts()` |
| Repeat, or the next number however late | Nothing |

Limits: an outage longer than about 2 minutes wraps the number, so missed frames are undercounted; a restart can still match by chance. The tolerance (50 frames plus about 3 %, at most 1000) is not yet measured on the boards. Neither counter is sent to ROS. A silent STM32 is reported there separately, as `kBaseLinkLost`.

---

## Build & Flash (PlatformIO)

Shared protocol library: `common/protocol` (`symlink://../../common/protocol` in [`platformio.ini`](platformio.ini)).

```bash
# Build firmware
pio run

# Build and flash to ESP32 (/dev/amr_base)
pio run -t upload
```
