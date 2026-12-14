# AGV Hoverboard Motor Controller Firmware

[![License: GPL v3](https://img.shields.io/badge/License-GPLv3-blue.svg)](https://www.gnu.org/licenses/gpl-3.0)

Closed-loop Field Oriented Control (FOC) speed-mode firmware for dual-wheel differential-drive AGVs running on an STM32F103RCT6 hoverboard mainboard, controlled by a host MCU (e.g., ESP32) over `USART2`.

---

## Features

- **FOC Speed Control (`16 kHz`):** Closed-loop `SPD_MODE` PI speed controller with Hall-sensor angle interpolation, 6-step low-speed startup, phase/DC current limiting, and `OPEN_MODE` safe ramp-down on fault or serial timeout.
- **Three Drive Modes:** `0` = `SPEED` (FOC Speed PI), `1` = `COAST` (freewheel, `TIM_BDTR_MOE` disabled), `2` = `LOCK` (Speed PI brake to `0 rpm`, then closed-loop d-axis `PI_id` hold at `LOCK_ID_AMP = 3 A`).
- **Multi-Rate Scheduler:** `16 kHz` FOC ISR & Hall odometry, `500 Hz` UART2 DMA feedback TX, `200 Hz` command RX/filtering/mode state machine, `20 Hz` power-button/fault/buzzer supervisor, `1 Hz` battery voltage & MCU temperature monitor.
- **Lightweight Footprint:** ~1.5 KB RAM / ~18.6 KB Flash built with PlatformIO + STM32CubeF1.

---

## Hardware & Configuration

- **Target MCU:** STM32F103RCT6 (72 MHz, 48 KB RAM, 256 KB Flash).
- **Host Serial (`USART2`):** `PA2` (TX), `PA3` (RX) — **3.3 V logic only (not 5 V tolerant)**, `921600` bps, 8N1.
- **Wheel Polarity:** `INVERT_L_DIRECTION` enabled in [`common/hover_link/wheels.h`](../../common/hover_link/wheels.h). Commands, speeds and ticks are all positive when a wheel rolls forward.
- **Key Parameters ([`include/config.h`](include/config.h)):** `I_MOT_MAX = 20 A`, `I_DC_MAX = 17 A`, `N_MOT_MAX = 1000 rpm`, `LOCK_ID_AMP = 3 A`, `SERIAL_TIMEOUT = 160` (`0.8 s` @ `200 Hz`).

---

## USART2 Binary Protocol (`921600` 8N1, Little-Endian)

### Command (`Host → Controller`, 10 bytes)

| Offset | Type | Field | Description |
|---:|---|---|---|
| `0..1` | `uint16_t` | `start` | Start marker (`0xABCD`) |
| `2..3` | `int16_t` | `speedL` | Left target (`-1000..1000`) |
| `4..5` | `int16_t` | `speedR` | Right target (`-1000..1000`) |
| `6` | `uint8_t` | `mode` | `0` = SPEED, `1` = COAST, `2` = LOCK |
| `7` | `uint8_t` | `reserved` | Reserved (`0`) |
| `8..9` | `uint16_t` | `checksum` | `start ^ (uint16_t)speedL ^ (uint16_t)speedR ^ (((uint16_t)reserved << 8) \| mode)` |

A serial timeout (`0.8 s`) triggers a safe ramp-down via `OPEN_MODE`.

### Feedback (`Controller → Host`, 14 bytes @ `500 Hz`)

| Offset | Type | Field | Description |
|---:|---|---|---|
| `0..1` | `uint16_t` | `start` | Start marker (`0xABCD`) |
| `2..3` | `int16_t` | `speedR_meas` | Right wheel speed, rpm (same unit and range as the command) |
| `4..5` | `int16_t` | `speedL_meas` | Left wheel speed, rpm |
| `6..7` | `int16_t` | `wheelR_cnt` | Right Hall ticks (`mod 9000`), up = forward |
| `8..9` | `int16_t` | `wheelL_cnt` | Left Hall ticks (`mod 9000`), up = forward |
| `10..11` | `uint16_t` | `seq` | Wrapping sequence counter (`0..65535`) |
| `12..13` | `uint16_t` | `checksum` | `start ^ (uint16_t)(int16_t)speedR_meas ^ (uint16_t)(int16_t)speedL_meas ^ (uint16_t)wheelR_cnt ^ (uint16_t)wheelL_cnt ^ seq` |

---

## Build & Flash

Built with PlatformIO (`FOC_SPEED` environment in [`platformio.ini`](platformio.ini); headers in `include/`, sources in `src/`, linker script [`STM32F103RCTx_FLASH.ld`](STM32F103RCTx_FLASH.ld)). Flash via ST-Link SWD (`950 kHz`) using [`scripts/upload.py`](scripts/upload.py) (PlatformIO OpenOCD; works on Windows, macOS and Linux):

```bash
# Build firmware
pio run

# Build and flash via ST-Link SWD
pio run -t upload
```

---

## License

Released under the **GNU General Public License v3.0 or later (`GPL-3.0-or-later`)** — see [`LICENSE`](LICENSE).

- Copyright (C) 2026 **phucnv126** (`phucnv126@gmail.com`).
- Built upon GPLv3-licensed FOC and hoverboard firmware work by **Emanuel FERU** ([EFeru/hoverboard-firmware-hack-FOC](https://github.com/EFeru/hoverboard-firmware-hack-FOC), [EFeru/bldc-motor-control-FOC](https://github.com/EFeru/bldc-motor-control-FOC), Copyright (C) 2019–2022) and **Niklas Fauth**, **Rene Hopf**, **Nico Stute** ([lucysrausch/hoverboard-firmware-hack](https://github.com/lucysrausch/hoverboard-firmware-hack), Copyright (C) 2017–2018).
- STMicroelectronics HAL/CMSIS headers and startup/system files (`include/stm32f1xx_hal_conf.h`, `include/stm32f1xx_it.h`, `src/system_stm32f1xx.c`, and PlatformIO `framework-stm32cubef1`) retain their original **BSD-3-Clause** notices.
