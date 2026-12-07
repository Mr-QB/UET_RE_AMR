/*
 * This file is part of the hoverboard-firmware-hack project, derived from
 * EFeru/hoverboard-firmware-hack-FOC (https://github.com/EFeru/hoverboard-firmware-hack-FOC).
 *
 * Copyright (C) 2019-2020 Emanuel FERU <aerdronix@gmail.com>
 * Copyright (C) 2026 phucnv126 <phucnv126@gmail.com>
 *
 * Modified 2026 by phucnv126 <phucnv126@gmail.com>:
 *   Updated SerialCommand packet for direct L/R speed + drive mode control.
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */

#ifndef UTIL_H
#define UTIL_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

// UART2 Command Packet (ESP32 -> Hoverboard, 10 bytes)
typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  speedL;
  int16_t  speedR;
  uint8_t  mode;      // 0 = DRIVE_MODE_SPEED, 1 = DRIVE_MODE_COAST, 2 = DRIVE_MODE_LOCK
  uint8_t  reserved;  // 0 (future expansion / 16-bit alignment)
  uint16_t checksum;
} SerialCommand;

// Initialization Functions
void BLDC_Init(void);
void Input_Init(void);
void UART_DisableRxErrors(UART_HandleTypeDef *huart);

// General Functions
void poweronMelody(void);
void beepCount(uint8_t cnt, uint8_t freq, uint8_t pattern);
void beepShort(uint8_t freq);
void calcAvgSpeed(void);

// Command & UART Functions
void readCommand(void);
void usart2_rx_check(void);

// Poweroff Functions
void poweroff(void);
void poweroffPressCheck(void);

// Filtering Functions
void filtLowPass32(int32_t u, uint16_t coef, int32_t *y);
void rateLimiter16(int16_t u, int16_t rate, int16_t *y);

#endif // UTIL_H
