/*
 * This file is part of the hoverboard-firmware-hack project, derived from
 * EFeru/hoverboard-firmware-hack-FOC (https://github.com/EFeru/hoverboard-firmware-hack-FOC).
 *
 * Copyright (C) 2019-2020 Emanuel FERU <aerdronix@gmail.com>
 * Copyright (C) 2026 phucnv126 <phucnv126@gmail.com>
 *
 * Modified 2026 by phucnv126 <phucnv126@gmail.com>:
 *   Utilities, atomic USART2 DMA command handler (direct L/R speed + drive mode),
 *   and fixed-point input filters for AGV FOC Speed Mode.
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

#include <string.h>
#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "BLDC_controller.h"
#include "rtwtypes.h"

/* =========================== External Variables =========================== */
extern UART_HandleTypeDef huart2;
extern uint8_t buzzerCount;
extern uint8_t buzzerFreq;
extern uint8_t buzzerPattern;
extern uint8_t enable;

/* =========================== Global Variables ============================= */
RT_MODEL rtM_Left_;
RT_MODEL rtM_Right_;
RT_MODEL *const rtM_Left  = &rtM_Left_;
RT_MODEL *const rtM_Right = &rtM_Right_;

extern P rtP_Left;
DW       rtDW_Left;
ExtU     rtU_Left;
ExtY     rtY_Left;

P        rtP_Right;
DW       rtDW_Right;
ExtU     rtU_Right;
ExtY     rtY_Right;

int16_t  speedL_in        = 0;                 // Clamped Left speed command  [-1000, 1000]
int16_t  speedR_in        = 0;                 // Clamped Right speed command [-1000, 1000]
uint8_t  driveModeReq     = DRIVE_MODE_SPEED;  // Requested drive mode: SPEED / COAST / LOCK
int16_t  speedAvg         = 0;                 // Signed average measured wheel speed [rpm]
int16_t  speedAvgAbs      = 0;                 // Average absolute measured wheel speed [rpm]
uint8_t  timeoutFlgSerial = 0;                 // 0 = OK, 1 = Serial timeout
uint8_t  ctrlModReq       = SPD_MODE;          // Active controller mode: SPD_MODE or OPEN_MODE

/* =========================== Local Variables ============================== */
static uint8_t           rx_buffer[SERIAL_BUFFER_SIZE];
static const uint32_t    rx_buffer_len = ARRAY_LEN(rx_buffer);

static SerialCommand     command_rx;
static SerialCommand     command_raw;
static const uint32_t    command_len = sizeof(SerialCommand);

static volatile uint16_t timeoutCntSerial = SERIAL_TIMEOUT;
static volatile uint8_t  timeoutFlgSerial_isr = 0;

/* =========================== Initialization =============================== */

void BLDC_Init(void) {
  rtP_Left.z_selPhaCurMeasABC  = 0;                               // Left:  {iA, iB}
  rtP_Left.b_diagEna           = DIAG_ENA;
  rtP_Left.i_max               = (I_MOT_MAX * A2BIT_CONV) << 4;   // fixdt(1,16,4)
  rtP_Left.n_max               = N_MOT_MAX << 4;                  // fixdt(1,16,4)
  rtP_Left.i_lockId            = 0;
  rtP_Left.Vd_lockMax          = LOCK_VD_MAX;

  rtP_Right                    = rtP_Left;
  rtP_Right.z_selPhaCurMeasABC = 1;                               // Right: {iB, iC}

  rtM_Left->defaultParam       = &rtP_Left;
  rtM_Left->dwork              = &rtDW_Left;
  rtM_Left->inputs             = &rtU_Left;
  rtM_Left->outputs            = &rtY_Left;

  rtM_Right->defaultParam      = &rtP_Right;
  rtM_Right->dwork             = &rtDW_Right;
  rtM_Right->inputs            = &rtU_Right;
  rtM_Right->outputs           = &rtY_Right;

  BLDC_controller_initialize(rtM_Left);
  BLDC_controller_initialize(rtM_Right);
}

void Input_Init(void) {
  UART2_Init();
  HAL_UART_Receive_DMA(&huart2, rx_buffer, sizeof(rx_buffer));
  UART_DisableRxErrors(&huart2);
}

void UART_DisableRxErrors(UART_HandleTypeDef *huart) {
  CLEAR_BIT(huart->Instance->CR1, USART_CR1_PEIE);
  CLEAR_BIT(huart->Instance->CR3, USART_CR3_EIE);
}

/* =========================== Buzzer & Speed =============================== */

void poweronMelody(void) {
  buzzerCount = 0;
  for (int i = 8; i >= 0; i--) {
    buzzerFreq = (uint8_t)i;
    HAL_Delay(100);
  }
  buzzerFreq = 0;
}

void beepCount(uint8_t cnt, uint8_t freq, uint8_t pattern) {
  buzzerCount   = cnt;
  buzzerFreq    = freq;
  buzzerPattern = pattern;
}

void beepShort(uint8_t freq) {
  buzzerCount = 0;
  buzzerFreq  = freq;
  HAL_Delay(100);
  buzzerFreq  = 0;
}

void calcAvgSpeed(void) {
  int16_t spdL = 0;
  int16_t spdR = 0;

  #if defined(MOTOR_LEFT_ENA)
    #if defined(INVERT_L_DIRECTION)
      spdL = (int16_t)(-rtY_Left.n_mot);
    #else
      spdL = rtY_Left.n_mot;
    #endif
  #endif

  #if defined(MOTOR_RIGHT_ENA)
    #if defined(INVERT_R_DIRECTION)
      spdR = (int16_t)(-rtY_Right.n_mot);
    #else
      spdR = rtY_Right.n_mot;
    #endif
  #endif

  #if defined(MOTOR_LEFT_ENA) && defined(MOTOR_RIGHT_ENA)
    speedAvg    = (int16_t)((spdL + spdR) / 2);
    speedAvgAbs = (int16_t)((ABS(spdL) + ABS(spdR)) / 2);
  #elif defined(MOTOR_LEFT_ENA)
    speedAvg    = spdL;
    speedAvgAbs = ABS(spdL);
  #elif defined(MOTOR_RIGHT_ENA)
    speedAvg    = spdR;
    speedAvgAbs = ABS(spdR);
  #else
    speedAvg    = 0;
    speedAvgAbs = 0;
  #endif
}

/* =========================== UART2 Command Handling ======================= */

static void usart_process_command(const SerialCommand *cmd_in) {
  if (cmd_in->start == SERIAL_START_FRAME) {
    uint16_t modeWord = (uint16_t)(((uint16_t)cmd_in->reserved << 8) | (uint16_t)cmd_in->mode);
    uint16_t checksum = (uint16_t)(cmd_in->start ^ (uint16_t)cmd_in->speedL ^
                                   (uint16_t)cmd_in->speedR ^ modeWord);
    if (cmd_in->checksum == checksum) {
      command_rx           = *cmd_in;
      timeoutFlgSerial_isr = 0;
      timeoutCntSerial     = 0;
    }
  }
}

void usart2_rx_check(void) {
  static uint32_t old_pos = 0;
  uint32_t pos = rx_buffer_len - __HAL_DMA_GET_COUNTER(huart2.hdmarx);

  if (pos != old_pos) {
    uint8_t *ptr = (uint8_t *)&command_raw;
    if (pos > old_pos && (pos - old_pos) == command_len) {
      memcpy(ptr, &rx_buffer[old_pos], command_len);
      usart_process_command(&command_raw);
    } else if ((rx_buffer_len - old_pos + pos) == command_len) {
      uint32_t tail = rx_buffer_len - old_pos;
      memcpy(ptr, &rx_buffer[old_pos], tail);
      if (pos > 0) {
        memcpy(ptr + tail, &rx_buffer[0], pos);
      }
      usart_process_command(&command_raw);
    }
  }

  old_pos = pos;
  if (old_pos == rx_buffer_len) {
    old_pos = 0;
  }
}

void readCommand(void) {
  int16_t rawL;
  int16_t rawR;
  uint8_t rawMode;
  uint8_t timedOut;

  /* Brief atomic snapshot against USART2 IDLE ISR (priority 1; does not block 16 kHz FOC ISR) */
  HAL_NVIC_DisableIRQ(USART2_IRQn);
  rawL    = command_rx.speedL;
  rawR    = command_rx.speedR;
  rawMode = command_rx.mode;
  if (timeoutCntSerial >= SERIAL_TIMEOUT) {
    timeoutFlgSerial_isr = 1;
  } else {
    timeoutCntSerial++;
  }
  timedOut = timeoutFlgSerial_isr;
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  timeoutFlgSerial = timedOut;

  if (timeoutFlgSerial) {
    driveModeReq = DRIVE_MODE_SPEED;
    ctrlModReq   = OPEN_MODE;   // Ramp motor output safely to 0
    speedL_in    = 0;
    speedR_in    = 0;
  } else {
    driveModeReq = (rawMode <= DRIVE_MODE_LOCK) ? rawMode : DRIVE_MODE_COAST;
    if (driveModeReq == DRIVE_MODE_COAST) {
      ctrlModReq = OPEN_MODE;
      speedL_in  = 0;
      speedR_in  = 0;
    } else if (driveModeReq == DRIVE_MODE_LOCK) {
      ctrlModReq = SPD_MODE;    // Decelerate to 0 rpm if moving, then lock via Vd
      speedL_in  = 0;
      speedR_in  = 0;
    } else {
      ctrlModReq = SPD_MODE;
      speedL_in  = CLAMP(rawL, INPUT_MIN, INPUT_MAX);
      speedR_in  = CLAMP(rawR, INPUT_MIN, INPUT_MAX);
    }
  }
}

/* =========================== Poweroff ===================================== */

void poweroff(void) {
  enable        = 0;
  buzzerCount   = 0;
  buzzerPattern = 0;
  for (int i = 0; i < 8; i++) {
    buzzerFreq = (uint8_t)i;
    HAL_Delay(100);
  }
  HAL_GPIO_WritePin(OFF_PORT, OFF_PIN, GPIO_PIN_RESET);
  while (1) {}
}

void poweroffPressCheck(void) {
  if (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN)) {
    uint16_t cnt_press = 0;
    while (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN)) {
      HAL_Delay(10);
      if (cnt_press < 100) {
        cnt_press++;
      }
    }
    if (cnt_press > 8) {      // > 80 ms debounce
      enable = 0;
      poweroff();
    }
  }
}

/* =========================== Filtering Functions ========================== */

void filtLowPass32(int32_t u, uint16_t coef, int32_t *y) {
  int64_t tmp = ((int64_t)((u << 4) - (*y >> 12)) * coef) >> 4;
  tmp = CLAMP(tmp, -2147483648LL, 2147483647LL);
  *y  = (int32_t)tmp + (*y);
}

void rateLimiter16(int16_t u, int16_t rate, int16_t *y) {
  int16_t q0 = (int16_t)((u << 4) - *y);
  if (q0 > rate) {
    q0 = rate;
  } else if (q0 < -rate) {
    q0 = (int16_t)(-rate);
  }
  *y = (int16_t)(q0 + *y);
}
