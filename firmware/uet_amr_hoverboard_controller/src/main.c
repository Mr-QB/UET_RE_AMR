/*
 * This file is part of the hoverboard-firmware-hack project, derived from
 * EFeru/hoverboard-firmware-hack-FOC (https://github.com/EFeru/hoverboard-firmware-hack-FOC).
 *
 * Copyright (C) 2017-2018 Rene Hopf <renehopf@mac.com>
 * Copyright (C) 2017-2018 Nico Stute <crinq@crinq.de>
 * Copyright (C) 2017-2018 Niklas Fauth <niklas.fauth@kit.fail>
 * Copyright (C) 2019-2020 Emanuel FERU <aerdronix@gmail.com>
 * Copyright (C) 2026 phucnv126 <phucnv126@gmail.com>
 *
 * Modified 2026 by phucnv126 <phucnv126@gmail.com>:
 *   Multi-rate scheduler for AGV FOC Speed Mode (USART2 @ 921600):
 *     - 500 Hz (2 ms):    UART2 DMA feedback TX (speedL/R, wheelL/R ticks, seq)
 *     - 200 Hz (5 ms):    Command RX, slew/LPF filtering, 3-mode & PI_id lock state machine
 *     -  20 Hz (50 ms):   Power button, fault & buzzer alerts
 *     -   1 Hz (1000 ms): Battery voltage & MCU temperature sampling/filtering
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

#include "stm32f1xx_hal.h"
#include "defines.h"
#include "setup.h"
#include "config.h"
#include "util.h"
#include "BLDC_controller.h"
#include "rtwtypes.h"

void SystemClock_Config(void);

/* =========================== External Variables =========================== */
extern ADC_HandleTypeDef  hadc1;
extern ADC_HandleTypeDef  hadc2;
extern UART_HandleTypeDef huart2;
extern volatile adc_buf_t adc_buffer;

extern P    rtP_Left;
extern P    rtP_Right;
extern ExtY rtY_Left;
extern ExtY rtY_Right;

extern int16_t  speedL_in;
extern int16_t  speedR_in;
extern uint8_t  driveModeReq;
extern int16_t  speedAvg;
extern int16_t  speedAvgAbs;
extern uint8_t  timeoutFlgSerial;
extern volatile int pwml;
extern volatile int pwmr;
extern uint8_t  enable;
extern volatile uint8_t coastMode;
extern volatile uint32_t buzzerTimer;

#ifdef ENABLE_ODOMETRY
extern volatile int16_t odom_l;
extern volatile int16_t odom_r;
#endif

/* =========================== Global & Local Variables ===================== */
int16_t batVoltage       = (400 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE;
int16_t batVoltageCalib  = 0;
int16_t board_temp_deg_c = 0;
int16_t cmdL             = 0;
int16_t cmdR             = 0;

/* UART2 Feedback Packet (Hoverboard -> ESP32, 14 bytes @ 500 Hz) */
typedef struct __attribute__((packed)) {
  uint16_t start;
  int16_t  speedR_meas;  // rpm, same unit and range as the command
  int16_t  speedL_meas;
#ifdef ENABLE_ODOMETRY
  int16_t  wheelR_cnt;
  int16_t  wheelL_cnt;
#endif
  uint16_t seq;         // Wrapping packet sequence counter (0..65535) for loss detection
  uint16_t checksum;
} SerialFeedback;

static SerialFeedback Feedback;

static int16_t  speedLRateFixdt = 0;
static int16_t  speedRRateFixdt = 0;
static int32_t  speedLFixdt     = 0;
static int32_t  speedRFixdt     = 0;

/* Advance periodic deadline without drift, resyncing if delayed > 1 period */
static uint8_t taskDue(uint32_t now, uint32_t *prev, uint32_t periodTicks) {
  if ((now - *prev) >= periodTicks) {
    *prev += periodTicks;
    if ((now - *prev) >= periodTicks) {
      *prev = now;
    }
    return 1U;
  }
  return 0U;
}

/* =========================== Main ========================================= */

int main(void) {
  HAL_Init();
  __HAL_RCC_AFIO_CLK_ENABLE();
  HAL_NVIC_SetPriorityGrouping(NVIC_PRIORITYGROUP_4);

  HAL_NVIC_SetPriority(MemoryManagement_IRQn, 0, 0);
  HAL_NVIC_SetPriority(BusFault_IRQn, 0, 0);
  HAL_NVIC_SetPriority(UsageFault_IRQn, 0, 0);
  HAL_NVIC_SetPriority(SVCall_IRQn, 0, 0);
  HAL_NVIC_SetPriority(DebugMonitor_IRQn, 0, 0);
  HAL_NVIC_SetPriority(PendSV_IRQn, 0, 0);
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);

  SystemClock_Config();

  /* Startup delay before latching power (prevents spurious power-on from UART back-powering) */
  HAL_Delay(STARTUP_DELAY_MS);

  __HAL_RCC_DMA1_CLK_DISABLE();
  MX_GPIO_Init();
  MX_TIM_Init();
  MX_ADC1_Init();
  MX_ADC2_Init();
  BLDC_Init();

  HAL_GPIO_WritePin(OFF_PORT, OFF_PIN, GPIO_PIN_SET);   // Latch power ON
  Input_Init();

  HAL_ADC_Start(&hadc1);
  HAL_ADC_Start(&hadc2);

  poweronMelody();
  HAL_GPIO_WritePin(LED_PORT, LED_PIN, GPIO_PIN_SET);

  /* Initialize 1 Hz battery & temperature filters from live ADC readings */
  int32_t batVoltageFixdt     = (int32_t)adc_buffer.batt1 << 16;
  int32_t board_temp_adcFixdt = (int32_t)adc_buffer.temp << 16;
  batVoltage       = (int16_t)adc_buffer.batt1;
  batVoltageCalib  = (int16_t)((int32_t)batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC);
  board_temp_deg_c = (int16_t)((TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) *
                     ((int16_t)adc_buffer.temp - TEMP_CAL_LOW_ADC) /
                     (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) + TEMP_CAL_LOW_DEG_C);

  /* Wait until power button is released */
  while (HAL_GPIO_ReadPin(BUTTON_PORT, BUTTON_PIN)) { HAL_Delay(10); }

  uint32_t now            = buzzerTimer;
  uint32_t fbTimerPrev    = now;
  uint32_t ctrlTimerPrev  = now;
  uint32_t safeTimerPrev  = now;
  uint32_t healthTimerPrev = now;
  uint16_t fbSeq          = 0;

  while (1) {
    now = buzzerTimer;

    /* ======================= 500 Hz (2 ms): Feedback TX ======================= */
    if (taskDue(now, &fbTimerPrev, FEEDBACK_TX_TICKS)) {
      if (__HAL_DMA_GET_COUNTER(huart2.hdmatx) == 0U) {
        int16_t spdR = rtY_Right.n_mot;
        int16_t spdL = rtY_Left.n_mot;
      #ifdef INVERT_L_DIRECTION
        spdL = -spdL;
      #endif
      #ifdef INVERT_R_DIRECTION
        spdR = -spdR;
      #endif
        Feedback.start       = (uint16_t)SERIAL_START_FRAME;
        Feedback.speedR_meas = spdR;
        Feedback.speedL_meas = spdL;
      #ifdef ENABLE_ODOMETRY
        Feedback.wheelR_cnt  = odom_r;
        Feedback.wheelL_cnt  = odom_l;
      #endif
        Feedback.seq         = fbSeq++;
        Feedback.checksum    = (uint16_t)(Feedback.start
                                        ^ (uint16_t)(int16_t)Feedback.speedR_meas
                                        ^ (uint16_t)(int16_t)Feedback.speedL_meas
                                      #ifdef ENABLE_ODOMETRY
                                        ^ (uint16_t)Feedback.wheelR_cnt
                                        ^ (uint16_t)Feedback.wheelL_cnt
                                      #endif
                                        ^ Feedback.seq);

        HAL_UART_Transmit_DMA(&huart2, (uint8_t *)&Feedback, sizeof(Feedback));
      }
    }

    /* ======================= 200 Hz (5 ms): Control Loop ====================== */
    if (taskDue(now, &ctrlTimerPrev, CONTROL_LOOP_TICKS)) {
      readCommand();
      calcAvgSpeed();

      /* Enable motors safely once incoming speed commands are near zero */
      if (enable == 0 && !rtY_Left.z_errCode && !rtY_Right.z_errCode &&
          ABS(speedL_in) < 50 && ABS(speedR_in) < 50) {
        beepShort(6);
        beepShort(4);
        HAL_Delay(100);
        speedLRateFixdt = 0;
        speedRRateFixdt = 0;
        speedLFixdt     = 0;
        speedRFixdt     = 0;
        enable          = 1;
        /* Resync timers after startup beep delay */
        now             = buzzerTimer;
        fbTimerPrev     = now;
        ctrlTimerPrev   = now;
        safeTimerPrev   = now;
        healthTimerPrev = now;
      }

      /* Drive mode execution: SPEED (0), COAST (1), LOCK (2) */
      {
        static uint16_t lockCnt    = 0;
        static int16_t  lockId     = 0;
        static uint8_t  lockActive = 0;

        if (timeoutFlgSerial) {
          /* Safe stop on UART timeout: controller ramps down via OPEN_MODE */
          coastMode          = 0;
          lockActive         = 0;
          lockCnt            = 0;
          lockId             = 0;
          rtP_Left.i_lockId  = 0;
          rtP_Right.i_lockId = 0;
          speedLRateFixdt    = 0;
          speedRRateFixdt    = 0;
          speedLFixdt        = 0;
          speedRFixdt        = 0;
          cmdL               = 0;
          cmdR               = 0;
          pwml               = 0;
          pwmr               = 0;
        } else if (driveModeReq == DRIVE_MODE_COAST) {
          /* Freewheel: disable MOSFET PWM outputs (MOE off), zero braking & zero lock */
          coastMode          = 1;
          lockActive         = 0;
          lockCnt            = 0;
          lockId             = 0;
          rtP_Left.i_lockId  = 0;
          rtP_Right.i_lockId = 0;
          speedLRateFixdt    = 0;
          speedRRateFixdt    = 0;
          speedLFixdt        = 0;
          speedRFixdt        = 0;
          cmdL               = 0;
          cmdR               = 0;
          pwml               = 0;
          pwmr               = 0;
        } else if (driveModeReq == DRIVE_MODE_LOCK) {
          /* Brake & hold: FOC Speed PI -> 0 rpm while moving; closed-loop Id lock when BOTH wheels are slow */
          int16_t nL       = rtY_Left.n_mot;
          int16_t nR       = rtY_Right.n_mot;
          int16_t spdL_abs = (int16_t)ABS(nL);
          int16_t spdR_abs = (int16_t)ABS(nR);

          coastMode = 0;

          if (lockActive) {
            if (!enable || spdL_abs >= LOCK_SPEED_EXIT || spdR_abs >= LOCK_SPEED_EXIT) {
              lockActive = 0;
              lockCnt    = 0;
              lockId     = 0;
            }
          } else {
            if (enable && spdL_abs < LOCK_SPEED_MAX && spdR_abs < LOCK_SPEED_MAX) {
              if (++lockCnt >= LOCK_ENTER_LOOPS) {
                lockActive = 1;
              }
            } else {
              lockCnt = 0;
            }
          }

          if (lockActive) {
            lockId             = MIN((int16_t)(lockId + LOCK_ID_STEP), (int16_t)LOCK_ID_TARGET);
            rtP_Left.i_lockId  = lockId;
            rtP_Right.i_lockId = lockId;
            speedLRateFixdt    = 0;
            speedRRateFixdt    = 0;
            speedLFixdt        = 0;
            speedRFixdt        = 0;
            cmdL               = 0;
            cmdR               = 0;
            pwml               = 0;
            pwmr               = 0;
          } else {
            /* Decelerate smoothly to 0 rpm using FOC Speed PI before engaging Id lock */
            rtP_Left.i_lockId  = 0;
            rtP_Right.i_lockId = 0;
            rateLimiter16(0, RATE, &speedLRateFixdt);
            rateLimiter16(0, RATE, &speedRRateFixdt);
            filtLowPass32(speedLRateFixdt >> 4, FILTER, &speedLFixdt);
            filtLowPass32(speedRRateFixdt >> 4, FILTER, &speedRFixdt);
            cmdL = (int16_t)(speedLFixdt >> 16);
            cmdR = (int16_t)(speedRFixdt >> 16);
            #ifdef INVERT_L_DIRECTION
              pwml = -cmdL;
            #else
              pwml = cmdL;
            #endif
            #ifdef INVERT_R_DIRECTION
              pwmr = -cmdR;
            #else
              pwmr = cmdR;
            #endif
          }
        } else {
          /* DRIVE_MODE_SPEED: pure FOC Speed PI tracking (speedL_in, speedR_in) */
          coastMode          = 0;
          lockActive         = 0;
          lockCnt            = 0;
          lockId             = 0;
          rtP_Left.i_lockId  = 0;
          rtP_Right.i_lockId = 0;

          rateLimiter16(speedL_in, RATE, &speedLRateFixdt);
          rateLimiter16(speedR_in, RATE, &speedRRateFixdt);
          filtLowPass32(speedLRateFixdt >> 4, FILTER, &speedLFixdt);
          filtLowPass32(speedRRateFixdt >> 4, FILTER, &speedRFixdt);
          cmdL = (int16_t)(speedLFixdt >> 16);
          cmdR = (int16_t)(speedRFixdt >> 16);

          #ifdef INVERT_L_DIRECTION
            pwml = -cmdL;
          #else
            pwml = cmdL;
          #endif
          #ifdef INVERT_R_DIRECTION
            pwmr = -cmdR;
          #else
            pwmr = cmdR;
          #endif
        }
      }
    }

    /* ======================= 20 Hz (50 ms): Safety & Alerts =================== */
    if (taskDue(now, &safeTimerPrev, SAFETY_LOOP_TICKS)) {
      poweroffPressCheck();

      if (TEMP_POWEROFF_ENABLE && board_temp_deg_c >= TEMP_POWEROFF && speedAvgAbs < 20) {
        // poweroff();
      } else if (BAT_DEAD_ENABLE && batVoltage < BAT_DEAD && speedAvgAbs < 20) {
        // poweroff();
      } else if (rtY_Left.z_errCode || rtY_Right.z_errCode) {
        enable = 0;
        beepCount(1, 24, 1);
      } else if (timeoutFlgSerial) {
        beepCount(3, 24, 1);
      } else if (TEMP_WARNING_ENABLE && board_temp_deg_c >= TEMP_WARNING) {
        beepCount(5, 24, 1);
      } else if (BAT_LVL1_ENABLE && batVoltage < BAT_LVL1) {
        beepCount(0, 10, 6);
      } else if (BAT_LVL2_ENABLE && batVoltage < BAT_LVL2) {
        beepCount(0, 10, 30);
      } else {
        beepCount(0, 0, 0);
      }
    }

    /* ======================= 1 Hz (1000 ms): Voltage & Temp =================== */
    if (taskDue(now, &healthTimerPrev, HEALTH_LOOP_TICKS)) {
      filtLowPass32(adc_buffer.batt1, BAT_FILT_COEF, &batVoltageFixdt);
      batVoltage      = (int16_t)(batVoltageFixdt >> 16);
      batVoltageCalib = (int16_t)((int32_t)batVoltage * BAT_CALIB_REAL_VOLTAGE / BAT_CALIB_ADC);

      filtLowPass32(adc_buffer.temp, TEMP_FILT_COEF, &board_temp_adcFixdt);
      int16_t tempFilt = (int16_t)(board_temp_adcFixdt >> 16);
      board_temp_deg_c = (int16_t)((TEMP_CAL_HIGH_DEG_C - TEMP_CAL_LOW_DEG_C) *
                         (tempFilt - TEMP_CAL_LOW_ADC) /
                         (TEMP_CAL_HIGH_ADC - TEMP_CAL_LOW_ADC) + TEMP_CAL_LOW_DEG_C);
    }
  }
}

/* =========================== System Clock (64 MHz HSI PLL) ================ */

void SystemClock_Config(void) {
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInit = {0};

  RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = 16;
  RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSI_DIV2;
  RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL16;
  HAL_RCC_OscConfig(&RCC_OscInitStruct);

  RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK |
                                     RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;
  HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2);

  PeriphClkInit.PeriphClockSelection = RCC_PERIPHCLK_ADC;
  PeriphClkInit.AdcClockSelection    = RCC_ADCPCLK2_DIV4;   // 16 MHz ADC clock
  HAL_RCCEx_PeriphCLKConfig(&PeriphClkInit);

  HAL_SYSTICK_Config(HAL_RCC_GetHCLKFreq() / 1000);
  HAL_SYSTICK_CLKSourceConfig(SYSTICK_CLKSOURCE_HCLK);
  HAL_NVIC_SetPriority(SysTick_IRQn, 0, 0);
}
