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
 *   16 kHz FOC Motor Control ISR simplified for FOC Speed Mode,
 *   COAST freewheel MOE disable, and Hall odometry tick counters.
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

extern RT_MODEL *const rtM_Left;
extern RT_MODEL *const rtM_Right;

extern ExtU rtU_Left;
extern ExtY rtY_Left;
extern ExtU rtU_Right;
extern ExtY rtY_Right;

extern uint8_t ctrlModReq;
extern volatile adc_buf_t adc_buffer;

/* PWM margin reserves a low-side FET ON window for FOC phase-current ADC sampling */
#define PWM_MARGIN 110

static const uint16_t pwm_res   = 64000000 / 2 / PWM_FREQ; // = 2000
static const int16_t  curDC_max = (I_DC_MAX * A2BIT_CONV);

int16_t curL_phaA = 0, curL_phaB = 0, curL_DC = 0;
int16_t curR_phaB = 0, curR_phaC = 0, curR_DC = 0;

volatile int pwml = 0;
volatile int pwmr = 0;

uint8_t buzzerFreq            = 0;
uint8_t buzzerPattern         = 0;
uint8_t buzzerCount           = 0;
volatile uint32_t buzzerTimer = 0;
static uint8_t  buzzerPrev    = 0;
static uint8_t  buzzerIdx     = 0;

uint8_t          enable       = 0;      // Motors disabled at startup for safety
volatile uint8_t coastMode    = 0;      // 1 = freewheel (MOSFET outputs disabled, zero braking)
static uint8_t   enableFin    = 0;

static uint16_t offsetcount   = 0;
static int16_t  offsetrlA     = 2000;
static int16_t  offsetrlB     = 2000;
static int16_t  offsetrrB     = 2000;
static int16_t  offsetrrC     = 2000;
static int16_t  offsetdcl     = 2000;
static int16_t  offsetdcr     = 2000;

#ifdef ENABLE_ODOMETRY
volatile int16_t odom_l = 0;
volatile int16_t odom_r = 0;

static int16_t wp_l_prev = 0;
static int16_t wp_r_prev = 0;

static int16_t hallTickModulo(int16_t m, int16_t n) {
  return (int16_t)(((m % n) + n) % n);
}

/* Ticks must count up when a wheel rolls the robot forward. A mirrored motor needs its sign
 * flipped, so follow the same INVERT_*_DIRECTION settings (hover_link/wheels.h) as the commands and speeds. */
#ifdef INVERT_L_DIRECTION
#define ODOM_L_SIGN (-1)
#else
#define ODOM_L_SIGN 1
#endif
#ifdef INVERT_R_DIRECTION
#define ODOM_R_SIGN (-1)
#else
#define ODOM_R_SIGN 1
#endif

static int16_t hallTickDirection(int16_t prev, int16_t curr) {
  static const int16_t dir_lut[6] = {0, -1, -2, 0, 2, 1};
  return dir_lut[hallTickModulo((int16_t)(prev - curr), 6)];
}
#endif

/* =========================================================================
 * DMA interrupt frequency ~= 16 kHz
 * ========================================================================= */
void DMA1_Channel1_IRQHandler(void) {
  DMA1->IFCR = DMA_IFCR_CTCIF1;

  if (offsetcount < 2000) {
    offsetcount++;
    offsetrlA = (int16_t)((adc_buffer.rlA + offsetrlA) / 2);
    offsetrlB = (int16_t)((adc_buffer.rlB + offsetrlB) / 2);
    offsetrrB = (int16_t)((adc_buffer.rrB + offsetrrB) / 2);
    offsetrrC = (int16_t)((adc_buffer.rrC + offsetrrC) / 2);
    offsetdcl = (int16_t)((adc_buffer.dcl + offsetdcl) / 2);
    offsetdcr = (int16_t)((adc_buffer.dcr + offsetdcr) / 2);
    return;
  }

  /* Left & Right phase and DC link currents */
  curL_phaA = (int16_t)(offsetrlA - adc_buffer.rlA);
  curL_phaB = (int16_t)(offsetrlB - adc_buffer.rlB);
  curL_DC   = (int16_t)(offsetdcl - adc_buffer.dcl);

  curR_phaB = (int16_t)(offsetrrB - adc_buffer.rrB);
  curR_phaC = (int16_t)(offsetrrC - adc_buffer.rrC);
  curR_DC   = (int16_t)(offsetdcr - adc_buffer.dcr);

  /* Level-2 DC current chopping & coast freewheel (disable all 6 MOSFETs via MOE) */
  if (ABS(curL_DC) > curDC_max || enable == 0 || coastMode) {
    LEFT_TIM->BDTR &= ~TIM_BDTR_MOE;
  } else {
    LEFT_TIM->BDTR |= TIM_BDTR_MOE;
  }

  if (ABS(curR_DC) > curDC_max || enable == 0 || coastMode) {
    RIGHT_TIM->BDTR &= ~TIM_BDTR_MOE;
  } else {
    RIGHT_TIM->BDTR |= TIM_BDTR_MOE;
  }

  /* Buzzer square wave */
  buzzerTimer++;
#ifdef BUZZER_ENABLED
  if (buzzerFreq != 0 && (buzzerTimer / 5000U) % ((uint32_t)buzzerPattern + 1U) == 0U) {
    if (buzzerPrev == 0) {
      buzzerPrev = 1;
      if (++buzzerIdx > (buzzerCount + 2)) {
        buzzerIdx = 1;
      }
    }
    if (buzzerTimer % buzzerFreq == 0 && (buzzerIdx <= buzzerCount || buzzerCount == 0)) {
      HAL_GPIO_TogglePin(BUZZER_PORT, BUZZER_PIN);
    }
  } else if (buzzerPrev) {
    HAL_GPIO_WritePin(BUZZER_PORT, BUZZER_PIN, GPIO_PIN_RESET);
    buzzerPrev = 0;
  }
#endif

  /* Overrun guard */
  static boolean_T OverrunFlag = false;
  if (OverrunFlag) {
    return;
  }
  OverrunFlag = true;

  /* Stop BOTH motors on any controller fault or during coast freewheel */
  enableFin = (uint8_t)(enable && !coastMode && !rtY_Left.z_errCode && !rtY_Right.z_errCode);

  /* ========================= LEFT MOTOR ========================= */
  uint8_t hall_ul = !(LEFT_HALL_U_PORT->IDR & LEFT_HALL_U_PIN);
  uint8_t hall_vl = !(LEFT_HALL_V_PORT->IDR & LEFT_HALL_V_PIN);
  uint8_t hall_wl = !(LEFT_HALL_W_PORT->IDR & LEFT_HALL_W_PIN);

  rtU_Left.b_motEna     = enableFin;
  rtU_Left.z_ctrlModReq = ctrlModReq;
  rtU_Left.r_inpTgt     = (int16_t)pwml;
  rtU_Left.b_hallA      = hall_ul;
  rtU_Left.b_hallB      = hall_vl;
  rtU_Left.b_hallC      = hall_wl;
  rtU_Left.i_phaAB      = curL_phaA;
  rtU_Left.i_phaBC      = curL_phaB;

#ifdef MOTOR_LEFT_ENA
  BLDC_controller_step(rtM_Left);
#endif

#ifdef ENABLE_ODOMETRY
  uint8_t encoding  = (uint8_t)((hall_ul << 2) + (hall_vl << 1) + hall_wl);
  int16_t wheel_pos = rtConstP.vec_hallToPos_Value[encoding];
  odom_l            = hallTickModulo((int16_t)(odom_l + ODOM_L_SIGN * hallTickDirection(wp_l_prev, wheel_pos)), ODOM_TICKS_MAX);
  wp_l_prev         = wheel_pos;
#endif

  LEFT_TIM->LEFT_TIM_U = (uint16_t)CLAMP(rtY_Left.DC_phaA + pwm_res / 2, PWM_MARGIN, pwm_res - PWM_MARGIN);
  LEFT_TIM->LEFT_TIM_V = (uint16_t)CLAMP(rtY_Left.DC_phaB + pwm_res / 2, PWM_MARGIN, pwm_res - PWM_MARGIN);
  LEFT_TIM->LEFT_TIM_W = (uint16_t)CLAMP(rtY_Left.DC_phaC + pwm_res / 2, PWM_MARGIN, pwm_res - PWM_MARGIN);

  /* ========================= RIGHT MOTOR ======================== */
  uint8_t hall_ur = !(RIGHT_HALL_U_PORT->IDR & RIGHT_HALL_U_PIN);
  uint8_t hall_vr = !(RIGHT_HALL_V_PORT->IDR & RIGHT_HALL_V_PIN);
  uint8_t hall_wr = !(RIGHT_HALL_W_PORT->IDR & RIGHT_HALL_W_PIN);

  rtU_Right.b_motEna     = enableFin;
  rtU_Right.z_ctrlModReq = ctrlModReq;
  rtU_Right.r_inpTgt     = (int16_t)pwmr;
  rtU_Right.b_hallA      = hall_ur;
  rtU_Right.b_hallB      = hall_vr;
  rtU_Right.b_hallC      = hall_wr;
  rtU_Right.i_phaAB      = curR_phaB;
  rtU_Right.i_phaBC      = curR_phaC;

#ifdef MOTOR_RIGHT_ENA
  BLDC_controller_step(rtM_Right);
#endif

#ifdef ENABLE_ODOMETRY
  encoding  = (uint8_t)((hall_ur << 2) + (hall_vr << 1) + hall_wr);
  wheel_pos = rtConstP.vec_hallToPos_Value[encoding];
  odom_r    = hallTickModulo((int16_t)(odom_r + ODOM_R_SIGN * hallTickDirection(wp_r_prev, wheel_pos)), ODOM_TICKS_MAX);
  wp_r_prev = wheel_pos;
#endif

  RIGHT_TIM->RIGHT_TIM_U = (uint16_t)CLAMP(rtY_Right.DC_phaA + pwm_res / 2, PWM_MARGIN, pwm_res - PWM_MARGIN);
  RIGHT_TIM->RIGHT_TIM_V = (uint16_t)CLAMP(rtY_Right.DC_phaB + pwm_res / 2, PWM_MARGIN, pwm_res - PWM_MARGIN);
  RIGHT_TIM->RIGHT_TIM_W = (uint16_t)CLAMP(rtY_Right.DC_phaC + pwm_res / 2, PWM_MARGIN, pwm_res - PWM_MARGIN);

  OverrunFlag = false;
}
