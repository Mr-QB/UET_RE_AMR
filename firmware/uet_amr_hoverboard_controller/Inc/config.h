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
 *   Simplified for AGV FOC Speed Mode (USART2 921600, 500 Hz feedback, 3 drive modes).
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

// Define to prevent recursive inclusion
#ifndef CONFIG_H
#define CONFIG_H

#include "stm32f1xx_hal.h"
#include "hover_link/limits.h"

// ############################### TIMING & SCHEDULER #########################
#define PWM_FREQ                16000     // PWM frequency [Hz] (1 ms = 16 buzzerTimer ticks)
#define DEAD_TIME               48        // PWM deadtime
#define A2BIT_CONV              50        // Current conversion: 1 A = 50 ADC counts

// Multi-rate main loop task periods (derived from 16 kHz buzzerTimer)
#define FEEDBACK_TX_HZ          500       // UART2 feedback TX rate [Hz] (2 ms = 32 ticks)
#define CONTROL_LOOP_HZ         200       // Command RX, filter, 3-mode & lock rate [Hz] (5 ms = 80 ticks)
#define SAFETY_LOOP_HZ          20        // Button, fault & buzzer status rate [Hz] (50 ms = 800 ticks)
#define HEALTH_LOOP_HZ          1         // Battery voltage & MCU temperature rate [Hz] (1000 ms = 16000 ticks)

#define FEEDBACK_TX_TICKS       (PWM_FREQ / FEEDBACK_TX_HZ)
#define CONTROL_LOOP_TICKS      (PWM_FREQ / CONTROL_LOOP_HZ)
#define SAFETY_LOOP_TICKS       (PWM_FREQ / SAFETY_LOOP_HZ)
#define HEALTH_LOOP_TICKS       (PWM_FREQ / HEALTH_LOOP_HZ)

// ADC conversion time definitions (sample cycles + 12.5 conversion cycles)
#define ADC_CONV_TIME_1C5       (14)
#define ADC_CONV_TIME_7C5       (20)
#define ADC_CONV_TIME_13C5      (26)
#define ADC_CONV_TIME_28C5      (41)
#define ADC_CONV_TIME_41C5      (54)
#define ADC_CONV_TIME_55C5      (68)
#define ADC_CONV_TIME_71C5      (84)
#define ADC_CONV_TIME_239C5     (252)

// Must match Phase current ADC sample time in setup.c and ADC clock divider in main.c
#define ADC_CONV_CLOCK_CYCLES   (ADC_CONV_TIME_7C5)
#define ADC_CLOCK_DIV           (4)
#define ADC_TOTAL_CONV_TIME     (ADC_CLOCK_DIV * ADC_CONV_CLOCK_CYCLES)

// ############################### BOARD VARIANT ##############################
// 0 - Default hoverboard mainboard pinout
// 1 - Alternate mainboard pinout (DCLINK, Buzzer, ON/OFF, Button, Charger)
#define BOARD_VARIANT           0

// ############################### STARTUP DELAY ##############################
#define STARTUP_DELAY_MS        500       // Delay [ms] before latching power on (prevents UART back-power glitches)

// ############################### BATTERY (1 Hz) #############################
#define BAT_FILT_COEF           13107     // 0.20 * 2^16 (tau ~= 5 s at 1 Hz)
#define BAT_CALIB_REAL_VOLTAGE  3970      // Calibrated supply voltage [V * 100]
#define BAT_CALIB_ADC           1492      // Measured ADC reading at BAT_CALIB_REAL_VOLTAGE
#define BAT_CELLS               10        // 10S Li-ion pack
#define BAT_LVL2_ENABLE         0         // 1 = gentle beep at BAT_LVL2
#define BAT_LVL1_ENABLE         1         // 1 = fast beep at BAT_LVL1
#define BAT_DEAD_ENABLE         1         // 1 = undervoltage check at BAT_DEAD
#define BAT_LVL2                (360 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_LVL1                (350 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE
#define BAT_DEAD                (337 * BAT_CELLS * BAT_CALIB_ADC) / BAT_CALIB_REAL_VOLTAGE

// ############################### TEMPERATURE (1 Hz) #########################
#define TEMP_FILT_COEF          16384     // 0.25 * 2^16 (tau ~= 4 s at 1 Hz)
#define TEMP_CAL_LOW_ADC        1655
#define TEMP_CAL_LOW_DEG_C      358       // [degC * 10]
#define TEMP_CAL_HIGH_ADC       1588
#define TEMP_CAL_HIGH_DEG_C     489       // [degC * 10]
#define TEMP_WARNING_ENABLE     0
#define TEMP_WARNING            600       // 60.0 degC
#define TEMP_POWEROFF_ENABLE    0
#define TEMP_POWEROFF           650       // 65.0 degC

// ############################### ODOMETRY ###################################
#define ENABLE_ODOMETRY                   // Hall sensor tick counters (wheelR_cnt / wheelL_cnt)
#define ODOM_TICKS_MAX          9000      // Wrap-around modulo for wheel tick counters

// ############################### DRIVE MODES ################################
// Selected via SerialCommand.mode from ESP32 / ROS 2
#define DRIVE_MODE_SPEED        0         // Closed-loop FOC Speed PI (default, backward compatible)
#define DRIVE_MODE_COAST        1         // Freewheel (MOSFET PWM outputs disabled, zero braking)
#define DRIVE_MODE_LOCK         2         // Brake & hold: Speed PI -> 0 rpm, then closed-loop PI_id lock

// ############################### PHASE LOCK (DRIVE_MODE_LOCK) ###############
// Engage closed-loop d-axis holding current (PI_id) only when BOTH wheels are slow
#define LOCK_SPEED_MAX          10        // [rpm]  max speed of EACH wheel to enter lock
#define LOCK_SPEED_EXIT         60        // [rpm]  hysteresis speed to release lock back to Speed PI brake
#define LOCK_ENTER_LOOPS        10        // [5ms]  consecutive slow loops before engaging lock (50 ms)
#define LOCK_ID_AMP             3         // [A]    d-axis holding phase current (auto-compensates deadtime & Vbat)
#define LOCK_ID_TARGET          ((LOCK_ID_AMP * A2BIT_CONV) << 4) // fixdt(1,16,4): 1 A = 800
#define LOCK_ID_STEP            120       // [-]    id_ref ramp step per 5 ms (~100 ms smooth ramp to 3 A)
#define LOCK_VD_MAX             1600      // [-]    hard Vd safety ceiling during lock (~10% PWM duty)

// ############################### MOTOR CONTROL (FOC SPEED) ##################
#define OPEN_MODE               0         // Safe ramp-down mode (disabled / timeout / fault)
#define SPD_MODE                2         // Closed-loop FOC speed mode

#define MOTOR_LEFT_ENA                    // Enable LEFT motor
#define MOTOR_RIGHT_ENA                   // Enable RIGHT motor

// Direction polarity so positive speedL / speedR commands drive both wheels forward
#define INVERT_L_DIRECTION
// #define INVERT_R_DIRECTION

#define DIAG_ENA                1         // Motor diagnostics: 0 = Disabled, 1 = Enabled
#define I_MOT_MAX               20        // [A]   Maximum single-motor phase current (Level 1 FOC limit)
#define I_DC_MAX                17        // [A]   Maximum DC link current (Level 2 PWM chopping limit)
#define N_MOT_MAX               1000      // [rpm] Maximum motor speed (maps +/-1000 input to +/-N_MOT_MAX rpm)

// ############################### INPUT FILTERING ############################
// Hard cap on a wheel's commanded speed [rpm], shared with the ESP32 firmware: change it in
// common/hover_link/limits.h.
#define INPUT_MIN              (-HOVER_MAX_WHEEL_RPM)
#define INPUT_MAX               HOVER_MAX_WHEEL_RPM
#define RATE                    480       // 30.0 in fixdt(1,16,4): max command slew rate per 5 ms
#define FILTER                  6553      // 0.1  in fixdt(0,16,16): low-pass smoothing coefficient

// ############################### UART2 (AGV ESP32) ##########################
#define USART2_BAUD             921600
#define USART2_WORDLENGTH       UART_WORDLENGTH_8B
#define SERIAL_START_FRAME      0xABCD
#define SERIAL_BUFFER_SIZE      64        // DMA circular RX buffer size [bytes]
#define SERIAL_TIMEOUT          160       // Serial command timeout [5 ms loops] (160 = 0.8 s)

// ############################### BUZZER #####################################
#define BUZZER_ENABLED

#endif // CONFIG_H
