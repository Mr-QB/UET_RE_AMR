/**
 * @file wheels.h
 * @brief Wheel settings of the link between the ESP32 and the STM32 hoverboard controller.
 *
 * On the link, positive always means the wheel rolls the robot forward (command, speed, ticks).
 * The STM32 does the flipping, so the ESP32 never needs to know how the motors are mounted.
 *
 * Plain C on purpose: the STM32 project is C, the ESP32 firmware is C++, and both include this file
 * (add -I<repo>/common to the build flags). Change a number here and both sides follow.
 */

#ifndef UET_AMR_COMMON__HOVER_LINK__WHEELS_H_
#define UET_AMR_COMMON__HOVER_LINK__WHEELS_H_

/* Hard cap on a wheel's commanded speed, in rpm. The ESP32 scales its commands to stay within it,
 * and the STM32 clamps whatever it receives to it. */
#define HOVER_MAX_WHEEL_RPM 100

/* Mirrored motors: define for each one the STM32 must run backwards to drive the robot forward. */
#define INVERT_L_DIRECTION
/* #define INVERT_R_DIRECTION */

#endif /* UET_AMR_COMMON__HOVER_LINK__WHEELS_H_ */
