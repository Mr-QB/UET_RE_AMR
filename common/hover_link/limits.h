/**
 * @file limits.h
 * @brief Limits the ESP32 and the STM32 hoverboard controller must agree on.
 *
 * Plain C on purpose: the STM32 project is C, the ESP32 firmware is C++, and both include this file
 * (add -I<repo>/common to the build flags). Change a number here and both sides follow.
 */

#ifndef UET_AMR_COMMON__HOVER_LINK__LIMITS_H_
#define UET_AMR_COMMON__HOVER_LINK__LIMITS_H_

/* Hard cap on a wheel's commanded speed, in rpm. The ESP32 scales its commands to stay within it,
 * and the STM32 clamps whatever it receives to it. */
#define HOVER_MAX_WHEEL_RPM 100

#endif /* UET_AMR_COMMON__HOVER_LINK__LIMITS_H_ */
