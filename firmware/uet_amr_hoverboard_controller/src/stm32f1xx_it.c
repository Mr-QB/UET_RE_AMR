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
 *   Retained only required IRQ handlers (SysTick, USART2, DMA1 Ch6/Ch7).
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
#include "stm32f1xx.h"
#include "stm32f1xx_it.h"
#include "defines.h"
#include "config.h"
#include "util.h"

extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern UART_HandleTypeDef huart2;

void NMI_Handler(void) {}
void HardFault_Handler(void) { while (1) {} }
void MemManage_Handler(void) { while (1) {} }
void BusFault_Handler(void) { while (1) {} }
void UsageFault_Handler(void) { while (1) {} }
void SVC_Handler(void) {}
void DebugMon_Handler(void) {}
void PendSV_Handler(void) {}

void SysTick_Handler(void) {
  HAL_IncTick();
  HAL_SYSTICK_IRQHandler();
}

void DMA1_Channel6_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

void DMA1_Channel7_IRQHandler(void) {
  HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

void USART2_IRQHandler(void) {
  HAL_UART_IRQHandler(&huart2);
  if (RESET != __HAL_UART_GET_IT_SOURCE(&huart2, UART_IT_IDLE)) {
    __HAL_UART_CLEAR_IDLEFLAG(&huart2);
    usart2_rx_check();
  }
}
