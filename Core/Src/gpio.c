/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file gpio.c
  * @brief GPIO 端口时钟配置
  * @board 云台板
  * @vehicle_function 为串口和 CAN 等外设启用板上端口时钟
  * @inputs CubeMX 指定的 GPIO 端口
  * @outputs GPIOA、GPIOB、GPIOD 和 GPIOH 时钟
  * @dependencies STM32F4 HAL GPIO 和 RCC
  * @note 重构说明：本文件行为与原代码保持一致。main 在其他板级外设之前调用 MX_GPIO_Init。
  *
  * This file provides code for the configuration
  *          of all used GPIO pins.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
#include "gpio.h"
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */
/* USER CODE BEGIN 1 */
/* USER CODE END 1 */

void MX_GPIO_Init(void)  // CubeMX 生成，打开云台板 GPIO 端口时钟
{
    __HAL_RCC_GPIOA_CLK_ENABLE();  // HAL 宏，打开 GPIOA 时钟
    __HAL_RCC_GPIOB_CLK_ENABLE();  // HAL 宏，打开 GPIOB 时钟
    __HAL_RCC_GPIOD_CLK_ENABLE();  // HAL 宏，打开 GPIOD 时钟
    __HAL_RCC_GPIOH_CLK_ENABLE();  // HAL 宏，打开 GPIOH 时钟
}
/* USER CODE BEGIN 2 */
/* USER CODE END 2 */
