/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file usart.h
  * @brief USART1 串口与接收中断配置的声明
  * @board 云台板
  * @vehicle_function 为 SBUS 接收机提供串口输入通道
  * @inputs USART1 配置、时钟和对应的复用引脚
  * @outputs 板级外设句柄与初始化函数声明
  * @dependencies STM32F4 HAL UART、GPIO、RCC 和 NVIC
  * @note 重构说明：本文件行为与原代码保持一致。main 在配置 USART1 后启动 SBUS 单字节接收。
  *
  * This file contains all the function prototypes for
  *          the usart.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */
/* USER CODE END Includes */

extern UART_HandleTypeDef huart1;

/* USER CODE BEGIN Private defines */
/* USER CODE END Private defines */

void MX_USART1_UART_Init(void);

/* USER CODE BEGIN Prototypes */
/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

