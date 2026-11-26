/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file usart.c
  * @brief USART1 串口与接收中断配置
  * @board 云台板
  * @vehicle_function 为 SBUS 接收机提供串口输入通道
  * @inputs USART1 配置、时钟和对应的复用引脚
  * @outputs huart1 句柄、串口与 NVIC 配置
  * @dependencies STM32F4 HAL UART、GPIO、RCC 和 NVIC
  * @note 重构说明：本文件行为与原代码保持一致。main 在配置 USART1 后启动 SBUS 单字节接收。
  *
  * This file provides code for the configuration
  *          of the USART instances.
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
#include "usart.h"
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */
UART_HandleTypeDef huart1;

void MX_USART1_UART_Init(void)  // CubeMX 生成，配置 USART1 为 100000 波特、偶校验、2 个停止位
{
  /* USER CODE BEGIN USART1_Init 0 */
  /* USER CODE END USART1_Init 0 */
  /* USER CODE BEGIN USART1_Init 1 */
  /* USER CODE END USART1_Init 1 */
    huart1.Instance = USART1;
    huart1.Init.BaudRate = 100000;
    huart1.Init.WordLength = UART_WORDLENGTH_9B;  // 9 位字长包含偶校验位，SBUS 有效数据为 8 位
    huart1.Init.StopBits = UART_STOPBITS_2;
    huart1.Init.Parity = UART_PARITY_EVEN;
    huart1.Init.Mode = UART_MODE_RX;  // 接收机信号进入 PB7（USART1_RX）
    huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK)  // HAL 库，装载串口帧格式和波特率
    {
        Error_Handler();
    }
  /* USER CODE BEGIN USART1_Init 2 */
  /* USER CODE END USART1_Init 2 */
}

void HAL_UART_MspInit(UART_HandleTypeDef *uartHandle)  // HAL 硬件初始化钩子，CubeMX 生成实现
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};
    if (uartHandle->Instance == USART1)
    {
  /* USER CODE BEGIN USART1_MspInit 0 */
  /* USER CODE END USART1_MspInit 0 */
        __HAL_RCC_USART1_CLK_ENABLE();  // HAL 宏，打开USART1 时钟
        __HAL_RCC_GPIOB_CLK_ENABLE();  // HAL 宏，打开 GPIOB 时钟
        GPIO_InitStruct.Pin = GPIO_PIN_7 | GPIO_PIN_6;
        GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
        GPIO_InitStruct.Pull = GPIO_NOPULL;
        GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
        GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
        HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);  // HAL 库，装载引脚模式和复用配置
        HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);  // HAL 库，设置中断抢占和子优先级
        HAL_NVIC_EnableIRQ(USART1_IRQn);  // HAL 库，允许此中断进入 NVIC
  /* USER CODE BEGIN USART1_MspInit 1 */
  /* USER CODE END USART1_MspInit 1 */
    }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *uartHandle)  // HAL 硬件反初始化钩子，CubeMX 生成实现
{
    if (uartHandle->Instance == USART1)
    {
  /* USER CODE BEGIN USART1_MspDeInit 0 */
  /* USER CODE END USART1_MspDeInit 0 */
        __HAL_RCC_USART1_CLK_DISABLE();  // HAL 宏，关闭USART1 时钟
        HAL_GPIO_DeInit(GPIOB, GPIO_PIN_7 | GPIO_PIN_6);  // HAL 库，释放外设引脚
        HAL_NVIC_DisableIRQ(USART1_IRQn);  // HAL 库，屏蔽此中断
  /* USER CODE BEGIN USART1_MspDeInit 1 */
  /* USER CODE END USART1_MspDeInit 1 */
    }
}
/* USER CODE BEGIN 1 */
/* USER CODE END 1 */
