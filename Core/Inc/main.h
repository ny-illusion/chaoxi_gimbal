/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file main.h
  * @brief 声明板级故障处理入口并引入 HAL 类型。
  * @board 云台板
  * @vehicle_function 提供云台板外设初始化失败时使用的共同入口。
  * @inputs STM32F4 HAL 类型和板级错误。
  * @outputs Error_Handler 的 C 接口。
  * @dependencies stm32f4xx_hal.h、main.c。
  * @note 重构说明：本文件行为与原代码保持一致。由 CubeMX 外设文件和接收初始化代码包含。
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
#ifndef __MAIN_H
#define __MAIN_H
#ifdef __cplusplus
extern "C"
{
#endif

#include "stm32f4xx_hal.h"
/* USER CODE BEGIN Includes */
/* USER CODE END Includes */
/* USER CODE BEGIN ET */
/* USER CODE END ET */
/* USER CODE BEGIN EC */
/* USER CODE END EC */
/* USER CODE BEGIN EM */
/* USER CODE END EM */
    void Error_Handler(void);  // CubeMX 生成的错误处理入口
/* USER CODE BEGIN EFP */
/* USER CODE END EFP */
/* USER CODE BEGIN Private defines */
/* USER CODE END Private defines */
#ifdef __cplusplus
}
#endif
#endif
