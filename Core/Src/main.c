/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file main.c
  * @brief 完成云台板上电初始化，在裸机主循环中转发遥控数据。
  * @board 云台板
  * @vehicle_function 启动遥控输入及俯仰反馈接收，向底盘提供操作员输入。
  * @inputs 复位入口、外部时钟和各外设初始化结果。
  * @outputs 系统时钟、运行中的接收中断和主循环。
  * @dependencies STM32F4 HAL、CubeMX 外设初始化、SBUS 接收、CAN 转发与俯仰反馈模块。
  * @note 重构说明：本文件行为与原代码保持一致。先启动 USART1 接收，再启用 CAN 接收通知。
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
#include "main.h"
#include "can.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"
/* USER CODE BEGIN Includes */
#include "gimbal_sbus_receiver.h"
#include "gimbal_remote_communication.h"
#include "gimbal_pitch_feedback.h"
/* USER CODE END Includes */
/* USER CODE BEGIN PTD */
/* USER CODE END PTD */
/* USER CODE BEGIN PD */
/* USER CODE END PD */
/* USER CODE BEGIN PM */
/* USER CODE END PM */
/* USER CODE BEGIN PV */
/* USER CODE END PV */

void SystemClock_Config(void);  // CubeMX 生成，配置 HSE、PLL 和总线分频
/* USER CODE BEGIN PFP */
/* USER CODE END PFP */
/* USER CODE BEGIN 0 */
/* USER CODE END 0 */

int main(void)  // CubeMX 生成入口，项目在用户区接收 SBUS 并向底盘转发
{
  /* USER CODE BEGIN 1 */
  /* USER CODE END 1 */
    HAL_Init();  // HAL 库，初始化 HAL 和系统滴答
  /* USER CODE BEGIN Init */
  /* USER CODE END Init */
    SystemClock_Config();
  /* USER CODE BEGIN SysInit */
  /* USER CODE END SysInit */
    MX_GPIO_Init();  // CubeMX 生成，打开云台板 GPIO 端口时钟
    MX_CAN1_Init();  // CubeMX 生成，配置 CAN1 为 1 Mbit/s 标准工作模式
    MX_TIM6_Init();  // CubeMX 生成，配置 TIM6 为 1 ms 更新周期
    MX_USART1_UART_Init();  // CubeMX 生成，配置 USART1 为 100000 波特、偶校验、2 个停止位
  /* USER CODE BEGIN 2 */
    RC_SBUS_Start(&huart1);  // 项目函数，在 USART1 上启动单字节中断接收

    gimbal_pitch_feedback_start();
  /* USER CODE END 2 */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
    /* USER CODE END WHILE */
    /* USER CODE BEGIN 3 */
        gimbal_forward_remote_if_due();  // 项目函数，每 10 ms 尝试向底盘转发五路遥控通道和有效位
    }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)  // CubeMX 生成，配置 HSE、PLL 和总线分频
{
    RCC_OscInitTypeDef RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};
    __HAL_RCC_PWR_CLK_ENABLE();  // HAL 宏，打开PWR 时钟
    __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);
    RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState = RCC_HSE_ON;
    RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLM = 6;
    RCC_OscInitStruct.PLL.PLLN = 168;
    RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
    RCC_OscInitStruct.PLL.PLLQ = 4;
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)  // HAL 库，应用振荡器和 PLL 配置
    {
        Error_Handler();
    }
    RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)  // HAL 库，切换时钟源并设置总线分频
    {
        Error_Handler();
    }
}
/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

void Error_Handler(void)  // CubeMX 生成的错误处理入口
{
  /* USER CODE BEGIN Error_Handler_Debug */
    __disable_irq();  // CMSIS 内核接口，错误处理时关闭可屏蔽中断
    while (1)
    {
    }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)  // HAL 断言钩子，CubeMX 生成实现
{
  /* USER CODE BEGIN 6 */
  /* USER CODE END 6 */
}
#endif
