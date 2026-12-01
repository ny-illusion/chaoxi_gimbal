/**
 * @file gimbal_imu.h
 * @brief 声明云台 BMI088 姿态采样接口。
 * @board 云台板
 * @vehicle_function 提供对地俯仰角和俯仰角速度。
 * @inputs SPI1、BMI088 加速度和角速度、本机采样间隔。
 * @outputs 姿态有效标志和供调试器观察的俯仰数据。
 * @dependencies gimbal_imu.c、CubeMX 生成的 SPI1 和片选 GPIO。
 * @note 完成陀螺仪零偏校准并取得有效姿态后，才可使用俯仰角反馈。
 */
#ifndef GIMBAL_IMU_H
#define GIMBAL_IMU_H

#include <stdbool.h>
#include <stdint.h>

extern volatile uint8_t gimbal_imu_accel_id;  // BMI088 加速度计芯片 ID，正常为 0x1E
extern volatile uint8_t gimbal_imu_gyro_id;  // BMI088 陀螺仪芯片 ID，正常为 0x0F
extern volatile bool gimbal_imu_configured;  // 芯片 ID 和配置寄存器均已核对
extern volatile bool gimbal_imu_ready;  // 最近一次姿态采样是否有效
extern volatile float gimbal_imu_pitch_deg;  // 对地俯仰角，单位 °
extern volatile float gimbal_imu_pitch_rate_dps;  // 对地俯仰角速度，单位 °/s

void gimbal_imu_start(void);  // 项目函数，在 SPI1 初始化之后配置 BMI088
bool gimbal_imu_sample(uint32_t elapsed_ms);  // 项目函数，采样并更新姿态，返回本次姿态是否可用

#endif
