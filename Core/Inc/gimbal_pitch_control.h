/**
 * @file gimbal_pitch_control.h
 * @brief 定义云台对地调平参数，并声明主循环控制入口。
 * @board 云台板
 * @vehicle_function 以 IMU 的对地俯仰角控制 5 号 GM6020。
 * @inputs CH2 摇杆、实测上下机械限位、电机方向和 IMU 水平参考值。
 * @outputs 俯仰目标角参数和 CAN 指令的调试变量。
 * @dependencies gimbal_pitch_control.c、gimbal_imu.c、gimbal_pitch_feedback.c。
 * @note 编码器两端读数用于机械限位，实际水平参考值由 IMU 标定。
 */
#ifndef GIMBAL_PITCH_CONTROL_H
#define GIMBAL_PITCH_CONTROL_H

#include <stdint.h>

#define PITCH_LIMIT_A_RAW        4235U  // 实测前仰下限，编码器读数较小的一端
#define PITCH_LIMIT_B_RAW        5735U  // 实测后仰上限，编码器读数较大的一端
#define PITCH_MOTOR_SIGN         1      // 后仰时编码器和换轴后的 Pitch 均增大
#define PITCH_IMU_LEVEL_DEG      0.0f   // 云台实际摆平时的 gimbal_imu_pitch_deg
#define PITCH_GRAVITY_LEVEL_VOLTAGE (-4000.0f)  // 水平时抵消后倒重力矩的 CAN 电压给定初值
#define PITCH_STICK_RANGE_DEG    30.0f  // CH2 满杆时的对地俯仰角偏移，单位 °
#define PITCH_STICK_DIRECTION    1.0f   // 原始值增大时后仰，摇杆方向相反时改为 −1

extern volatile int16_t pitch_can_voltage;  // 最近成功提交到 CAN 邮箱的俯仰给定值
extern volatile float pitch_target_deg;  // CH2 给出的目标俯仰角，单位 °

void gimbal_pitch_control_update(void);  // 项目函数，每 5 ms 更新 IMU 和俯仰控制

#endif
