/**
 * @file gimbal_pitch_feedback.h
 * @brief 声明俯仰反馈接收的启动入口。
 * @board 云台板
 * @vehicle_function 在云台板上电时使能俯仰编码器遥测。
 * @inputs 调用前已完成 CAN1 的 CubeMX 初始化。
 * @outputs 按原顺序配置过滤器、启动 CAN1 并开启 FIFO0 通知。
 * @dependencies gimbal_pitch_feedback.c、CAN1。
 * @note 重构说明：本文件行为与原代码保持一致。由主函数在 SBUS 接收启动后调用。
 */
#ifndef GIMBAL_PITCH_FEEDBACK_H
#define GIMBAL_PITCH_FEEDBACK_H

#ifdef __cplusplus
extern "C" {
#endif

void gimbal_pitch_feedback_start(void);

#ifdef __cplusplus
}
#endif

#endif
