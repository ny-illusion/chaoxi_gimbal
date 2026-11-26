/**
 * @file gimbal_remote_communication.h
 * @brief 声明云台板向底盘转发遥控数据的轮询入口。
 * @board 云台板
 * @vehicle_function 让主循环按既有周期向底盘提供操作员输入。
 * @inputs 主循环调用，接口无参数。
 * @outputs 到达发送时刻时尝试投递 CAN 帧。
 * @dependencies gimbal_remote_communication.c。
 * @note 重构说明：本文件行为与原代码保持一致。模块内部管理上次尝试时间及发送邮箱。
 */
#ifndef GIMBAL_REMOTE_COMMUNICATION_H
#define GIMBAL_REMOTE_COMMUNICATION_H

#ifdef __cplusplus
extern "C" {
#endif

void gimbal_forward_remote_if_due(void);

#ifdef __cplusplus
}
#endif

#endif
