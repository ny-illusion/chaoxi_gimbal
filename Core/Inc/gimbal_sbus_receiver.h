/**
 * @file gimbal_sbus_receiver.h
 * @brief 声明 SBUS 帧和通道数量、遥控快照以及接收接口。
 * @board 云台板
 * @vehicle_function 为转发模块提供一致的多通道接收结果。
 * @inputs USART1 句柄或待填充的快照地址。
 * @outputs RC_SBUS_Snapshot 及原有 RC_SBUS_* 接口。
 * @dependencies main.h 提供的 HAL 类型、gimbal_sbus_receiver.c。
 * @note 重构说明：本文件行为与原代码保持一致。快照中的时间戳使用本板毫秒时基。
 */
#ifndef GIMBAL_SBUS_RECEIVER_H
#define GIMBAL_SBUS_RECEIVER_H

#include "main.h"

#define RC_SBUS_FRAME_LENGTH 25U
#define RC_SBUS_CHANNEL_COUNT 16U

typedef struct
{
    uint16_t channels[RC_SBUS_CHANNEL_COUNT];  // 按 SBUS 通道号索引，每路原始值占 11 位
    uint32_t last_frame_ms;  // 生成该快照的板子最近收到帧的时间，单位 ms
    uint32_t frame_count;  // 已接收的格式正确的帧数，包括遥控标记失控的帧
    uint8_t valid;  // 已经收到格式正确的帧，仍需结合 failsafe 与帧龄判断
    uint8_t failsafe;  // 源遥控丢帧、失控或被发送端判为过期
} RC_SBUS_Snapshot;
void RC_SBUS_Start(UART_HandleTypeDef *huart);  // 项目函数，在 USART1 上启动单字节中断接收
void RC_SBUS_ReadByte(UART_HandleTypeDef *huart);  // 项目函数，拼接 25 字节 SBUS 帧，解码通道后续收一个字节
void RC_SBUS_CopyData(RC_SBUS_Snapshot *snapshot);  // 项目函数，在临界区复制接收机通道、状态和本机时间戳
#endif
