/**
 * @file gimbal_pitch_feedback.c
 * @brief 配置 CAN1 的俯仰反馈接收并记录编码器遥测。
 * @board 云台板
 * @vehicle_function 提供俯仰轴位置、转速和反馈新鲜度的观测值。
 * @inputs CAN1 FIFO0 接收通知和反馈帧、HAL 毫秒计数。
 * @outputs 编码器角度、转速、转矩电流原始值、反馈时间和帧计数。
 * @dependencies can.h、main.h、STM32F4 HAL bxCAN。
 * @note 重构说明：本文件行为与原代码保持一致。主函数启动接收，FIFO0 中断回调更新反馈。
 */
#include "gimbal_pitch_feedback.h"

#include "can.h"
#include "main.h"

volatile uint16_t pitch_angle_raw;  // 5 号俯仰轴的单圈编码器计数
volatile int16_t pitch_rpm;  // 俯仰轴的有符号转速，单位 rpm
volatile int16_t pitch_torque_current_raw;  // 俯仰电机反馈的有符号转矩电流原始值
volatile uint32_t pitch_feedback_ms;  // 云台板最近收到 0x209 的毫秒时间
volatile uint32_t pitch_feedback_count;  // 云台板收到的有效俯仰反馈帧数

void gimbal_pitch_feedback_start(void)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;  // CAN1 使用滤波器组 0～13
    filter.FilterMode = CAN_FILTERMODE_IDMASK;
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = 0x209U << 5;  // bxCAN 标准 ID 对齐到高半字的位 15～5
    filter.FilterMaskIdHigh = 0x7FFU << 5;  // 比较标准 ID 的所有 11 位，仅接收俯仰反馈 0x209
    filter.FilterMaskIdLow = CAN_ID_EXT | CAN_RTR_REMOTE;  // 同时匹配 IDE 和 RTR，仅接收标准数据帧
    filter.FilterFIFOAssignment = CAN_FILTER_FIFO0;
    filter.FilterActivation = CAN_FILTER_ENABLE;
    if (HAL_CAN_ConfigFilter(&hcan1, &filter) != HAL_OK ||  // HAL 库，写入 CAN 硬件滤波规则
        HAL_CAN_Start(&hcan1) != HAL_OK ||  // HAL 库，启动 CAN 控制器
        HAL_CAN_ActivateNotification(&hcan1, CAN_IT_RX_FIFO0_MSG_PENDING) != HAL_OK)  // HAL 库，开启 FIFO0 待接收消息通知
    {
        Error_Handler();
    }
}

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)  // HAL 回调，项目实现；更新 5 号俯仰电机的反馈
{
    CAN_RxHeaderTypeDef rx_header;
    uint8_t payload[8];
    if (hcan->Instance != CAN1) return;
    if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &rx_header, payload) != HAL_OK) return;  // HAL 库，从 FIFO0 取出帧头和数据
    if (rx_header.StdId != 0x209U || rx_header.DLC != 8U) return;  // 只解析 5 号 GM6020 的 8 字节反馈
    pitch_angle_raw = (uint16_t)(((uint16_t)payload[0] << 8) | payload[1]);  // 俯仰单圈编码器读数，0～8191
    pitch_rpm = (int16_t)(((uint16_t)payload[2] << 8) | payload[3]);  // 俯仰实际转速，高字节在前，单位 rpm
    pitch_torque_current_raw = (int16_t)(((uint16_t)payload[4] << 8) | payload[5]);  // 实际转矩电流，高字节在前
    pitch_feedback_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
    pitch_feedback_count++;
}
