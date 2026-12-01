/**
 * @file gimbal_remote_communication.c
 * @brief 将本板最近的 SBUS 快照编码并转发到底盘。
 * @board 云台板
 * @vehicle_function 向底盘提供遥控通道和接收机有效状态。
 * @inputs 本机滴答、SBUS 快照和 CAN 发送邮箱状态。
 * @outputs CAN1 遥控标准数据帧。
 * @dependencies gimbal_sbus_receiver.h、can.h、STM32F4 HAL。
 * @note 重构说明：本文件行为与原代码保持一致。由主循环反复调用，发送尝试的时间和邮箱状态跨调用保留。
 */
#include "gimbal_remote_communication.h"

#include "can.h"
#include "gimbal_sbus_receiver.h"

#define CHASSIS_REMOTE_CAN_ID 0x301U  // 两板约定的遥控标准数据帧
#define CHASSIS_REMOTE_PERIOD_MS 10U  // 两次遥控发送尝试的最小间隔，单位 ms
#define SBUS_TIMEOUT_MS 100U  // 云台板判断本机 SBUS 快照过期的时限，单位 ms

void gimbal_forward_remote_if_due(void)  // 项目函数，每 10 ms 尝试向底盘转发五路遥控通道和有效位
{
    static uint32_t last_attempt_ms;
    static uint32_t previous_mailbox;
    uint32_t now_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
    if ((uint32_t)(now_ms - last_attempt_ms) < CHASSIS_REMOTE_PERIOD_MS) return;
    last_attempt_ms = now_ms;
    // 本板还发送俯仰命令，先核对原邮箱中仍是遥控帧，再撤销。
    if (previous_mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan1, previous_mailbox) &&
        (hcan1.Instance->sTxMailBox[POSITION_VAL(previous_mailbox)].TIR >> 21) == CHASSIS_REMOTE_CAN_ID)
    {
        HAL_CAN_AbortTxRequest(&hcan1, previous_mailbox);  // HAL 库，撤销上一周期滞留的遥控帧
        return;
    }
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U) return;  // HAL 库，查询空闲发送邮箱数

    RC_SBUS_Snapshot remote_snapshot;
    RC_SBUS_CopyData(&remote_snapshot);  // 项目函数，在临界区复制接收机通道、状态和本机时间戳
    static const uint8_t channel_order[] = {0, 2, 3, 4, 5};  // 按 yaw、前后、横移、SC、SD 的顺序传五路原始值
    uint64_t packed_channels = 0;
    for (unsigned channel_index = 0; channel_index < sizeof(channel_order); ++channel_index)
    {
        // 每路占 11 位，五路共 55 位。
        packed_channels |= (uint64_t)(remote_snapshot.channels[channel_order[channel_index]] & 0x7FFU)
                           << (11U * channel_index);
    }

    uint8_t payload[8];
    for (unsigned byte_index = 0; byte_index < 7; ++byte_index)
    {
        payload[byte_index] = (uint8_t)(packed_channels >> (8U * byte_index));  // 最低字节先发，payload[6] 最高位预留
    }
    payload[7] = remote_snapshot.valid && !remote_snapshot.failsafe &&  // bit0 同时反映 SBUS 帧状态与接收超时
                 (uint32_t)(HAL_GetTick() - remote_snapshot.last_frame_ms) <= SBUS_TIMEOUT_MS;  // HAL 库，读取本板的毫秒计数

    CAN_TxHeaderTypeDef tx_header = {
        .StdId = CHASSIS_REMOTE_CAN_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    uint32_t queued_mailbox;
    if (HAL_CAN_AddTxMessage(&hcan1, &tx_header, payload, &queued_mailbox) == HAL_OK)  // HAL 库，将一帧交给硬件发送邮箱
    {
        previous_mailbox = queued_mailbox;
    }
}
