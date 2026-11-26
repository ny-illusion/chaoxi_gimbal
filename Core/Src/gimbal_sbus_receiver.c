/**
 * @file gimbal_sbus_receiver.c
 * @brief 从 USART1 按字节接收 SBUS，并复制完整的遥控快照。
 * @board 云台板
 * @vehicle_function 为云台板的遥控转发提供通道值和接收状态。
 * @inputs USART1 单字节中断、HAL 毫秒计数。
 * @outputs 原始通道、失控标志、有效帧计数和本机接收时间。
 * @dependencies gimbal_sbus_receiver.h、HAL UART、CMSIS 中断屏蔽接口。
 * @note 重构说明：本文件行为与原代码保持一致。接收在中断中进行，快照复制后恢复调用前的中断屏蔽状态。
 */
#include "gimbal_sbus_receiver.h"

static uint8_t received_byte;
static uint8_t frame_buffer[RC_SBUS_FRAME_LENGTH];
static uint8_t buffered_byte_count;

// 这些变量保留原有链接名，便于继续使用已有的调试观察项。
volatile uint16_t rc_ch[RC_SBUS_CHANNEL_COUNT];
volatile uint32_t rc_last_ms;
volatile uint32_t rc_cnt;  // 已通过帧头和帧尾检查的 SBUS 帧数
volatile uint8_t rc_ok;
volatile uint8_t rc_failsafe = 1;

void RC_SBUS_Start(UART_HandleTypeDef *huart)  // 项目函数，在 USART1 上启动单字节中断接收
{
    if (huart == 0 || huart->Instance != USART1) return;
    buffered_byte_count = 0;
    rc_ok = 0;
    rc_failsafe = 1;
    HAL_UART_Receive_IT(huart, &received_byte, 1);  // HAL 库，安排下一次单字节接收
}

void RC_SBUS_ReadByte(UART_HandleTypeDef *huart)  // 项目函数，拼接 25 字节 SBUS 帧，解码通道后续收一个字节
{
    if (huart == 0 || huart->Instance != USART1) return;
    frame_buffer[buffered_byte_count] = received_byte;
    buffered_byte_count++;

    if (buffered_byte_count >= RC_SBUS_FRAME_LENGTH)
    {
        if (frame_buffer[0] == 0x0F && (frame_buffer[24] & 0x0F) == 0x00)  // 检查 SBUS 帧头和帧尾低四位
        {
            for (uint8_t channel_index = 0; channel_index < RC_SBUS_CHANNEL_COUNT; ++channel_index)
            {
                uint32_t channel_start_bit = (uint32_t)channel_index * 11U;
                uint32_t byte_index = 1U + (channel_start_bit >> 3);  // SBUS 字节 0 是帧头，通道位流从字节 1 开始
                uint32_t bit_offset = channel_start_bit & 7U;
                uint32_t channel_window = (uint32_t)frame_buffer[byte_index] |
                                          ((uint32_t)frame_buffer[byte_index + 1] << 8) |
                                          ((uint32_t)frame_buffer[byte_index + 2] << 16);
                rc_ch[channel_index] = (uint16_t)((channel_window >> bit_offset) & 0x07FFU);  // 每路 11 位，通道数据按低位优先排列
            }
            rc_failsafe = (uint8_t)((frame_buffer[23] & 0x0CU) != 0U);  // SBUS 状态字节的 bit2 为丢帧，bit3 为失控
            rc_ok = 1;  // 帧格式正确，遥控是否可用还取决于状态位与接收时间
            rc_last_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
            rc_cnt++;
            buffered_byte_count = 0;
        }
        else
        {
            for (uint8_t byte_index = 0; byte_index < RC_SBUS_FRAME_LENGTH - 1U; ++byte_index)
                frame_buffer[byte_index] = frame_buffer[byte_index + 1];
            buffered_byte_count = RC_SBUS_FRAME_LENGTH - 1U;  // 帧错位时保留最后 24 字节，等待下一个字节
        }
    }
    HAL_UART_Receive_IT(huart, &received_byte, 1);  // HAL 库，安排下一次单字节接收
}

void RC_SBUS_CopyData(RC_SBUS_Snapshot *snapshot)  // 项目函数，在临界区复制接收机通道、状态和本机时间戳
{
    if (snapshot == 0) return;
    uint32_t saved_primask = __get_PRIMASK();  // CMSIS 内核接口，保存当前中断屏蔽状态
    __disable_irq();  // CMSIS 内核接口，暂时屏蔽可屏蔽中断
    for (uint8_t channel_index = 0; channel_index < RC_SBUS_CHANNEL_COUNT; ++channel_index)
        snapshot->channels[channel_index] = rc_ch[channel_index];
    snapshot->last_frame_ms = rc_last_ms;
    snapshot->frame_count = rc_cnt;
    snapshot->valid = rc_ok;
    snapshot->failsafe = rc_failsafe;
    __set_PRIMASK(saved_primask);  // CMSIS 内核接口，恢复进入临界区前的中断状态
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)  // HAL 回调，项目实现；把收到的一个字节交给 SBUS 解析器
{
    RC_SBUS_ReadByte(huart);  // 项目函数，拼接 25 字节 SBUS 帧，解码通道后续收一个字节
}
