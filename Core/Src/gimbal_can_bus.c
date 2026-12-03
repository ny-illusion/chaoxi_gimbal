/**
 * @file gimbal_can_bus.c
 * @brief 管理 CAN1 上的俯仰反馈、俯仰电压命令和底盘遥控转发。
 * @board 云台板
 * @vehicle_function 接收 0x209，发送 0x2FF 和 0x301。
 * @inputs CAN1 FIFO0 反馈帧、俯仰电压给定和遥控快照。
 * @outputs 电机遥测、电压命令和底盘遥控数据帧。
 * @dependencies can.h、main.h、STM32F4 HAL bxCAN。
 * @note FIFO0 中断写入电机反馈，主循环复制反馈并提交发送请求。
 */
#include "gimbal_can_bus.h"
#include "motor2006.h"

#include "can.h"
#include "main.h"

#define PITCH_FEEDBACK_ID    0x209U
#define PITCH_COMMAND_ID     0x2FFU
#define CHASSIS_REMOTE_ID    0x301U
#define CHASSIS_REMOTE_PERIOD_MS 10U

volatile PitchMotorFeedback pitch_motor_feedback;
volatile int16_t pitch_can_voltage;  // 最近成功写入 CAN 发送邮箱的电压给定

void gimbal_can_start(void)
{
    CAN_FilterTypeDef filter = {0};
    filter.FilterBank = 0;
    filter.SlaveStartFilterBank = 14;  // CAN1 使用滤波器组 0～13
    filter.FilterMode = CAN_FILTERMODE_IDLIST;  // 32 位列表模式，精确接收两个标准数据帧
    filter.FilterScale = CAN_FILTERSCALE_32BIT;
    filter.FilterIdHigh = PITCH_FEEDBACK_ID << 5;  // bxCAN 标准 ID 对齐到高半字的位 15～5
    filter.FilterIdLow = 0U;
    filter.FilterMaskIdHigh = MOTOR2006_FEEDBACK_ID << 5;  // 列表的第二个 ID 为 0x205
    filter.FilterMaskIdLow = 0U;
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
    if (rx_header.IDE != CAN_ID_STD || rx_header.RTR != CAN_RTR_DATA || rx_header.DLC != 8U) return;
    if (rx_header.StdId == MOTOR2006_FEEDBACK_ID)
    {
        Motor2006_ReadFeedback(payload);
        return;
    }
    if (rx_header.StdId != PITCH_FEEDBACK_ID) return;
    pitch_motor_feedback.encoder = (uint16_t)(((uint16_t)payload[0] << 8) | payload[1]);  // 各字段均为高字节在前
    pitch_motor_feedback.rpm = (int16_t)(((uint16_t)payload[2] << 8) | payload[3]);
    pitch_motor_feedback.torque_current_raw = (int16_t)(((uint16_t)payload[4] << 8) | payload[5]);
    pitch_motor_feedback.received_ms = HAL_GetTick();  // HAL 库，读取本板的毫秒计数
    pitch_motor_feedback.frame_count++;
    pitch_motor_feedback.received = true;
}

bool gimbal_can_read_pitch(PitchMotorFeedback *feedback)  // 项目函数，在临界区复制整帧反馈及接收状态
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    *feedback = pitch_motor_feedback;
    __set_PRIMASK(primask);  // CMSIS 内核接口，恢复调用前的中断屏蔽状态
    return feedback->received;
}

static bool send_can_frame(uint32_t id, uint8_t payload[8], uint32_t *last_mailbox)
{
    // 两种报文各自记录上次邮箱。邮箱可能被复用，撤销滞留帧前先核对标准 ID。
    if (*last_mailbox && HAL_CAN_IsTxMessagePending(&hcan1, *last_mailbox) &&
        (hcan1.Instance->sTxMailBox[POSITION_VAL(*last_mailbox)].TIR >> 21) == id)
    {
        HAL_CAN_AbortTxRequest(&hcan1, *last_mailbox);
        return false;
    }
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U) return false;

    CAN_TxHeaderTypeDef header = {.StdId = id, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(&hcan1, &header, payload, &mailbox) != HAL_OK) return false;
    *last_mailbox = mailbox;
    return true;
}

void gimbal_can_send_pitch_voltage(int16_t voltage)
{
    static uint32_t last_mailbox;
    const uint16_t raw = (uint16_t)voltage;
    uint8_t payload[8] = {(uint8_t)(raw >> 8), (uint8_t)raw};  // 5 号电机占前两字节，高字节在前
    if (send_can_frame(PITCH_COMMAND_ID, payload, &last_mailbox)) pitch_can_voltage = voltage;
}

void gimbal_can_forward_remote(const RC_SBUS_Snapshot *remote, uint32_t now_ms)
{
    static uint32_t last_attempt_ms;
    static uint32_t last_mailbox;
    if (now_ms - last_attempt_ms < CHASSIS_REMOTE_PERIOD_MS) return;
    last_attempt_ms = now_ms;

    // 与底盘约定的通道顺序，每路 11 位，共 55 位，低字节先发。
    static const uint8_t channels[] = {REMOTE_YAW, REMOTE_FORWARD, REMOTE_STRAFE, REMOTE_SC, REMOTE_SD};
    uint64_t packed = 0;
    for (unsigned i = 0; i < sizeof(channels); ++i)
        packed |= (uint64_t)(remote->channels[channels[i]] & 0x7FFU) << (11U * i);

    uint8_t payload[8];
    for (unsigned i = 0; i < 7U; ++i) payload[i] = (uint8_t)(packed >> (8U * i));
    payload[7] = gimbal_remote_is_online(remote, now_ms);  // 底盘独立读取 SD，末字节只标记链路有效
    send_can_frame(CHASSIS_REMOTE_ID, payload, &last_mailbox);

    // 0x302 只传给底盘，由底盘统一发送电机组帧 0x1FF。
    static uint32_t motor2006_mailbox;
    const uint16_t bits = (uint16_t)Motor2006_Current(remote);
    uint8_t request[8] = {(uint8_t)(bits >> 8), (uint8_t)bits};
    send_can_frame(MOTOR2006_RELAY_ID, request, &motor2006_mailbox);
}
