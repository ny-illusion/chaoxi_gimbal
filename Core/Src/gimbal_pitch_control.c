/**
 * @file gimbal_pitch_control.c
 * @brief 使用 IMU 跟踪遥控给出的对地俯仰角，并限制机械行程。
 * @board 云台板
 * @vehicle_function 在 SD 使能期间用 CH2 控制俯仰角，松杆回到对地水平。
 * @inputs 对地俯仰角和角速度、编码器反馈、遥控状态。
 * @outputs CAN1 标准帧 0x2FF 的 5 号 GM6020 电压给定。
 * @dependencies gimbal_imu.h、gimbal_pitch_feedback.h、gimbal_sbus_receiver.h、STM32F4 HAL。
 * @note 机械参数或电机方向待确认时照常采样 IMU，并向已反馈的电机发送零驱动。
 */
#include "gimbal_pitch_control.h"

#include <math.h>
#include "can.h"
#include "gimbal_imu.h"
#include "gimbal_pitch_feedback.h"
#include "gimbal_sbus_receiver.h"

#define PITCH_PERIOD_MS         5U    // 主循环中两次采样和调平之间的最短间隔，单位 ms
#define PITCH_FEEDBACK_MAX_MS   20U   // 允许的最大控制间隔和编码器反馈帧龄，单位 ms
#define PITCH_SBUS_TIMEOUT_MS   100U  // 遥控帧超时门限，单位 ms
#define PITCH_ENCODER_COUNTS    8192  // GM6020 单圈编码器计数
#define PITCH_LIMIT_MARGIN      24   // 双端各预留约 1°，用于提前减小指令
#define PITCH_CAN_ID            0x2FFU  // 5～7 号 GM6020 共用的电压给定帧
#define PITCH_VOLTAGE_LIMIT     5000.0f  // 首版调试用的驱动上限
#define PITCH_INTEGRAL_LIMIT    1000.0f  // PID 积分项的驱动给定上限
#define PITCH_KP                1000.0f  // 对地俯仰角误差的比例增益
#define PITCH_KI                100.0f  // 积分增益，用于补偿持续的角度偏差
#define PITCH_KD                25.0f   // 用 IMU 俯仰角速度提供微分阻尼
#define PITCH_GRAVITY_RAMP_S    0.5f    // 使能后重力补偿从零升到设定值的时间，单位 s
#define PITCH_RAD_PER_DEG       0.0174532925f
#define PITCH_STICK_CHANNEL     1U       // CH2 对应 SBUS 数组下标 1
#define PITCH_STICK_CENTER      1024.0f  // 摇杆回中的标定原始值
#define PITCH_STICK_HALF_RANGE  671.0f   // 从中位到满杆的原始值差
#define PITCH_STICK_DEADBAND    0.05f    // 中位死区占半量程的比例

volatile int16_t pitch_can_voltage;
volatile float pitch_target_deg;

static float integral_voltage;  // 跨控制周期保留的积分给定
static float gravity_scale;  // 当前已加上的重力补偿比例，范围 0～1

// 本机的两个限位在编码器同一圈内，可直接比较原始值。
_Static_assert(PITCH_LIMIT_B_RAW < PITCH_ENCODER_COUNTS &&
               PITCH_LIMIT_B_RAW > PITCH_LIMIT_A_RAW + 2U * PITCH_LIMIT_MARGIN + 1U &&
               PITCH_LIMIT_B_RAW - PITCH_LIMIT_A_RAW < PITCH_ENCODER_COUNTS / 2,
               "Pitch encoder limits must be ordered within one turn");
_Static_assert(PITCH_MOTOR_SIGN == -1 || PITCH_MOTOR_SIGN == 0 || PITCH_MOTOR_SIGN == 1,
               "Pitch motor direction must be -1, 0 or 1");

static float clamp(float value, float min, float max)  // 项目函数，将控制量夹在指定范围内
{
    return fmaxf(min, fminf(max, value));
}

static float pitch_target_from_stick(uint16_t raw)  // 项目函数，把 CH2 换算成相对水平的目标角
{
    const float stick = clamp(((float)raw - PITCH_STICK_CENTER) / PITCH_STICK_HALF_RANGE, -1.0f, 1.0f);
    const float magnitude = fmaxf(0.0f, fabsf(stick) - PITCH_STICK_DEADBAND) /
                            (1.0f - PITCH_STICK_DEADBAND);
    return copysignf(magnitude, stick) * PITCH_STICK_RANGE_DEG * PITCH_STICK_DIRECTION;
}

static int16_t pitch_voltage(uint16_t encoder, uint32_t elapsed_ms, bool enabled, float target_deg)  // 项目函数，结合对地误差和机械限位计算电压给定
{
    if (!enabled || PITCH_MOTOR_SIGN == 0)
    {
        integral_voltage = 0.0f;  // 关闭驱动或参数无效时清除积分
        gravity_scale = 0.0f;
        return 0;
    }

    // 正给定对应编码器递增。只缩小继续朝相应限位运动的电压范围。
    const int32_t distance_to_lower = (int32_t)encoder - (int32_t)PITCH_LIMIT_A_RAW;
    const int32_t distance_to_upper = (int32_t)PITCH_LIMIT_B_RAW - (int32_t)encoder;
    const float min_voltage = -PITCH_VOLTAGE_LIMIT *
        clamp((float)(distance_to_lower - PITCH_LIMIT_MARGIN) / PITCH_LIMIT_MARGIN, 0.0f, 1.0f);
    const float max_voltage = PITCH_VOLTAGE_LIMIT *
        clamp((float)(distance_to_upper - PITCH_LIMIT_MARGIN) / PITCH_LIMIT_MARGIN, 0.0f, 1.0f);

    const float dt = (float)elapsed_ms * 0.001f;
    const float tilt_deg = gimbal_imu_pitch_deg - PITCH_IMU_LEVEL_DEG;
    const float error = (target_deg - tilt_deg) * PITCH_MOTOR_SIGN;  // 用摇杆目标角减去实测对地俯仰
    const float pd_voltage = PITCH_KP * error -
                             PITCH_KD * gimbal_imu_pitch_rate_dps * PITCH_MOTOR_SIGN;
    const float next_integral = clamp(integral_voltage + PITCH_KI * error * dt,
                                      -PITCH_INTEGRAL_LIMIT, PITCH_INTEGRAL_LIMIT);
    // 重心偏后的力矩按水平附近的余弦模型估算，最终给定仍受机械限位和驱动上限限制。
    gravity_scale = fminf(1.0f, gravity_scale + dt / PITCH_GRAVITY_RAMP_S);
    const float gravity_voltage = gravity_scale * PITCH_GRAVITY_LEVEL_VOLTAGE *
                                  cosf(tilt_deg * PITCH_RAD_PER_DEG);
    const float request = pd_voltage + next_integral + gravity_voltage;
    const float output = clamp(request, min_voltage, max_voltage);
    // 限幅时只在误差能减小饱和程度的方向更新积分。
    if ((request - output) * error <= 0.0f)
        integral_voltage = next_integral;
    return (int16_t)output;
}

static void send_pitch_voltage(int16_t voltage)  // 项目函数，向 CAN1 邮箱提交 5 号电机的电压给定
{
    static uint32_t previous_mailbox;
    if (previous_mailbox != 0U && HAL_CAN_IsTxMessagePending(&hcan1, previous_mailbox) &&
        (hcan1.Instance->sTxMailBox[POSITION_VAL(previous_mailbox)].TIR >> 21) == PITCH_CAN_ID)
    {
        // 只撤销仍滞留的俯仰帧，邮箱可能已经被遥控转发复用。
        HAL_CAN_AbortTxRequest(&hcan1, previous_mailbox);
        return;
    }
    if (HAL_CAN_GetTxMailboxesFreeLevel(&hcan1) == 0U) return;

    CAN_TxHeaderTypeDef header = {
        .StdId = PITCH_CAN_ID, .IDE = CAN_ID_STD, .RTR = CAN_RTR_DATA, .DLC = 8U};
    const uint16_t raw_voltage = (uint16_t)voltage;
    uint8_t payload[8] = {(uint8_t)(raw_voltage >> 8), (uint8_t)raw_voltage};  // 5 号用前两个字节，高字节在前
    uint32_t mailbox;
    if (HAL_CAN_AddTxMessage(&hcan1, &header, payload, &mailbox) == HAL_OK)
    {
        previous_mailbox = mailbox;
        pitch_can_voltage = voltage;
    }
}

void gimbal_pitch_control_update(void)  // 项目函数，按本机滴答调度姿态采样、反馈检查和电机控制
{
    static uint32_t last_sample_ms;
    static bool motor_seen;  // CAN 总线上是否曾收到本俯仰电机的反馈
    const uint32_t sample_ms = HAL_GetTick();
    const uint32_t elapsed_ms = sample_ms - last_sample_ms;
    if (elapsed_ms < PITCH_PERIOD_MS) return;
    last_sample_ms = sample_ms;
    const bool imu_valid = gimbal_imu_sample(elapsed_ms);  // SD 关闭时也更新姿态，供调试器测量水平和方向

    // CAN 中断会整组更新编码器、帧计数和时间戳。
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint16_t encoder = pitch_angle_raw;
    const uint32_t feedback_ms = pitch_feedback_ms;
    const uint32_t feedback_count = pitch_feedback_count;
    __set_PRIMASK(primask);
    motor_seen = motor_seen || feedback_count != 0U;
    if (!motor_seen) return;

    RC_SBUS_Snapshot remote;
    RC_SBUS_CopyData(&remote);  // 项目函数，复制遥控通道、失控标志和接收时间
    const uint32_t now_ms = HAL_GetTick();
    const bool feedback_valid = imu_valid && elapsed_ms <= PITCH_FEEDBACK_MAX_MS &&
                                encoder < PITCH_ENCODER_COUNTS && now_ms - feedback_ms <= PITCH_FEEDBACK_MAX_MS;
    const bool sd_enabled = remote.valid && !remote.failsafe &&
                            now_ms - remote.last_frame_ms <= PITCH_SBUS_TIMEOUT_MS &&
                            remote.channels[5] > 1400U;
    const bool enabled = feedback_valid && sd_enabled;
    const float target_deg = enabled ? pitch_target_from_stick(remote.channels[PITCH_STICK_CHANNEL]) : 0.0f;
    pitch_target_deg = target_deg;
    send_pitch_voltage(pitch_voltage(encoder, elapsed_ms, enabled, target_deg));
}
