/**
 * @file gimbal_friction_wheels.c
 * @brief 用本机 SBUS 的 SD 开关直接控制 TIM1 的两路电调输出。
 * @board 云台板
 * @vehicle_function 根据遥控开关状态启动或停止左右摩擦轮。
 * @inputs SBUS 通道和接收状态、HAL 毫秒计数、两路电调的脉宽参数。
 * @outputs PE9 的 TIM1_CH1 和 PE11 的 TIM1_CH2，均输出 50 Hz 正脉冲。
 * @dependencies gimbal_friction_wheels.h、gimbal_sbus_receiver.h、tim.h、STM32F4 HAL。
 * @note 收到有效遥控帧后直接按 SD 位置更新电调脉宽。
 */
#include "gimbal_friction_wheels.h"

#include <stdbool.h>
#include "gimbal_sbus_receiver.h"
#include "tim.h"

#define SD_CHANNEL_INDEX      5U  // SBUS 数组从 0 开始，索引 5 对应 SD 总使能
#define SD_ENABLE_THRESHOLD   1400U  // SD 高于此阈值时进入使能档
#define SBUS_TIMEOUT_MS       100U  // 最近一帧超过此时限时停止两轮，单位 ms

#define ESC_PULSE_IN_RANGE(pulse_us) \
    ((pulse_us) >= FRICTION_ESC_MIN_US && (pulse_us) <= FRICTION_ESC_MAX_US)

// 三个脉宽须全部落在电调范围内，或全部设为 0 以禁用脉冲。
_Static_assert((FRICTION_STOP_US == 0U && FRICTION_LEFT_RUN_US == 0U && FRICTION_RIGHT_RUN_US == 0U) ||
               (ESC_PULSE_IN_RANGE(FRICTION_STOP_US) &&
                ESC_PULSE_IN_RANGE(FRICTION_LEFT_RUN_US) &&
                ESC_PULSE_IN_RANGE(FRICTION_RIGHT_RUN_US)),
               "ESC pulse widths must all be in the configured range or all be zero");

static uint32_t last_check_ms;  // 上次读取遥控快照的本机毫秒计数

static void set_wheel_pulses(uint32_t left_us, uint32_t right_us)  // 项目函数，分别设置左右轮的电调脉宽
{
    // TIM1 每个计数为 1 µs，预装载的比较值在定时器更新时生效。
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, left_us);  // HAL 宏，写入左轮 PE9 的比较值
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_2, right_us);  // HAL 宏，写入右轮 PE11 的比较值
}

void gimbal_friction_wheels_start(void)  // 项目函数，在 TIM1 初始化后开启双路 PWM
{
    const uint32_t period_us = htim1.Init.Period + 1U;  // 从 0 计到 ARR，一个周期包含 ARR + 1 个计数
    if (FRICTION_STOP_US >= period_us || FRICTION_LEFT_RUN_US >= period_us ||
        FRICTION_RIGHT_RUN_US >= period_us)
    {
        Error_Handler();
        return;
    }
    // CubeMX 将两路 Pulse 初始化为 0，开启第二路之前第一路也保持低电平。
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1) != HAL_OK)  // HAL 库，开启左轮 PWM
    {
        Error_Handler();
        return;
    }
    if (HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_2) != HAL_OK)  // HAL 库，开启右轮 PWM
    {
        HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);  // HAL 库，右路启动失败时关闭已开启的左路
        Error_Handler();
        return;
    }
    set_wheel_pulses(FRICTION_STOP_US, FRICTION_STOP_US);
    htim1.Instance->EGR = TIM_EGR_UG;  // 触发更新，让两路从同一完整的停车脉冲开始
}

void gimbal_friction_wheels_update(void)  // 项目函数，在主循环中检查遥控并更新双轮脉宽
{
    if (FRICTION_STOP_US == 0U || HAL_GetTick() == last_check_ms) return;  // 禁用脉冲时跳过检查，其余情况每毫秒最多检查一次
    RC_SBUS_Snapshot remote;
    RC_SBUS_CopyData(&remote);  // 项目函数，复制已解码的通道、状态和接收时间
    // 在复制后读时钟，避免中断刚好在滴答切换时写入比 now_ms 新的接收时间。
    const uint32_t now_ms = HAL_GetTick();
    last_check_ms = now_ms;

    const bool enabled = remote.valid && !remote.failsafe &&  // 遥控有效且 SD 拨上才允许摩擦轮运行
                         (uint32_t)(now_ms - remote.last_frame_ms) <= SBUS_TIMEOUT_MS &&
                         remote.channels[SD_CHANNEL_INDEX] > SD_ENABLE_THRESHOLD;
    set_wheel_pulses(enabled ? FRICTION_LEFT_RUN_US : FRICTION_STOP_US,
                     enabled ? FRICTION_RIGHT_RUN_US : FRICTION_STOP_US);
}
