/**
 * @file gimbal_imu.c
 * @brief 轮询 BMI088 并用加速度计和陀螺仪估计对地俯仰角。
 * @board 云台板
 * @vehicle_function 为俯仰闭环提供角度和角速度反馈。
 * @inputs BMI088 三轴加速度、三轴角速度和实际采样间隔。
 * @outputs 对地俯仰角、俯仰角速度和有效标志。
 * @dependencies spi.h、STM32F4 HAL、C 数学库。
 * @note 板子随俯仰轴一起转动，按板载 X 轴对应机械俯仰轴换算。
 */
#include "gimbal_imu.h"

#include <math.h>
#include <string.h>
#include "spi.h"

#define BMI088_ACCEL_CS GPIOA, GPIO_PIN_4  // PA4 为加速度计片选，低电平有效
#define BMI088_GYRO_CS  GPIOB, GPIO_PIN_0  // PB0 为陀螺仪片选，低电平有效
#define BMI088_SPI_TIMEOUT_MS 2U  // 每次 SPI 事务的最长等待时间，单位 ms
#define BMI088_XYZ_BYTES 6U  // 三轴，每轴低字节和高字节各一字节
#define BMI088_ACCEL_1G_COUNTS (32768.0f / 3.0f)  // 加速度计量程 ±3 g
#define BMI088_GYRO_DPS_PER_COUNT (2000.0f / 32768.0f)  // 陀螺仪量程 ±2000 °/s
#define IMU_CALIBRATION_SAMPLES 200U  // 5 ms 轮询时需要约 1 秒静止样本
#define IMU_MAX_SAMPLE_GAP_MS 25U  // 采样超过此间隔时，重新用重力方向初始化姿态
#define IMU_ACCEL_CORRECTION_S 0.5f  // 加速度计校正重力方向的时间常数
#define DEG_PER_RAD 57.2957795f  // 每弧度对应的角度数

volatile uint8_t gimbal_imu_accel_id;
volatile uint8_t gimbal_imu_gyro_id;
volatile bool gimbal_imu_configured;
volatile bool gimbal_imu_ready;
volatile float gimbal_imu_pitch_deg;
volatile float gimbal_imu_pitch_rate_dps;

static uint16_t calibration_samples;  // 已累计的静止样本数
static float gyro_bias[3];  // 静止时三轴陀螺仪读数的平均值，单位 °/s
static float gravity_up[3];  // 世界向上方向在 IMU 坐标系中的单位向量

static bool imu_transfer(GPIO_TypeDef *port, uint16_t pin, uint8_t *tx, uint8_t *rx, uint16_t size)  // 项目函数，用指定片选完成一次 SPI 收发
{
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_RESET);  // HAL 库，拉低片选
    const HAL_StatusTypeDef status = HAL_SPI_TransmitReceive(&hspi1, tx, rx, size, BMI088_SPI_TIMEOUT_MS);
    HAL_GPIO_WritePin(port, pin, GPIO_PIN_SET);  // HAL 库，事务结束后释放片选
    return status == HAL_OK;
}

static bool imu_read(GPIO_TypeDef *port, uint16_t pin, uint8_t address, uint8_t *data, uint16_t size)  // 项目函数，读取单个寄存器或连续六字节的三轴数据
{
    uint8_t tx[BMI088_XYZ_BYTES + 2U] = {address | 0x80U};  // 地址最高位为 1 表示读寄存器
    uint8_t rx[BMI088_XYZ_BYTES + 2U];
    const uint16_t skip = port == GPIOA ? 2U : 1U;  // 跳过地址，加速度计还需跳过一个空字节
    if (!imu_transfer(port, pin, tx, rx, size + skip)) return false;
    memcpy(data, &rx[skip], size);
    return true;
}

static bool imu_set_register(GPIO_TypeDef *port, uint16_t pin, uint8_t address, uint8_t value)  // 项目函数，写入并读回 BMI088 寄存器
{
    uint8_t tx[2] = {address, value};
    uint8_t rx[2];
    if (!imu_transfer(port, pin, tx, rx, sizeof(tx))) return false;
    HAL_Delay(2U);  // 等待寄存器写入，再读回确认
    const uint8_t mask = (port == GPIOB && address == 0x10U) ? 0x7FU : 0xFFU;  // GYRO_BANDWIDTH 的 bit7 恒为 1
    return imu_read(port, pin, address, rx, 1U) && (rx[0] & mask) == value;
}

void gimbal_imu_start(void)  // 项目函数，探测两路芯片 ID 并设置量程和采样率
{
    uint8_t chip_id;
    HAL_Delay(20U);  // 等待板载传感器上电
    // 加速度计在第一次片选上升沿进入 SPI，下一次读取才能取得 ID。
    if (!imu_read(BMI088_ACCEL_CS, 0x00U, &chip_id, 1U) ||
        !imu_read(BMI088_ACCEL_CS, 0x00U, &chip_id, 1U)) return;
    gimbal_imu_accel_id = chip_id;
    if (!imu_read(BMI088_GYRO_CS, 0x00U, &chip_id, 1U)) return;
    gimbal_imu_gyro_id = chip_id;
    if (gimbal_imu_accel_id != 0x1EU || gimbal_imu_gyro_id != 0x0FU) return;

    gimbal_imu_configured =
        imu_set_register(BMI088_ACCEL_CS, 0x7CU, 0x00U) &&  // 加速度计退出休眠
        imu_set_register(BMI088_ACCEL_CS, 0x7DU, 0x04U) &&  // 开启加速度采样
        imu_set_register(BMI088_ACCEL_CS, 0x41U, 0x00U) &&  // 加速度计量程 ±3 g
        imu_set_register(BMI088_ACCEL_CS, 0x40U, 0xA9U) &&  // 200 Hz 和普通滤波
        imu_set_register(BMI088_GYRO_CS, 0x11U, 0x00U) &&   // 陀螺仪进入正常模式
        imu_set_register(BMI088_GYRO_CS, 0x0FU, 0x00U) &&   // 陀螺仪量程 ±2000 °/s
        imu_set_register(BMI088_GYRO_CS, 0x10U, 0x04U);     // 200 Hz 和 23 Hz 带宽
}

static int16_t read_i16(const uint8_t *bytes)  // 项目函数，把低字节在前的读数组合成有符号数
{
    return (int16_t)(((uint16_t)bytes[1] << 8) | bytes[0]);
}

static bool imu_calibrate_gyro(const float gyro[3], bool stationary)  // 项目函数，累计静止样本估计陀螺仪零偏
{
    if (calibration_samples >= IMU_CALIBRATION_SAMPLES) return true;
    if (!stationary)
    {
        calibration_samples = 0U;
        memset(gyro_bias, 0, sizeof(gyro_bias));
        return false;
    }
    ++calibration_samples;
    for (unsigned axis = 0; axis < 3U; ++axis)
        gyro_bias[axis] += (gyro[axis] - gyro_bias[axis]) / (float)calibration_samples;
    return calibration_samples == IMU_CALIBRATION_SAMPLES;
}

bool gimbal_imu_sample(uint32_t elapsed_ms)  // 项目函数，更新对地俯仰角并返回本次姿态是否有效
{
    const bool was_ready = gimbal_imu_ready;
    gimbal_imu_ready = false;
    if (!gimbal_imu_configured) return false;

    uint8_t accel_rx[BMI088_XYZ_BYTES];
    uint8_t gyro_rx[BMI088_XYZ_BYTES];
    if (!imu_read(BMI088_ACCEL_CS, 0x12U, accel_rx, sizeof(accel_rx)) ||
        !imu_read(BMI088_GYRO_CS, 0x02U, gyro_rx, sizeof(gyro_rx))) return false;

    float accel[3];
    float gyro[3];
    float accel_sq = 0.0f;
    float gyro_sq = 0.0f;
    for (unsigned axis = 0; axis < 3U; ++axis)
    {
        accel[axis] = read_i16(&accel_rx[2U * axis]) / BMI088_ACCEL_1G_COUNTS;
        gyro[axis] = read_i16(&gyro_rx[2U * axis]) * BMI088_GYRO_DPS_PER_COUNT;
        accel_sq += accel[axis] * accel[axis];
        gyro_sq += gyro[axis] * gyro[axis];
    }
    const bool near_gravity = accel_sq >= 0.85f * 0.85f && accel_sq <= 1.15f * 1.15f;  // 合加速度接近 1 g 时才用来修正重力方向
    if (!imu_calibrate_gyro(gyro, near_gravity && gyro_sq <= 3.0f * 3.0f &&
                                elapsed_ms <= IMU_MAX_SAMPLE_GAP_MS)) return false;
    for (unsigned axis = 0; axis < 3U; ++axis) gyro[axis] -= gyro_bias[axis];

    if (!was_ready || elapsed_ms > IMU_MAX_SAMPLE_GAP_MS)
    {
        if (!near_gravity) return false;  // 初次有效采样或恢复采样时，用静态加速度建立重力参考
        memcpy(gravity_up, accel, sizeof(gravity_up));
    }
    else
    {
        const float dt = (float)elapsed_ms * 0.001f;
        const float angle_step = dt / DEG_PER_RAD;
        // 把世界向上向量更新到旋转后的板载坐标系，变化方向为 −ω × up。
        const float x = gravity_up[0], y = gravity_up[1], z = gravity_up[2];
        gravity_up[0] += (y * gyro[2] - z * gyro[1]) * angle_step;
        gravity_up[1] += (z * gyro[0] - x * gyro[2]) * angle_step;
        gravity_up[2] += (x * gyro[1] - y * gyro[0]) * angle_step;
        if (near_gravity)
        {
            const float magnitude = sqrtf(accel_sq);
            const float weight = dt / (IMU_ACCEL_CORRECTION_S + dt);  // 互补滤波，逐步用加速度修正陀螺仪积分漂移
            for (unsigned axis = 0; axis < 3U; ++axis)
                gravity_up[axis] += weight * (accel[axis] / magnitude - gravity_up[axis]);
        }
    }
    const float magnitude = sqrtf(gravity_up[0] * gravity_up[0] +
                                  gravity_up[1] * gravity_up[1] + gravity_up[2] * gravity_up[2]);
    for (unsigned axis = 0; axis < 3U; ++axis) gravity_up[axis] /= magnitude;

    // 按安装方向将板载 (X, Y, Z) 换到云台坐标 (−Y, X, Z)。
    const float xz = sqrtf(gravity_up[0] * gravity_up[0] + gravity_up[2] * gravity_up[2]);
    if (xz < 0.10f) return false;  // 接近俯仰 ±90° 时，欧拉角速度换算失去可靠参考
    gimbal_imu_pitch_deg = atan2f(gravity_up[1], xz) * DEG_PER_RAD;  // 将板载 Y 方向的重力分量换算为物理俯仰角
    gimbal_imu_pitch_rate_dps = (gyro[0] * gravity_up[2] - gyro[2] * gravity_up[0]) / xz;  // 取板载 X 轴角速度并补偿侧倾
    gimbal_imu_ready = true;
    return true;
}
