#include "mpu6050.h"
#include "i2c.h"
#include <math.h>

/*
 * MPU6050 I2C4 驱动与 Z 轴陀螺仪航向积分实现。
 *
 * 读取失败时仅累加 i2c_errors 并返回错误码，不污染已有的 yaw_deg 与上一帧有效数据。
 */

#define MPU6050_BURST_LEN               14U
#define MPU6050_INIT_POWERUP_DELAY_MS   100U
#define MPU6050_WHO_AM_I_MAX_ATTEMPTS   5U
#define MPU6050_WHO_AM_I_RETRY_DELAY_MS 20U
#define MPU6050_I2C_TIMING_100KHZ       0xF0B22A39U /* 170 MHz PCLK1, 100 kHz Standard Mode */
#define MPU6050_I2C_DIGITAL_FILTER      4U
#define MPU6050_CONSEC_ERR_RECOVER_TH   2U

/* 内部状态 */
static MPU6050_Data_t  s_data             = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
static MPU6050_Stats_t s_stats            = {0U, 0U, 0U, 0U, 0U, 0U};
static float           s_gyro_z_bias_dps  = 0.0f;
static float           s_prev_gz_dps      = 0.0f;
static float           s_prev_valid_gz    = 0.0f;
static uint32_t        s_last_update_tick  = 0U;
static uint32_t        s_last_recover_tick = 0U;
static uint8_t         s_has_prev_sample   = 0U;
static uint8_t         s_has_valid_gz      = 0U;
static uint8_t         s_glitch_streak     = 0U;
static uint8_t         s_has_recovered     = 0U;
static uint8_t         s_consec_err        = 0U;

/* 轻量空循环约 10 us（170 MHz 主频，用于总线恢复位操作） */
static void MPU6050_DelayApprox10us(void)
{
    for (volatile uint32_t i = 0U; i < 450U; i++)
    {
        __NOP();
    }
}

/* 配置高抗干扰 I2C4 时序（100 kHz Standard Mode + 模拟滤波 + 数字滤波 4） */
static HAL_StatusTypeDef MPU6050_ApplyRobustI2c(void)
{
    HAL_StatusTypeDef status;

    hi2c4.Init.Timing = MPU6050_I2C_TIMING_100KHZ;
    status = HAL_I2C_Init(&hi2c4);
    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_I2CEx_ConfigAnalogFilter(&hi2c4, I2C_ANALOGFILTER_ENABLE);
    if (status != HAL_OK)
    {
        return status;
    }

    status = HAL_I2CEx_ConfigDigitalFilter(&hi2c4, MPU6050_I2C_DIGITAL_FILTER);
    return status;
}

/* 写单个寄存器 */
static HAL_StatusTypeDef MPU6050_WriteReg(uint8_t reg, uint8_t val)
{
    HAL_StatusTypeDef status = HAL_I2C_Mem_Write(&hi2c4,
                                                 MPU6050_I2C_ADDR,
                                                 reg,
                                                 I2C_MEMADD_SIZE_8BIT,
                                                 &val,
                                                 1U,
                                                 MPU6050_I2C_TIMEOUT_MS);
    if (status != HAL_OK)
    {
        s_stats.i2c_errors++;
    }
    return status;
}

/* 连续读取多个寄存器 */
static HAL_StatusTypeDef MPU6050_ReadRegs(uint8_t reg, uint8_t *buf, uint16_t len)
{
    HAL_StatusTypeDef status = HAL_I2C_Mem_Read(&hi2c4,
                                                MPU6050_I2C_ADDR,
                                                reg,
                                                I2C_MEMADD_SIZE_8BIT,
                                                buf,
                                                len,
                                                MPU6050_I2C_TIMEOUT_MS);
    if (status != HAL_OK)
    {
        s_stats.i2c_errors++;
    }
    return status;
}

/* 大端双字节拼装为有符号 16 位整数 */
static int16_t MPU6050_CombineInt16(uint8_t msb, uint8_t lsb)
{
    return (int16_t)(((uint16_t)msb << 8) | (uint16_t)lsb);
}

/* 将任意角度归一化到 [-180.0f, 180.0f) */
static float MPU6050_WrapAngle180(float angle_deg)
{
    if (angle_deg >= 180.0f || angle_deg < -180.0f)
    {
        int32_t turns = (int32_t)(angle_deg / 360.0f);
        angle_deg -= (float)turns * 360.0f;
        while (angle_deg >= 180.0f)
        {
            angle_deg -= 360.0f;
        }
        while (angle_deg < -180.0f)
        {
            angle_deg += 360.0f;
        }
    }
    return angle_deg;
}

/* 写入 MPU6050 工作寄存器配置（不动航向与零偏状态；任一寄存器写入失败即立刻返回，避免串行超时阻塞） */
static HAL_StatusTypeDef MPU6050_ConfigRegisters(void)
{
    HAL_StatusTypeDef status;

    /* 唤醒器件：PLL with X-axis gyro reference */
    status = MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x01U);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 配置低通滤波：DLPF ~44 Hz */
    status = MPU6050_WriteReg(MPU6050_REG_CONFIG, 0x03U);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 配置采样率：1 kHz / (1 + 9) = 100 Hz */
    status = MPU6050_WriteReg(MPU6050_REG_SMPLRT_DIV, 0x09U);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 配置陀螺仪量程：±500 °/s */
    status = MPU6050_WriteReg(MPU6050_REG_GYRO_CONFIG, 0x08U);
    if (status != HAL_OK)
    {
        return status;
    }

    /* 配置加速度量程：±2g */
    status = MPU6050_WriteReg(MPU6050_REG_ACCEL_CONFIG, 0x00U);
    return status;
}

/* I2C4 总线自恢复：9 个 SCL 脉冲 + STOP + 重建外设 + 掉电复位检测（保留零偏与航向） */
HAL_StatusTypeDef MPU6050_RecoverBus(void)
{
    GPIO_InitTypeDef gpio_init = {0};
    HAL_StatusTypeDef status;
    uint8_t pwr_mgmt_1 = 0U;

    s_stats.bus_recoveries++;

    /* 1. 释放 I2C4 外设 */
    (void)HAL_I2C_DeInit(&hi2c4);

    /* 2. 将 PC6 (SCL) / PC7 (SDA) 临时配置为开漏输出上拉 */
    __HAL_RCC_GPIOC_CLK_ENABLE();
    gpio_init.Pin   = GPIO_PIN_6 | GPIO_PIN_7;
    gpio_init.Mode  = GPIO_MODE_OUTPUT_OD;
    gpio_init.Pull  = GPIO_PULLUP;
    gpio_init.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOC, &gpio_init);

    /* 3. 先置高 SDA/SCL，输出 9 个 SCL 时钟脉冲，再发送标准 STOP 序列 */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
    MPU6050_DelayApprox10us();

    for (uint8_t i = 0U; i < 9U; i++)
    {
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
        MPU6050_DelayApprox10us();
        HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
        MPU6050_DelayApprox10us();
    }

    /* STOP：先拉低 SCL 再拉低 SDA，随后 SCL 高 -> SDA 高 */
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_RESET);
    MPU6050_DelayApprox10us();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_RESET);
    MPU6050_DelayApprox10us();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_6, GPIO_PIN_SET);
    MPU6050_DelayApprox10us();
    HAL_GPIO_WritePin(GPIOC, GPIO_PIN_7, GPIO_PIN_SET);
    MPU6050_DelayApprox10us();

    /* 4. 恢复 I2C4 硬件外设（HAL_I2C_Init 会经由 HAL_I2C_MspInit 恢复 PC6/PC7 为 AF8） */
    status = MPU6050_ApplyRobustI2c();
    if (status != HAL_OK)
    {
        return status;
    }

    /* 5. 检测芯片是否因瞬态压降掉电复位回到睡眠态，若是则重写配置寄存器（保留零偏与航向） */
    status = MPU6050_ReadRegs(MPU6050_REG_PWR_MGMT_1, &pwr_mgmt_1, 1U);
    if (status != HAL_OK)
    {
        return status;
    }

    if (pwr_mgmt_1 != 0x01U)
    {
        status = MPU6050_ConfigRegisters();
    }

    return status;
}

/* 突发读取 14 字节传感器数据并按给定 dt_s（或自动 tick 差）更新航向角 */
static HAL_StatusTypeDef MPU6050_UpdateInternal(uint8_t use_auto_dt, float explicit_dt_s,
                                               uint8_t hold_yaw)
{
    uint8_t raw[MPU6050_BURST_LEN];
    HAL_StatusTypeDef status = MPU6050_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, raw, MPU6050_BURST_LEN);
    if (status != HAL_OK)
    {
        if (s_consec_err < 0xFFU)
        {
            s_consec_err++;
        }
        if (s_consec_err >= MPU6050_CONSEC_ERR_RECOVER_TH)
        {
            uint32_t recover_now = HAL_GetTick();
            if (s_has_recovered == 0U ||
                (uint32_t)(recover_now - s_last_recover_tick) >= MPU6050_RECOVER_COOLDOWN_MS)
            {
                s_last_recover_tick = recover_now;
                s_has_recovered = 1U;
                if (MPU6050_RecoverBus() == HAL_OK)
                {
                    status = MPU6050_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, raw, MPU6050_BURST_LEN);
                }
            }
        }
        if (status != HAL_OK)
        {
            if (hold_yaw != 0U)
            {
                s_has_prev_sample = 0U;
                s_prev_gz_dps = 0.0f;
            }
            return status;
        }
    }

    s_consec_err = 0U;

    uint32_t now = HAL_GetTick();
    float dt_s = 0.0f;

    if (use_auto_dt != 0U)
    {
        if (s_has_prev_sample != 0U)
        {
            uint32_t dt_ms = (uint32_t)(now - s_last_update_tick);
            dt_s = (float)dt_ms * 0.001f;
        }
    }
    else
    {
        dt_s = explicit_dt_s;
    }

    if (dt_s < 0.0f)
    {
        dt_s = 0.0f;
    }
    else if (dt_s > MPU6050_MAX_DT_S)
    {
        dt_s = MPU6050_MAX_DT_S;
    }

    int16_t ax_raw   = MPU6050_CombineInt16(raw[0],  raw[1]);
    int16_t ay_raw   = MPU6050_CombineInt16(raw[2],  raw[3]);
    int16_t az_raw   = MPU6050_CombineInt16(raw[4],  raw[5]);
    int16_t temp_raw = MPU6050_CombineInt16(raw[6],  raw[7]);
    int16_t gx_raw   = MPU6050_CombineInt16(raw[8],  raw[9]);
    int16_t gy_raw   = MPU6050_CombineInt16(raw[10], raw[11]);
    int16_t gz_raw   = MPU6050_CombineInt16(raw[12], raw[13]);

    float gz_dps = ((float)gz_raw / MPU6050_GYRO_SENS_500DPS) - s_gyro_z_bias_dps;
    if (fabsf(gz_dps) > MPU6050_GZ_MAX_ABS_DPS)
    {
        /* 单帧硬毛刺：丢弃该采样并沿用上一有效角速度积分 */
        gz_dps = s_prev_valid_gz;
    }
    else if (s_has_valid_gz != 0U &&
             fabsf(gz_dps - s_prev_valid_gz) > MPU6050_GZ_MAX_STEP_DPS)
    {
        if (s_glitch_streak < MPU6050_GZ_GLITCH_MAX_STREAK)
        {
            s_glitch_streak++;
            gz_dps = s_prev_valid_gz;
        }
        else
        {
            /* 连续跳变达到上限，重新同步防永久锁死 */
            s_prev_valid_gz = gz_dps;
            s_glitch_streak = 0U;
        }
    }
    else
    {
        s_prev_valid_gz = gz_dps;
        s_has_valid_gz  = 1U;
        s_glitch_streak = 0U;
    }

    s_data.ax_g   = (float)ax_raw / MPU6050_ACCEL_SENS_2G;
    s_data.ay_g   = (float)ay_raw / MPU6050_ACCEL_SENS_2G;
    s_data.az_g   = (float)az_raw / MPU6050_ACCEL_SENS_2G;
    s_data.temp_c = ((float)temp_raw / 340.0f) + 36.53f;
    s_data.gx_dps = (float)gx_raw / MPU6050_GYRO_SENS_500DPS;
    s_data.gy_dps = (float)gy_raw / MPU6050_GYRO_SENS_500DPS;
    s_data.gz_dps = gz_dps;

    /* 小死区滤波，抑制静止零漂 */
    float gz_eff = gz_dps;
    if (gz_eff > -MPU6050_GZ_DEADBAND_DPS && gz_eff < MPU6050_GZ_DEADBAND_DPS)
    {
        gz_eff = 0.0f;
    }

    /* 停稳时舍弃整段积分，复位前一帧角速度，避免松刹时补积静止噪声。 */
    if (hold_yaw != 0U)
    {
        gz_eff          = 0.0f;
        s_prev_valid_gz = 0.0f;
        s_has_valid_gz  = 1U;
        s_glitch_streak = 0U;
    }
    else if (dt_s > 0.0f)
    {
        float delta_yaw = 0.5f * (s_prev_gz_dps + gz_eff) * dt_s;
        if (fabsf(delta_yaw) <= MPU6050_MAX_STEP_YAW_DEG)
        {
            s_data.yaw_deg += delta_yaw;
        }
        else
        {
            gz_eff = 0.0f;
        }
    }

    s_prev_gz_dps      = gz_eff;
    s_last_update_tick = now;
    s_has_prev_sample  = (hold_yaw == 0U);

    s_stats.read_ok++;
    s_stats.last_ok_tick = now;

    return HAL_OK;
}

/* 读取 WHO_AM_I (0x75) 寄存器，便于排查地址与兼容片 */
HAL_StatusTypeDef MPU6050_ReadWhoAmI(uint8_t *who_am_i)
{
    if (who_am_i == NULL)
    {
        return HAL_ERROR;
    }

    uint8_t id = 0U;
    HAL_StatusTypeDef status = MPU6050_ReadRegs(MPU6050_REG_WHO_AM_I, &id, 1U);
    if (status == HAL_OK)
    {
        s_stats.who_am_i = id;
        *who_am_i = id;
    }
    return status;
}

/* 初始化 MPU6050 器件并清零内部航向角、积分历史与统计状态 */
HAL_StatusTypeDef MPU6050_Init(void)
{
    s_data.ax_g   = 0.0f;
    s_data.ay_g   = 0.0f;
    s_data.az_g   = 0.0f;
    s_data.gx_dps = 0.0f;
    s_data.gy_dps = 0.0f;
    s_data.gz_dps = 0.0f;
    s_data.temp_c = 0.0f;
    s_data.yaw_deg = 0.0f;

    s_stats.read_ok        = 0U;
    s_stats.i2c_errors     = 0U;
    s_stats.bus_recoveries = 0U;
    s_stats.last_ok_tick   = 0U;
    s_stats.who_am_i       = 0U;
    s_stats.calibrated     = 0U;

    s_gyro_z_bias_dps   = 0.0f;
    s_prev_gz_dps       = 0.0f;
    s_prev_valid_gz     = 0.0f;
    s_last_update_tick  = 0U;
    s_last_recover_tick = 0U;
    s_has_prev_sample   = 0U;
    s_has_valid_gz      = 0U;
    s_glitch_streak     = 0U;
    s_has_recovered     = 0U;
    s_consec_err        = 0U;

    /* 等待 IMU 电源与内部上电复位稳定 */
    HAL_Delay(MPU6050_INIT_POWERUP_DELAY_MS);

    /* 切换 I2C4 至 100 kHz Standard Mode 并开启模拟/数字滤波 */
    HAL_StatusTypeDef status = MPU6050_ApplyRobustI2c();
    if (status != HAL_OK)
    {
        return status;
    }

    /* 1. 校验器件身份（冷上电时最多尝试 5 次，每次失败间隔 20 ms） */
    uint8_t who_am_i = 0U;
    uint8_t who_ok = 0U;
    status = HAL_ERROR;
    for (uint8_t attempt = 0U; attempt < MPU6050_WHO_AM_I_MAX_ATTEMPTS; attempt++)
    {
        status = MPU6050_ReadWhoAmI(&who_am_i);
        if (status == HAL_OK)
        {
            if (who_am_i == MPU6050_WHO_AM_I_68 ||
                who_am_i == MPU6050_WHO_AM_I_69 ||
                who_am_i == MPU6050_WHO_AM_I_70 ||
                who_am_i == MPU6050_WHO_AM_I_71 ||
                who_am_i == MPU6050_WHO_AM_I_98)
            {
                who_ok = 1U;
                break;
            }
            status = HAL_ERROR;
        }
        if (attempt == 0U)
        {
            /* 冷上电总线若被从机拉死，首次失败后立即触发一次总线恢复 */
            (void)MPU6050_RecoverBus();
        }
        if ((uint8_t)(attempt + 1U) < MPU6050_WHO_AM_I_MAX_ATTEMPTS)
        {
            HAL_Delay(MPU6050_WHO_AM_I_RETRY_DELAY_MS);
        }
    }
    if (who_ok == 0U)
    {
        return status;
    }

    /* 清除启动重试期间产生的临时通信错误计数 */
    s_stats.i2c_errors = 0U;

    /* 2. 配置器件工作寄存器（唤醒、DLPF、采样率、量程） */
    return MPU6050_ConfigRegisters();
}

/* 静止采集 Z 轴陀螺仪零偏（samples 或 interval_ms 为 0 时采用默认值） */
HAL_StatusTypeDef MPU6050_CalibrateGyroZ(uint16_t samples, uint16_t interval_ms)
{
    uint16_t n = (samples == 0U) ? MPU6050_CALIB_DEFAULT_SAMPLES : samples;
    uint16_t delay_ms = (interval_ms == 0U) ? MPU6050_CALIB_DEFAULT_INTERVAL_MS : interval_ms;
    int64_t sum = 0;

    for (uint16_t i = 0U; i < n; i++)
    {
        uint8_t buf[2];
        HAL_StatusTypeDef status = MPU6050_ReadRegs(MPU6050_REG_GYRO_ZOUT_H, buf, 2U);
        if (status != HAL_OK)
        {
            return status;
        }

        sum += (int64_t)MPU6050_CombineInt16(buf[0], buf[1]);

        if ((uint16_t)(i + 1U) < n)
        {
            HAL_Delay(delay_ms);
        }
    }

    s_gyro_z_bias_dps  = ((float)sum / (float)n) / MPU6050_GYRO_SENS_500DPS;
    s_stats.calibrated = 1U;
    s_prev_gz_dps      = 0.0f;
    s_prev_valid_gz    = 0.0f;
    s_has_prev_sample  = 0U;
    s_has_valid_gz     = 0U;
    s_glitch_streak    = 0U;

    return HAL_OK;
}

/* 手动设置 Z 轴陀螺仪零偏（°/s） */
void MPU6050_SetGyroZBias(float bias_dps)
{
    s_gyro_z_bias_dps  = bias_dps;
    s_stats.calibrated = 1U;
}

/* 获取当前 Z 轴陀螺仪零偏（°/s） */
float MPU6050_GetGyroZBias(void)
{
    return s_gyro_z_bias_dps;
}

/* 自动按 HAL_GetTick() 间隔读取数据并更新航向角 */
HAL_StatusTypeDef MPU6050_Update(void)
{
    return MPU6050_UpdateInternal(1U, 0.0f, 0U);
}

HAL_StatusTypeDef MPU6050_UpdateWithYawHold(uint8_t hold_yaw)
{
    return MPU6050_UpdateInternal(1U, 0.0f, hold_yaw);
}

/* 按显式固定时间步长 dt_s（s）读取数据并更新航向角 */
HAL_StatusTypeDef MPU6050_UpdateDt(float dt_s)
{
    return MPU6050_UpdateInternal(0U, dt_s, 0U);
}

/* 重置当前航向角与积分历史 */
void MPU6050_ResetYaw(float yaw_deg)
{
    s_data.yaw_deg    = yaw_deg;
    s_prev_gz_dps     = 0.0f;
    s_prev_valid_gz   = 0.0f;
    s_has_prev_sample = 0U;
    s_has_valid_gz    = 0U;
    s_glitch_streak   = 0U;
}

/* 获取连续展开航向角（°） */
float MPU6050_GetYaw(void)
{
    return s_data.yaw_deg;
}

/* 获取归一化到 [-180.0f, 180.0f) 的航向角（°） */
float MPU6050_GetYawWrapped(void)
{
    return MPU6050_WrapAngle180(s_data.yaw_deg);
}

/* 计算目标角到当前角的最短有符号角差，范围 [-180.0f, 180.0f) */
float MPU6050_AngleDiff(float target_deg, float current_deg)
{
    return MPU6050_WrapAngle180(target_deg - current_deg);
}

/* 拷贝最近一次有效的传感器物理量与航向角 */
void MPU6050_GetData(MPU6050_Data_t *out_data)
{
    if (out_data == NULL)
    {
        return;
    }
    *out_data = s_data;
}

/* 拷贝通信与校准统计信息 */
void MPU6050_GetStats(MPU6050_Stats_t *out_stats)
{
    if (out_stats == NULL)
    {
        return;
    }
    *out_stats = s_stats;
}

/* 判断 MPU6050 在最近 timeout_ms 内是否有成功读取记录 */
uint8_t MPU6050_IsOnline(uint32_t timeout_ms)
{
    if (s_stats.read_ok == 0U)
    {
        return 0U;
    }

    uint32_t elapsed = (uint32_t)(HAL_GetTick() - s_stats.last_ok_tick);
    return (elapsed <= timeout_ms) ? 1U : 0U;
}
