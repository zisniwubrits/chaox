#ifndef __MPU6050_H
#define __MPU6050_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

/*
 * MPU6050 六轴惯性测量单元驱动（基于 STM32G474 I2C4 / hi2c4）。
 *
 * 硬件引脚（见 Core/Src/i2c.c）：
 *   PC6 -> I2C4_SCL
 *   PC7 -> I2C4_SDA
 *
 * 默认器件配置：
 *   - 兼容器件 WHO_AM_I：0x68/0x69/0x70(MPU6500)/0x71/0x98
 *   - 7 位 I2C 地址：0x68（AD0 接地；HAL 8 位地址为 0x68 << 1）
 *   - 时钟源：PLL with X-axis gyro reference（PWR_MGMT_1 = 0x01）
 *   - DLPF：~44 Hz（CONFIG = 0x03，滤除电机震动）
 *   - 采样率：100 Hz（SMPLRT_DIV = 0x09，匹配 10 ms 控制节拍）
 *   - 陀螺仪量程：±500 °/s（GYRO_CONFIG = 0x08，65.5 LSB/(°/s)）
 *   - 加速度量程：±2g（ACCEL_CONFIG = 0x00，16384 LSB/g）
 */

/* 可覆写配置宏 */
#ifndef MPU6050_I2C_ADDR
#define MPU6050_I2C_ADDR                (0x68U << 1) /* HAL 8 位设备地址（默认 7 位 0x68） */
#endif

#ifndef MPU6050_I2C_TIMEOUT_MS
#define MPU6050_I2C_TIMEOUT_MS          3U           /* 单次 I2C 传输超时（ms，100 kHz 下读 14B 约 1.5 ms，留余量并快速失败返回） */
#endif

#ifndef MPU6050_RECOVER_COOLDOWN_MS
#define MPU6050_RECOVER_COOLDOWN_MS     100U         /* 运行期 I2C 总线自恢复最小冷却间隔（ms），防止连续虚接拖死主循环 */
#endif

#ifndef MPU6050_GZ_DEADBAND_DPS
#define MPU6050_GZ_DEADBAND_DPS         0.15f        /* Z 轴陀螺仪积分死区（°/s） */
#endif

#ifndef MPU6050_GZ_MAX_DPS
#define MPU6050_GZ_MAX_DPS              320.0f       /* 去零偏后超出该幅值的 Z 轴角速度视为无效帧 */
#endif

#ifndef MPU6050_GZ_MAX_ABS_DPS
#define MPU6050_GZ_MAX_ABS_DPS          260.0f       /* 单帧物理绝对值上限（°/s），超出视为硬毛刺 */
#endif

#ifndef MPU6050_GZ_MAX_STEP_DPS
#define MPU6050_GZ_MAX_STEP_DPS         140.0f       /* 单帧 10 ms 跳变上限（°/s），超出视为跳变毛刺 */
#endif

#ifndef MPU6050_GZ_GLITCH_MAX_STREAK
#define MPU6050_GZ_GLITCH_MAX_STREAK    5U           /* 连续跳变拒帧上限，防永久锁死 */
#endif

#ifndef MPU6050_MAX_DT_S
#define MPU6050_MAX_DT_S                0.03f        /* 航向积分单步最大 dt 限幅（s），防 I2C 卡顿恢复放大异常角速度 */
#endif

#ifndef MPU6050_MAX_STEP_YAW_DEG
#define MPU6050_MAX_STEP_YAW_DEG        4.5f         /* 单帧航向积分增量硬限幅（°），正常 10 ms 最高约 1.8° */
#endif

#ifndef MPU6050_CALIB_DEFAULT_SAMPLES
#define MPU6050_CALIB_DEFAULT_SAMPLES   200U         /* 零偏校准默认采样次数 */
#endif

#ifndef MPU6050_CALIB_DEFAULT_INTERVAL_MS
#define MPU6050_CALIB_DEFAULT_INTERVAL_MS 5U         /* 零偏校准默认采样间隔（ms） */
#endif

/* 常用寄存器地址 */
#define MPU6050_REG_SMPLRT_DIV          0x19U
#define MPU6050_REG_CONFIG              0x1AU
#define MPU6050_REG_GYRO_CONFIG         0x1BU
#define MPU6050_REG_ACCEL_CONFIG        0x1CU
#define MPU6050_REG_ACCEL_XOUT_H        0x3BU
#define MPU6050_REG_GYRO_ZOUT_H         0x47U
#define MPU6050_REG_PWR_MGMT_1          0x6BU
#define MPU6050_REG_WHO_AM_I            0x75U

/* 默认接受的 WHO_AM_I 值（兼容 0x68/0x69/0x70(MPU6500)/0x71/0x98） */
#define MPU6050_WHO_AM_I_68             0x68U
#define MPU6050_WHO_AM_I_69             0x69U
#define MPU6050_WHO_AM_I_70             0x70U        /* MPU6500 */
#define MPU6050_WHO_AM_I_71             0x71U        /* MPU9250 */
#define MPU6050_WHO_AM_I_98             0x98U        /* 常见兼容片 */

/* 量程灵敏度常量 */
#define MPU6050_ACCEL_SENS_2G           16384.0f     /* LSB/g（±2g） */
#define MPU6050_GYRO_SENS_500DPS        65.5f        /* LSB/(°/s)（±500 °/s） */

/* 传感器物理量与航向角数据 */
typedef struct
{
    float ax_g;     /* X 轴加速度（g） */
    float ay_g;     /* Y 轴加速度（g） */
    float az_g;     /* Z 轴加速度（g） */
    float gx_dps;   /* X 轴角速度（°/s） */
    float gy_dps;   /* Y 轴角速度（°/s） */
    float gz_dps;   /* Z 轴角速度（去零偏，°/s） */
    float temp_c;   /* 片内温度（°C） */
    float yaw_deg;  /* 连续展开航向角（°，逆时针为正，取决于器件安装方向） */
} MPU6050_Data_t;

/* 驱动通信与校准统计状态 */
typedef struct
{
    uint32_t read_ok;        /* 累计成功读取帧数 */
    uint32_t i2c_errors;     /* 累计 I2C 读写错误次数 */
    uint32_t bus_recoveries; /* 累计 I2C 总线自恢复次数 */
    uint32_t last_ok_tick;   /* 最近一次读取成功时的 HAL_GetTick() */
    uint8_t  who_am_i;       /* 最近一次读到的 WHO_AM_I 寄存器值 */
    uint8_t  calibrated;     /* 1 = 已完成 Z 轴零偏校准或手动设置零偏 */
} MPU6050_Stats_t;

HAL_StatusTypeDef MPU6050_ReadWhoAmI(uint8_t *who_am_i);
HAL_StatusTypeDef MPU6050_Init(void);
HAL_StatusTypeDef MPU6050_RecoverBus(void);

HAL_StatusTypeDef MPU6050_CalibrateGyroZ(uint16_t samples, uint16_t interval_ms);
void MPU6050_SetGyroZBias(float bias_dps);
float MPU6050_GetGyroZBias(void);

HAL_StatusTypeDef MPU6050_Update(void);
/* hold_yaw 非零时仍采样并维护在线状态，仅暂停航向积分。 */
HAL_StatusTypeDef MPU6050_UpdateWithYawHold(uint8_t hold_yaw);
HAL_StatusTypeDef MPU6050_UpdateDt(float dt_s);

void MPU6050_ResetYaw(float yaw_deg);
float MPU6050_GetYaw(void);
float MPU6050_GetYawWrapped(void);
float MPU6050_AngleDiff(float target_deg, float current_deg);

void MPU6050_GetData(MPU6050_Data_t *out_data);
void MPU6050_GetStats(MPU6050_Stats_t *out_stats);
uint8_t MPU6050_IsOnline(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __MPU6050_H */
