#ifndef __MISSION_SMOKE_H
#define __MISSION_SMOKE_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stddef.h>
#include <stdint.h>

/* 两位小数定点数拆分结果（避免无 %f 浮点 printf 依赖） */
typedef struct
{
    const char *sign;
    long        whole;
    long        frac;
} Mission_Fix2_t;

/* 公共串口诊断格式化与发送工具（供 mission.c 与冒烟测试共用） */
Mission_Fix2_t Mission_SplitFloat2(float val);
void Mission_UartSend(const char *buf, int len, size_t cap);

/* MPU6050 / I2C4 冒烟测试观测全局变量（供调试器 / pyOCD 读取） */
extern volatile uint8_t  g_imu_smoke_ok;
extern volatile uint8_t  g_imu_smoke_who_am_i;
extern volatile float    g_imu_smoke_yaw_deg;
extern volatile float    g_imu_smoke_gz_dps;
extern volatile uint32_t g_imu_smoke_i2c_err;

/* MPU6050 / I2C4 冒烟测试初始化与非阻塞推进接口 */
void Mission_ImuSmokeTest_Init(uint8_t enable_motor_test);
void Mission_ImuSmokeTest_Step(void);

/* 五路循迹传感器串口冒烟测试接口（USART3 实时打印，电机全程禁转） */
void Mission_TrackSmokeTest_Init(void);
void Mission_TrackSmokeTest_Step(void);

/* 双轮编码器串口冒烟测试接口（USART3 实时打印，电机全程禁转） */
void Mission_EncSmokeTest_Init(void);
void Mission_EncSmokeTest_Step(void);

/* 纯循迹单独工作模式接口（瞬时中路 S2 严格锁线 + 双轮速度闭环，不跑赛题状态机） */
void Mission_TrackOnlyDrive_Init(void);
void Mission_TrackOnlyDrive_Step(void);

#ifdef __cplusplus
}
#endif

#endif /* __MISSION_SMOKE_H */
