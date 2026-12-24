#ifndef __MOTION_H
#define __MOTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 当前底盘运动模式（供串口日志与只读调试观测） */
typedef enum
{
    MOTION_MODE_STOP = 0,     /* 停车 */
    MOTION_MODE_STRAIGHT,     /* 直行循迹 */
    MOTION_MODE_CURVE,        /* 弯道循迹（R30/R50 圆弧等） */
    MOTION_MODE_HEADING,      /* 陀螺仪航向保持直行（空白区/对齐/虚线白段） */
    MOTION_MODE_TURN,         /* 陀螺仪原地定角转向 */
    MOTION_MODE_PIVOT,        /* 单轮圆心绕弯/交界汇入 */
    MOTION_MODE_RECOVER       /* 丢线/脱中找线恢复 */
} Motion_Mode_t;

/* 底盘运动控制与双轮速度闭环模块初始化 */
void Motion_Init(uint8_t imu_online);
void Motion_SetImuOnline(uint8_t imu_online);
uint8_t Motion_IsImuOnline(void);

/* 当前运动模式记录与只读查询 */
void Motion_SetMode(Motion_Mode_t mode);
Motion_Mode_t Motion_GetMode(void);
const char *Motion_GetModeName(void);

/* 统一符号约定下的 IMU 航向角与角速度读取 */
float Motion_GetYaw(void);
float Motion_GetYawWrapped(void);
float Motion_GetGyroZ(void);

/* 速度环 / 停机 / 转向 / 弯道与在线记忆状态复位 */
void Motion_ResetSpeedPid(void);
void Motion_StopAll(void);
void Motion_ResetTurn(uint32_t now);
void Motion_ResetCurveLost(void);
void Motion_UpdateOnlineMemory(void);

/* 双轮目标速度设置与 10 ms 周期速度闭环执行器 */
void Motion_SetTargetSpeed(float left_cms, float right_cms);
void Motion_RunSpeedLoop10ms(void);

/* 循迹与定航向运动原语 */
void Motion_FollowSolidSpeed(uint8_t track_updated, float base_cms);
void Motion_DriveHeadingSpeed(float target_yaw, float base_cms);
void Motion_FollowSolidWithFallbackSpeed(float fallback_yaw,
                                         uint8_t track_updated,
                                         float base_cms);
void Motion_FollowDashed(float target_yaw, uint8_t track_updated);
void Motion_FollowCurve(uint8_t track_updated,
                        int8_t expected_dir,
                        uint32_t state_elapsed,
                        float base_cms);

/* IMU 闭环原地转向原语 */
uint8_t Motion_TurnToHeadingCore(float target_yaw, int16_t max_pwm, uint32_t now);
uint8_t Motion_TurnToHeading(float target_yaw, uint32_t now);
uint8_t Motion_TurnToHeadingWithLineCatch(float target_yaw,
                                          float early_yaw_deg,
                                          uint8_t track_tick,
                                          uint32_t now,
                                          uint8_t *line_hit_cnt);

#ifdef __cplusplus
}
#endif

#endif /* __MOTION_H */
