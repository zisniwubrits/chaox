#ifndef __MOTION_H
#define __MOTION_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

/* 底盘运动控制与双轮速度闭环模块初始化 */
void Motion_Init(uint8_t imu_online);
void Motion_SetImuOnline(uint8_t imu_online);
uint8_t Motion_IsImuOnline(void);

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
uint8_t Motion_WheelStalled(uint32_t now);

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
