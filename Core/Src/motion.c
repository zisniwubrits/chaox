#include "motion.h"
#include "mission_config.h"
#include "motor.h"
#include "encoder.h"
#include "track.h"
#include "mpu6050.h"
#include <stddef.h>

/* ======================== 模块内部状态 ======================== */

static uint8_t  s_imu_online        = 0U;

/* 双轮独立速度闭环 PI 控制状态（10 ms 周期） */
static uint8_t  s_speed_ctrl_active = 0U;
static float    s_target_l_cms      = 0.0f;
static float    s_target_r_cms      = 0.0f;
static float    s_spd_int_l         = 0.0f;
static float    s_spd_int_r         = 0.0f;

/* 原地闭环转向内部状态 */
static uint32_t s_turn_start_tick   = 0U;
static uint32_t s_turn_settle_tick  = 0U;
static uint8_t  s_turn_settling     = 0U;

/* 弯道丢线计时状态 */
static uint32_t s_curve_lost_tick   = 0U;

/* ======================== 内部工具函数 ======================== */

static float Motion_Fabs(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float Motion_ClampF(float val, float lo, float hi)
{
    if (val < lo)
    {
        return lo;
    }
    if (val > hi)
    {
        return hi;
    }
    return val;
}

static int16_t Motion_ClampI16(int32_t val, int16_t lo, int16_t hi)
{
    if (val < (int32_t)lo)
    {
        return lo;
    }
    if (val > (int32_t)hi)
    {
        return hi;
    }
    return (int16_t)val;
}

/* ======================== 初始化与状态接口 ======================== */

void Motion_Init(uint8_t imu_online)
{
    s_imu_online = (imu_online != 0U) ? 1U : 0U;
    Motion_StopAll();
    Motion_ResetCurveLost();
    Motion_ResetTurn(HAL_GetTick());
}

void Motion_SetImuOnline(uint8_t imu_online)
{
    s_imu_online = (imu_online != 0U) ? 1U : 0U;
}

uint8_t Motion_IsImuOnline(void)
{
    return s_imu_online;
}

/* 读取统一符号约定下的连续展开航向角（deg） */
float Motion_GetYaw(void)
{
    return MPU6050_GetYaw() * MISSION_YAW_SIGN;
}

/* 读取统一符号约定下的归一化航向角 [-180, 180)（deg） */
float Motion_GetYawWrapped(void)
{
    return MPU6050_AngleDiff(Motion_GetYaw(), 0.0f);
}

/* 读取统一符号约定下的 Z 轴实时角速度（°/s，逆时针左转为正、顺时针右转为负） */
float Motion_GetGyroZ(void)
{
    MPU6050_Data_t d;
    MPU6050_GetData(&d);
    return d.gz_dps * MISSION_YAW_SIGN;
}

void Motion_ResetSpeedPid(void)
{
    s_spd_int_l = 0.0f;
    s_spd_int_r = 0.0f;
}

void Motion_StopAll(void)
{
    Motor_Stop();
    s_speed_ctrl_active = 0U;
    s_target_l_cms      = 0.0f;
    s_target_r_cms      = 0.0f;
    s_spd_int_l         = 0.0f;
    s_spd_int_r         = 0.0f;
}

void Motion_ResetTurn(uint32_t now)
{
    s_turn_start_tick  = now;
    s_turn_settle_tick = now;
    s_turn_settling    = 0U;
}

void Motion_ResetCurveLost(void)
{
    s_curve_lost_tick = 0U;
}

void Motion_SetTargetSpeed(float left_cms, float right_cms)
{
    if (Motion_Fabs(left_cms) < 0.5f && Motion_Fabs(right_cms) < 0.5f)
    {
        Motion_StopAll();
        return;
    }

    s_target_l_cms      = left_cms;
    s_target_r_cms      = right_cms;
    s_speed_ctrl_active = 1U;
}

/* ======================== 非阻塞运动原语（双轮速度闭环 + IMU） ======================== */

/* 0. 双轮独立速度闭环 PI 执行器（每 10 ms 在 Encoder_Update() 与状态机之后运行） */
void Motion_RunSpeedLoop10ms(void)
{
    if (s_speed_ctrl_active == 0U)
    {
        return;
    }

    /* 左轮速度环：前馈 + PI */
    if (Motion_Fabs(s_target_l_cms) < 0.5f)
    {
        s_spd_int_l = 0.0f;
        LeftMotor(0);
    }
    else
    {
        float actual_l = Encoder_GetLeftSpeedCms();
        float err_l    = s_target_l_cms - actual_l;
        float ff_l     = (s_target_l_cms > 0.0f)
                         ? (MISSION_SPD_FF_BASE + (MISSION_SPD_FF_K * s_target_l_cms))
                         : (-MISSION_SPD_FF_BASE + (MISSION_SPD_FF_K * s_target_l_cms));
        float out_l;

        s_spd_int_l = Motion_ClampF(s_spd_int_l + (err_l * MISSION_SPD_KI),
                                    -MISSION_SPD_INT_LIMIT,
                                    MISSION_SPD_INT_LIMIT);
        out_l = ff_l + (MISSION_SPD_KP * err_l) + s_spd_int_l;

        if (out_l >= 0.0f)
        {
            LeftMotor(Motion_ClampI16((int32_t)(out_l + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
        else
        {
            LeftMotor_Back(Motion_ClampI16((int32_t)(-out_l + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
    }

    /* 右轮速度环：前馈 + PI */
    if (Motion_Fabs(s_target_r_cms) < 0.5f)
    {
        s_spd_int_r = 0.0f;
        RightMotor(0);
    }
    else
    {
        float actual_r = Encoder_GetRightSpeedCms();
        float err_r    = s_target_r_cms - actual_r;
        float ff_r     = (s_target_r_cms > 0.0f)
                         ? (MISSION_SPD_FF_BASE + (MISSION_SPD_FF_K * s_target_r_cms))
                         : (-MISSION_SPD_FF_BASE + (MISSION_SPD_FF_K * s_target_r_cms));
        float out_r;

        s_spd_int_r = Motion_ClampF(s_spd_int_r + (err_r * MISSION_SPD_KI),
                                    -MISSION_SPD_INT_LIMIT,
                                    MISSION_SPD_INT_LIMIT);
        out_r = ff_r + (MISSION_SPD_KP * err_r) + s_spd_int_r;

        if (out_r >= 0.0f)
        {
            RightMotor(Motion_ClampI16((int32_t)(out_r + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
        else
        {
            RightMotor_Back(Motion_ClampI16((int32_t)(-out_r + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
    }
}

/* 1. 实线循迹（速度闭环 cm/s）：严格按中路 S2 压黑判据分层控速 + 脱线降速强回中 */
void Motion_FollowSolidSpeed(uint8_t track_updated, float base_cms)
{
    if (track_updated != 0U || s_speed_ctrl_active == 0U)
    {
        uint8_t mid_on  = (Track_ReadMiddleSensor() == 0U) ? 1U : 0U;
        int16_t err     = Track_Error;
        int16_t abs_err = (err < 0) ? (int16_t)(-err) : err;
        float   left_cms;
        float   right_cms;

        if (mid_on != 0U)
        {
            /* 仅当中路 S2 压在黑线上时，按全速 base_cms 平稳行进 */
            if (abs_err == 0)
            {
                float gz   = (s_imu_online != 0U) ? Motion_GetGyroZ() : 0.0f;
                float damp = Motion_ClampF(0.06f * gz, -1.5f, 1.5f);
                left_cms   = base_cms + damp;
                right_cms  = base_cms - damp;
            }
            else
            {
                float diff = (abs_err <= 2) ? 4.0f : 7.5f;

                if (err > 0)
                {
                    /* 线在左侧 -> 左转（左慢右快） */
                    left_cms  = base_cms - diff;
                    right_cms = base_cms + diff;
                }
                else
                {
                    /* 线在右侧 -> 右转（左快右慢） */
                    left_cms  = base_cms + diff;
                    right_cms = base_cms - diff;
                }

                if (left_cms < 0.0f)
                {
                    left_cms = 0.0f;
                }
                if (right_cms < 0.0f)
                {
                    right_cms = 0.0f;
                }
            }
        }
        else
        {
            /* 中路 S2 已离开黑线：主动降速 + 强化回中差速，第一时间把 S2 拉回黑线正中 */
            if (err == 0)
            {
                err     = (LastDirection < 0) ? -4 : 4;
                abs_err = 4;
            }

            if (abs_err <= 4)
            {
                float ref_cms = base_cms * 0.75f;
                float diff    = 9.0f;

                if (err > 0)
                {
                    left_cms  = ref_cms - diff;
                    right_cms = ref_cms + diff;
                }
                else
                {
                    left_cms  = ref_cms + diff;
                    right_cms = ref_cms - diff;
                }

                if (left_cms < 0.0f)
                {
                    left_cms = 0.0f;
                }
                if (right_cms < 0.0f)
                {
                    right_cms = 0.0f;
                }
            }
            else if (abs_err <= 8)
            {
                float ref_cms = base_cms * 0.60f;
                float diff    = 13.0f;

                if (err > 0)
                {
                    left_cms  = ref_cms - diff;
                    right_cms = ref_cms + diff;
                }
                else
                {
                    left_cms  = ref_cms + diff;
                    right_cms = ref_cms - diff;
                }

                if (left_cms < 0.0f)
                {
                    left_cms = 0.0f;
                }
                if (right_cms < 0.0f)
                {
                    right_cms = 0.0f;
                }
            }
            else
            {
                /* 仅最外侧 S0 或 S4 压线：内轮 -2.0 cm/s，外轮 base_cms + 6.0 cm/s 强拉回中 */
                if (err > 0)
                {
                    left_cms  = -2.0f;
                    right_cms = base_cms + 6.0f;
                }
                else
                {
                    left_cms  = base_cms + 6.0f;
                    right_cms = -2.0f;
                }
            }
        }

        Motion_SetTargetSpeed(left_cms, right_cms);
    }
}

/* 2. IMU 航向闭环直行（速度闭环 cm/s，用于空白穿越、路口对齐、直穿路口、丢线保底） */
void Motion_DriveHeadingSpeed(float target_yaw, float base_cms)
{
    float err  = MPU6050_AngleDiff(target_yaw, Motion_GetYawWrapped());
    float gz   = (s_imu_online != 0U) ? Motion_GetGyroZ() : 0.0f;
    float diff = Motion_ClampF((0.45f * err) - (0.04f * gz), -8.0f, 8.0f);

    /* err > 0 需左转（逆时针） -> 左慢右快 */
    Motion_SetTargetSpeed(base_cms - diff, base_cms + diff);
}

/* 辅助：实线循迹（速度闭环）+ 丢线时按给定航向 IMU 保底（不退车） */
void Motion_FollowSolidWithFallbackSpeed(float fallback_yaw,
                                         uint8_t track_updated,
                                         float base_cms)
{
    if (Lost_Flag != 0U)
    {
        Motion_DriveHeadingSpeed(fallback_yaw, base_cms);
    }
    else
    {
        Motion_FollowSolidSpeed(track_updated, base_cms);
    }
}

/* 3. 虚线循迹（速度闭环 cm/s）：全白/丢线无缝切 IMU 定航向直行，压黑走实线循迹 */
void Motion_FollowDashed(float target_yaw, uint8_t track_updated)
{
    if (Lost_Flag != 0U || Track_IsAllWhite() != 0U)
    {
        Motion_DriveHeadingSpeed(target_yaw, MISSION_SPEED_ARC_SLOW_CMS);
    }
    else
    {
        Motion_FollowSolidSpeed(track_updated, MISSION_SPEED_ARC_SLOW_CMS);
    }
}

/* 辅助：弯道专用实线循迹（速度闭环：入弧方向锁 + 丢线前 450 ms 温和差速追线，超时平速直行寻线） */
void Motion_FollowCurve(uint8_t track_updated,
                        int8_t expected_dir,
                        uint32_t state_elapsed,
                        float base_cms)
{
    if (Lost_Flag == 0U)
    {
        if (Track_BlackCount() >= 1U)
        {
            s_curve_lost_tick = 0U;
        }

        /* 入弧前 MISSION_ARC_LOCK_MS 内屏蔽与预期弯道方向相反的外侧单灯擦边干扰 */
        if (state_elapsed < MISSION_ARC_LOCK_MS && expected_dir != 0)
        {
            if ((expected_dir < 0 && Track_Error >= 8) ||
                (expected_dir > 0 && Track_Error <= -8))
            {
                Motion_SetTargetSpeed(base_cms, base_cms);
                return;
            }
        }

        Motion_FollowSolidSpeed(track_updated, base_cms);
        return;
    }

    uint32_t now = HAL_GetTick();
    if (s_curve_lost_tick == 0U)
    {
        s_curve_lost_tick = (now == 0U) ? 1U : now;
    }

    uint32_t lost_elapsed = (uint32_t)(now - s_curve_lost_tick);

    if (lost_elapsed <= 450U)
    {
        /* 前 450 ms：优先按 expected_dir（非 0 时）否则按 LastDirection 温和单边追线 */
        int8_t dir = (expected_dir != 0) ? expected_dir : ((LastDirection >= 0) ? 1 : -1);
        if (dir > 0)
        {
            Motion_SetTargetSpeed(0.0f, base_cms + 6.0f);
        }
        else
        {
            Motion_SetTargetSpeed(base_cms + 6.0f, 0.0f);
        }
    }
    else
    {
        /* 超过 450 ms：平速直行向前寻线，杜绝原地绕圈 */
        Motion_SetTargetSpeed(base_cms, base_cms);
    }
}

/* 4. IMU 闭环原地转向核心：单次连续顺滑 PD 驱动 + 惯性前瞻提前收油滑停（支持指定最大 PWM） */
uint8_t Motion_TurnToHeadingCore(float target_yaw, int16_t max_pwm, uint32_t now)
{
    uint32_t turn_elapsed = (uint32_t)(now - s_turn_start_tick);

    /* 原地转向由 PWM 直接闭环控制，确保速度环不会覆盖输出 */
    s_speed_ctrl_active = 0U;

    if (turn_elapsed >= MISSION_TURN_TIMEOUT_MS)
    {
        Motion_StopAll();
        return 1U;
    }

    /* 防盲转保护：IMU 超过 60 ms 未刷新时立刻停机等待 I2C 自恢复 */
    if (MPU6050_IsOnline(60U) == 0U)
    {
        Motion_StopAll();
        return 0U;
    }

    float err     = MPU6050_AngleDiff(target_yaw, Motion_GetYawWrapped());
    float abs_err = Motion_Fabs(err);
    float gz      = Motion_GetGyroZ();
    float abs_gz  = Motion_Fabs(gz);

    /* 到位锁定：角度进入容差且角速度停稳，连续保持 MISSION_TURN_SETTLE_MS 确认到位 */
    if (abs_err <= MISSION_TURN_TOL_DEG)
    {
        Motion_StopAll();
        if (abs_gz <= MISSION_TURN_STOP_GZ_DPS)
        {
            if (s_turn_settling == 0U)
            {
                s_turn_settling    = 1U;
                s_turn_settle_tick = now;
            }
            else if ((uint32_t)(now - s_turn_settle_tick) >= MISSION_TURN_SETTLE_MS)
            {
                return 1U;
            }
        }
        else
        {
            s_turn_settling = 0U;
        }
        return 0U;
    }

    s_turn_settling = 0U;

    /* 连续前瞻滑停：当前顺滑转动产生的惯性已足够滑入目标角度时立即收油滑停 */
    float pd_err = err - (MISSION_TURN_KD * gz);
    if ((err > 0.0f && pd_err <= 0.0f) || (err < 0.0f && pd_err >= 0.0f))
    {
        Motion_StopAll();
        return 0U;
    }

    /* 连续平滑驱动 + 起转软斜坡 */
    int16_t pwm = Motion_ClampI16((int32_t)(Motion_Fabs(pd_err) * MISSION_TURN_KP),
                                  MISSION_TURN_MIN_PWM,
                                  max_pwm);

    if (turn_elapsed < MISSION_TURN_RAMP_MS && pwm > 400)
    {
        int32_t ramp_pwm = 400 + (((int32_t)(pwm - 400) * (int32_t)turn_elapsed) / (int32_t)MISSION_TURN_RAMP_MS);
        pwm = (int16_t)ramp_pwm;
    }

    if (err > 0.0f)
    {
        /* 逆时针左转：左轮后退 + 右轮前进 */
        LeftMotor_Back(pwm);
        RightMotor(pwm);
    }
    else
    {
        /* 顺时针右转：左轮前进 + 右轮后退 */
        LeftMotor(pwm);
        RightMotor_Back(pwm);
    }

    return 0U;
}

uint8_t Motion_TurnToHeading(float target_yaw, uint32_t now)
{
    return Motion_TurnToHeadingCore(target_yaw, MISSION_TURN_MAX_PWM, now);
}

/* 辅助：原地转向并在接近目标航向时启用中路见线提前交接，避免把车推离黑线 */
uint8_t Motion_TurnToHeadingWithLineCatch(float target_yaw,
                                          float early_yaw_deg,
                                          uint8_t track_tick,
                                          uint32_t now,
                                          uint8_t *line_hit_cnt)
{
    if (line_hit_cnt != NULL)
    {
        float yaw_err = Motion_Fabs(MPU6050_AngleDiff(target_yaw, Motion_GetYawWrapped()));

        if (yaw_err <= early_yaw_deg)
        {
            if (track_tick != 0U)
            {
                if (Track_ReadMiddleSensor() == 0U)
                {
                    if (*line_hit_cnt < 0xFFU)
                    {
                        (*line_hit_cnt)++;
                    }
                }
                else
                {
                    *line_hit_cnt = 0U;
                }
            }

            if (*line_hit_cnt >= MISSION_ALIGN0_CENTER_HITS)
            {
                Motion_StopAll();
                return 1U;
            }
        }
        else
        {
            *line_hit_cnt = 0U;
        }
    }

    return Motion_TurnToHeading(target_yaw, now);
}
