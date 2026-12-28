#include "motion.h"
#include "mission_config.h"
#include "motor.h"
#include "encoder.h"
#include "track.h"
#include "mpu6050.h"
#include <stddef.h>

/* ======================== 模块内部状态 ======================== */

static uint8_t       s_imu_online        = 0U;
static Motion_Mode_t s_motion_mode       = MOTION_MODE_STOP;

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

/* 只在新灰度帧更新差速，避免主循环重复处理同一帧。 */
static float    s_track_diff       = 0.0f;
static int8_t   s_last_online_err  = 0;
static uint8_t  s_line_lost        = 0U;
static uint32_t s_lost_start_tick  = 0U;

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

void Motion_SetMode(Motion_Mode_t mode)
{
    s_motion_mode = mode;
}

Motion_Mode_t Motion_GetMode(void)
{
    return s_motion_mode;
}

const char *Motion_GetModeName(void)
{
    switch (s_motion_mode)
    {
        case MOTION_MODE_STOP:     return "STOP";
        case MOTION_MODE_STRAIGHT: return "STRAIGHT";
        case MOTION_MODE_CURVE:    return "CURVE";
        case MOTION_MODE_HEADING:  return "HEADING";
        case MOTION_MODE_TURN:     return "TURN";
        case MOTION_MODE_PIVOT:    return "PIVOT";
        case MOTION_MODE_RECOVER:  return "RECOVER";
        default:                   return "UNKNOWN";
    }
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
    s_motion_mode       = MOTION_MODE_STOP;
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
    s_track_diff      = 0.0f;
    s_last_online_err = 0;
    s_line_lost       = 0U;
}

void Motion_UpdateOnlineMemory(void)
{
    if (Lost_Flag == 0U)
    {
        /* 复用 track.c 的五帧滞回与孤立点过滤。宽黑时不沿用先前偏差。 */
        s_last_online_err = (Track_BlackCount() >= 3U) ? 0 : Track_Error;
        s_line_lost = 0U;
    }
    else if (s_line_lost == 0U)
    {
        s_lost_start_tick = HAL_GetTick();
        s_line_lost = 1U;
    }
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

        /* 过速时只允许减至零，只有明确给出负目标才允许倒车。 */
        if (s_target_l_cms > 0.0f)
        {
            LeftMotor(Motion_ClampI16((int32_t)(out_l + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
        else
        {
            /* 方向低时反转驱动力随 CCR 增大。抵消 motor.c 的 999-pwm 换算
             * （SPEED_SCALE_PCT=100），零幅值用 H:H 刹车，不能调用 Back(0)。 */
            int16_t duty = Motion_ClampI16((int32_t)(-out_l + 0.5f), 0, MISSION_SPD_PWM_MAX);
            if (duty == 0)
            {
                LeftMotor(0);
            }
            else
            {
                LeftMotor_Back(MISSION_MOTOR_PWM_MAX - duty);
            }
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

        if (s_target_r_cms > 0.0f)
        {
            RightMotor(Motion_ClampI16((int32_t)(out_r + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
        else
        {
            int16_t duty = Motion_ClampI16((int32_t)(-out_r + 0.5f), 0, MISSION_SPD_PWM_MAX);
            if (duty == 0)
            {
                RightMotor(0);
            }
            else
            {
                RightMotor_Back(MISSION_MOTOR_PWM_MAX - duty);
            }
        }
    }
}

/* 1. 实线、带航向保底的直道和弧道共用同一组温和差速。 */
static void Motion_FollowLine(uint8_t track_updated, float base_cms,
                              const float *fallback_yaw, int8_t curve_dir,
                              uint32_t curve_elapsed)
{
    if (s_line_lost != 0U)
    {
        s_motion_mode = MOTION_MODE_RECOVER;
    }
    else if (curve_dir != 0)
    {
        s_motion_mode = MOTION_MODE_CURVE;
    }
    else
    {
        s_motion_mode = MOTION_MODE_STRAIGHT;
    }

    if (track_updated == 0U && s_speed_ctrl_active != 0U)
    {
        return;
    }

    Motion_UpdateOnlineMemory();
    if (s_line_lost != 0U)
    {
        s_motion_mode = MOTION_MODE_RECOVER;
    }
    else if (curve_dir != 0)
    {
        s_motion_mode = MOTION_MODE_CURVE;
    }
    else
    {
        s_motion_mode = MOTION_MODE_STRAIGHT;
    }
    float diff = 0.0f;
    float speed = base_cms;
    uint8_t imu_ok = s_imu_online && MPU6050_IsOnline(60U);
    float gz = imu_ok ? Motion_GetGyroZ() : 0.0f;

    if (s_line_lost == 0U)
    {
        /* 相邻双灯、内侧单灯、外侧单灯对应每轮修正 2、4、6 cm/s。
         * 近中线恢复原先的角速度阻尼，外灯不再令内轮反转。 */
        diff = Motion_ClampF((float)s_last_online_err, -6.0f, 6.0f);
        if (curve_elapsed < MISSION_ARC_LOCK_MS && curve_dir * s_last_online_err <= -8)
        {
            diff = 0.0f;
        }
        if (diff == 0.0f)
        {
            diff = Motion_ClampF(-0.06f * gz, -1.5f, 1.5f);
        }
    }
    else if (fallback_yaw != NULL && curve_dir == 0)
    {
        uint32_t lost_ms = HAL_GetTick() - s_lost_start_tick;
        /* 带航向保底的直道段：先保速越过细线漏检，连续白底 80~180 ms 逐渐减到七成速度，IMU 温和保向。 */
        float slow = Motion_ClampF(((float)lost_ms - 80.0f) / 100.0f, 0.0f, 1.0f);
        speed *= 1.0f - 0.3f * slow;
        if (imu_ok)
        {
            float err = MPU6050_AngleDiff(*fallback_yaw, Motion_GetYawWrapped());
            diff = Motion_ClampF(0.30f * err - 0.04f * gz, -3.0f, 3.0f);
        }
    }
    else
    {
        /* 无航向保底（如 2 号水平段、圆弧段）丢线：不倒车（内轮 >= 1.5 cm/s），
         * 按已知弯向或上次已知黑线方向明显拐弯找线，避免直线冲出赛道。 */
        int8_t recover_dir = 0;

        speed = 9.5f;
        if (curve_dir != 0)
        {
            recover_dir = curve_dir;
        }
        else if (s_last_online_err > 0)
        {
            recover_dir = 1;
        }
        else if (s_last_online_err < 0)
        {
            recover_dir = -1;
        }
        else if (LastDirection > 0)
        {
            recover_dir = 1;
        }
        else if (LastDirection < 0)
        {
            recover_dir = -1;
        }

        diff = 6.5f * (float)recover_dir;
        s_track_diff += 0.2f * (diff - s_track_diff);
        float trim = Motion_ClampF(s_track_diff, -6.5f, 6.5f);
        float left_cms  = Motion_ClampF(speed - trim, 1.5f, 21.0f);
        float right_cms = Motion_ClampF(speed + trim, 1.5f, 21.0f);
        Motion_SetTargetSpeed(left_cms, right_cms);
        return;
    }

    /* 每个 1 ms 帧向目标差速靠近 20%，不因短暂跳灯突然甩头。 */
    s_track_diff += 0.2f * (diff - s_track_diff);
    float trim = Motion_ClampF(s_track_diff, -speed, speed);
    /* 超出微调档后随差速逐步降均速。偏一格起外轮不超过巡航速度，
     * 低速弯道仍给内轮至少 3 cm/s 的正向目标。 */
    float reduction = Motion_ClampF(2.0f * (Motion_Fabs(trim) - 2.0f),
                                    0.0f, Motion_Fabs(trim));
    float floor_cms = Motion_Fabs(trim) + 3.0f;
    if (speed > floor_cms)
    {
        speed = Motion_ClampF(speed - reduction, floor_cms, speed);
    }
    Motion_SetTargetSpeed(speed - trim, speed + trim);
}

void Motion_FollowSolidSpeed(uint8_t track_updated, float base_cms)
{
    Motion_FollowLine(track_updated, base_cms, NULL, 0, 0U);
}

/* 2. IMU 航向闭环直行（速度闭环 cm/s，用于空白穿越、路口对齐、直穿路口、丢线保底） */
void Motion_DriveHeadingSpeed(float target_yaw, float base_cms)
{
    float err  = MPU6050_AngleDiff(target_yaw, Motion_GetYawWrapped());
    float gz   = (s_imu_online != 0U) ? Motion_GetGyroZ() : 0.0f;
    float diff = Motion_ClampF((0.45f * err) - (0.04f * gz), -8.0f, 8.0f);

    /* err > 0 需左转（逆时针） -> 左慢右快 */
    Motion_SetTargetSpeed(base_cms - diff, base_cms + diff);
    if (s_speed_ctrl_active != 0U)
    {
        s_motion_mode = MOTION_MODE_HEADING;
    }
}

/* 丢线即用可用的 IMU 温和保向，不等待 450 ms，也不倒车。 */
void Motion_FollowSolidWithFallbackSpeed(float fallback_yaw,
                                         uint8_t track_updated,
                                         float base_cms)
{
    Motion_FollowLine(track_updated, base_cms, &fallback_yaw, 0, 0U);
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

/* 弯道按地图预期方向有界追线。 */
void Motion_FollowCurve(uint8_t track_updated,
                        int8_t expected_dir,
                        uint32_t state_elapsed,
                        float base_cms)
{
    Motion_FollowLine(track_updated, base_cms, NULL, expected_dir, state_elapsed);
}

/* 4. IMU 航向 PD + 编码器速度环原地自转。保留 max_pwm 参数用于选档。 */
uint8_t Motion_TurnToHeadingCore(float target_yaw, int16_t max_pwm, uint32_t now)
{
    uint32_t turn_elapsed = (uint32_t)(now - s_turn_start_tick);

    if (turn_elapsed >= MISSION_TURN_TIMEOUT_MS)
    {
        Motion_StopAll();
        return 1U;
    }

    /* 防盲转保护：IMU 超过 150 ms 未刷新时立刻停机等待 I2C 自恢复（过滤 64~75 ms 短时 I2C4 抖动） */
    if (s_imu_online == 0U || MPU6050_IsOnline(150U) == 0U)
    {
        s_turn_settling = 0U;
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
        s_motion_mode = MOTION_MODE_TURN;
        return 0U;
    }

    s_turn_settling = 0U;

    /* 连续前瞻滑停：当前顺滑转动产生的惯性已足够滑入目标角度时立即收油滑停 */
    float pd_err = err - (MISSION_TURN_KD * gz);
    if ((err > 0.0f && pd_err <= 0.0f) || (err < 0.0f && pd_err >= 0.0f))
    {
        Motion_StopAll();
        s_motion_mode = MOTION_MODE_TURN;
        return 0U;
    }

    float vmax = (max_pwm < MISSION_TURN_MAX_PWM) ? MISSION_TURN_SLOW_MAX_CMS
                                                  : MISSION_TURN_MAX_CMS;
    float v = Motion_ClampF(Motion_Fabs(pd_err) * MISSION_TURN_KP, MISSION_TURN_MIN_CMS, vmax);
    if (err < 0.0f) v = -v;
    Motion_SetTargetSpeed(-v, v);
    s_motion_mode = MOTION_MODE_TURN;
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
