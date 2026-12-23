#include "mission.h"
#include "mission_config.h"
#include "motor.h"
#include "encoder.h"
#include "PID.h"
#include "track.h"
#include "mpu6050.h"
#include "vision_uart.h"
#include "usart.h"
#include <stdio.h>
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
#include "i2c.h"
#endif

/*
 * 无机械臂组完整赛题任务状态机与非阻塞运动原语实现。
 *
 * 全局航向约定：
 *   - 1 号起点朝右（+X）为 0°
 *   - 逆时针（左转）为正：+90° 朝上，-90° 朝下，±180° 朝左
 *   - 读取 IMU 航向时统一乘 MISSION_YAW_SIGN
 */

/* ======================== 预存场地拓扑表 ======================== */

/* 正五边形 5 条边航向表（度） */
static const float kPentYawCCW[MISSION_PENT_EDGE_COUNT] = {
    36.0f, 108.0f, 180.0f, -108.0f, -36.0f
};
static const float kPentYawCW[MISSION_PENT_EDGE_COUNT] = {
    -36.0f, -108.0f, -180.0f, 108.0f, 36.0f
};

/* 任务 3 & 4：圆环选点与虚线斜线表（按 d3 = 6, 7, 8, 9 索引 0..3） */
typedef struct
{
    float   entry_yaw;      /* 圆环入口入环切线航向（+90° 上半圆 / -90° 下半圆） */
    float   arc_delta_deg;  /* 需累计转过的圆弧有符号角（负=顺时针，正=逆时针） */
    float   arc_len_cm;     /* 圆弧名义长度（cm） */
    float   diag_yaw;       /* 过中心区 O 的虚线斜线航向（deg） */
    uint8_t exit_node;      /* 对侧出口编号（6/7/8/9） */
} RingForwardPlan_t;

static const RingForwardPlan_t kRingForwardTable[4] = {
    /* d3 = 6: 上半圆顺时针 45° 弧 -> 斜线 6->O->9 (-45°) -> 出口 9 */
    {  90.0f,  -45.0f, MISSION_DIST_RING_ARC_45_CM,   -45.0f, 9U },
    /* d3 = 7: 下半圆逆时针 45° 弧 -> 斜线 7->O->8 (+45°) -> 出口 8 */
    { -90.0f,   45.0f, MISSION_DIST_RING_ARC_45_CM,    45.0f, 8U },
    /* d3 = 8: 上半圆顺时针 135° 弧 -> 斜线 8->O->7 (-135°) -> 出口 7 */
    {  90.0f, -135.0f, MISSION_DIST_RING_ARC_135_CM, -135.0f, 7U },
    /* d3 = 9: 下半圆逆时针 135° 弧 -> 斜线 9->O->6 (+135°) -> 出口 6 */
    { -90.0f,  135.0f, MISSION_DIST_RING_ARC_135_CM,  135.0f, 6U }
};

/* 任务 5：对侧出口最短返程圆弧表（按 exit_node = 6, 7, 8, 9 索引 0..3） */
typedef struct
{
    float start_yaw;        /* 出口切入返程圆弧时的初始切线航向（deg） */
    float arc_delta_deg;    /* 返程圆弧有符号累计转角（正=逆时针上半圆，负=顺时针下半圆） */
    float arc_len_cm;       /* 返程圆弧名义长度（cm） */
} RingReturnPlan_t;

static const RingReturnPlan_t kRingReturnTable[4] = {
    /* 出口 6: 上半圆逆时针 45° 弧回入口（-135° -> -90°） */
    { -135.0f,   45.0f, MISSION_DIST_RING_ARC_45_CM  },
    /* 出口 7: 下半圆顺时针 45° 弧回入口（+135° -> +90°） */
    {  135.0f,  -45.0f, MISSION_DIST_RING_ARC_45_CM  },
    /* 出口 8: 上半圆逆时针 135° 弧回入口（+135° -> -90°） */
    {  135.0f,  135.0f, MISSION_DIST_RING_ARC_135_CM },
    /* 出口 9: 下半圆顺时针 135° 弧回入口（-135° -> +90°） */
    { -135.0f, -135.0f, MISSION_DIST_RING_ARC_135_CM }
};

/* ======================== 模块内部状态 ======================== */

static Mission_State_t s_state          = MISSION_INIT_CALIB;
static uint32_t        s_state_tick     = 0U;
static uint32_t        s_last_imu_tick  = 0U;
static uint32_t        s_last_trk_tick  = 0U;
static uint32_t        s_led_tick       = 0U;
static uint8_t         s_led_on         = 0U;
static uint8_t         s_imu_online     = 0U;

/* 识别到的三阶段数字与对侧出口 */
static uint8_t         s_d1             = MISSION_FALLBACK_D1;
static uint8_t         s_d2             = MISSION_FALLBACK_D2;
static uint8_t         s_d3             = MISSION_FALLBACK_D3;
static uint8_t         s_exit_node      = 9U;

/* 视觉停车识别计时 */
#if (MISSION_NO_VISION_MODE == 0U)
static uint32_t        s_recog_retry_tick = 0U;
#endif

/* 运动辅助变量 */
static float           s_target_yaw          = 0.0f;
static float           s_arc_start_yaw       = 0.0f;
static float           s_state_start_dist_cm = 0.0f;
static float           s_pent_corner_dist_cm = 0.0f;
static float           s_ret_sub_dist_cm     = 0.0f;
static uint8_t         s_pent_edge           = 0U;
static uint8_t         s_pent_align_active   = 0U;
static uint32_t        s_pent_corner_tick    = 0U;
static uint8_t         s_ret_subphase        = 0U;
static uint32_t        s_ret_sub_tick        = 0U;
static uint8_t         s_line_hit_cnt        = 0U;
static uint8_t         s_bar_hit_cnt         = 0U;
static uint16_t        s_gap_white_cnt       = 0U;
static uint16_t        s_diag_black_cnt      = 0U;
static uint32_t        s_curve_lost_tick     = 0U;
static uint8_t         s_merge_phase         = 0U;
static uint32_t        s_merge_phase_tick    = 0U;
static uint16_t        s_narrow_cnt          = 0U;
static uint8_t         s_cross_rearmed       = 0U;

/* 双轮独立速度闭环 PI 控制状态（10 ms 周期） */
static uint8_t         s_speed_ctrl_active   = 0U;
static float           s_target_l_cms        = 0.0f;
static float           s_target_r_cms        = 0.0f;
static float           s_spd_int_l           = 0.0f;
static float           s_spd_int_r           = 0.0f;

/* 原地闭环转向内部状态 */
static uint32_t        s_turn_start_tick     = 0U;
static uint32_t        s_turn_settle_tick    = 0U;
static uint8_t         s_turn_settling       = 0U;

/* ======================== 底层工具函数 ======================== */

static float Mission_Fabs(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float Mission_ClampF(float val, float lo, float hi)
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

static float Mission_StateDistCm(void)
{
    return Encoder_GetDistanceCm() - s_state_start_dist_cm;
}

static void Motion_ResetSpeedPid(void)
{
    s_spd_int_l = 0.0f;
    s_spd_int_r = 0.0f;
}

static void Motion_StopAll(void)
{
    Motor_Stop();
    s_speed_ctrl_active = 0U;
    s_target_l_cms      = 0.0f;
    s_target_r_cms      = 0.0f;
    s_spd_int_l         = 0.0f;
    s_spd_int_r         = 0.0f;
}

static void Motion_SetTargetSpeed(float left_cms, float right_cms)
{
    if (Mission_Fabs(left_cms) < 0.5f && Mission_Fabs(right_cms) < 0.5f)
    {
        Motion_StopAll();
        return;
    }

    s_target_l_cms      = left_cms;
    s_target_r_cms      = right_cms;
    s_speed_ctrl_active = 1U;
}

static int16_t Mission_ClampI16(int32_t val, int16_t lo, int16_t hi)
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

/* 读取统一符号约定下的连续展开航向角（deg） */
static float Mission_GetYaw(void)
{
    return MPU6050_GetYaw() * MISSION_YAW_SIGN;
}

/* 读取统一符号约定下的归一化航向角 [-180, 180)（deg） */
static float Mission_GetYawWrapped(void)
{
    return MPU6050_AngleDiff(Mission_GetYaw(), 0.0f);
}

/* 读取统一符号约定下的 Z 轴实时角速度（°/s，逆时针左转为正、顺时针右转为负） */
static float Mission_GetGyroZ(void)
{
    MPU6050_Data_t d;
    MPU6050_GetData(&d);
    return d.gz_dps * MISSION_YAW_SIGN;
}

static void Mission_LedSet(uint8_t on)
{
    s_led_on = (on != 0U) ? 1U : 0U;
    HAL_GPIO_WritePin(MISSION_LED_PORT,
                      MISSION_LED_PIN,
                      (s_led_on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void Mission_LedBlink(uint32_t now, uint32_t period_ms)
{
    if ((uint32_t)(now - s_led_tick) >= period_ms)
    {
        s_led_tick = now;
        Mission_LedSet((s_led_on == 0U) ? 1U : 0U);
    }
}

static void Mission_BuzzerSet(uint8_t on)
{
#if (MISSION_BUZZER_ENABLE != 0U)
    HAL_GPIO_WritePin(MISSION_BUZZER_PORT,
                      MISSION_BUZZER_PIN,
                      (on != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET);
#else
    (void)on;
#endif
}

static const RingForwardPlan_t *Mission_GetRingForwardPlan(uint8_t d3)
{
    if (d3 >= 6U && d3 <= 9U)
    {
        return &kRingForwardTable[d3 - 6U];
    }
    return &kRingForwardTable[0];
}

static const RingReturnPlan_t *Mission_GetRingReturnPlan(uint8_t exit_node)
{
    if (exit_node >= 6U && exit_node <= 9U)
    {
        return &kRingReturnTable[exit_node - 6U];
    }
    return &kRingReturnTable[0];
}

typedef struct
{
    const char *sign;
    long        whole;
    long        frac;
} ImuSmoke_Fix2_t;

static ImuSmoke_Fix2_t ImuSmoke_SplitFloat2(float val)
{
    ImuSmoke_Fix2_t out;
    int32_t scaled = (int32_t)(val * 100.0f + ((val >= 0.0f) ? 0.5f : -0.5f));

    if (scaled < 0)
    {
        out.sign = "-";
        scaled   = -scaled;
    }
    else
    {
        out.sign = "";
    }

    out.whole = (long)(scaled / 100);
    out.frac  = (long)(scaled % 100);
    return out;
}

#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
static void ImuSmoke_UartSend(const char *buf, int len, size_t cap)
{
    if (len > 0)
    {
        uint16_t tx_len = (len < (int)cap) ? (uint16_t)len : (uint16_t)(cap - 1U);
        (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, tx_len, 10U);
    }
}
#endif

static void Motion_ResetTurn(uint32_t now)
{
    s_turn_start_tick  = now;
    s_turn_settle_tick = now;
    s_turn_settling    = 0U;
}

/* 统一状态切换入口 */
static void Mission_EnterState(Mission_State_t next_state, uint32_t now)
{
    s_state               = next_state;
    s_state_tick          = now;
    s_state_start_dist_cm = Encoder_GetDistanceCm();
    s_pent_corner_dist_cm = s_state_start_dist_cm;
    s_ret_sub_dist_cm     = s_state_start_dist_cm;
    s_pent_align_active   = 0U;
    s_pent_corner_tick    = now;
    s_ret_subphase        = 0U;
    s_ret_sub_tick        = now;
    s_line_hit_cnt        = 0U;
    s_bar_hit_cnt         = 0U;
    s_gap_white_cnt       = 0U;
    s_diag_black_cnt      = 0U;
    s_curve_lost_tick     = 0U;
    s_merge_phase         = 0U;
    s_merge_phase_tick    = now;
    s_narrow_cnt          = 0U;
    s_cross_rearmed       = 0U;
    Motion_ResetSpeedPid();
    Motion_ResetTurn(now);

#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    {
        char buf[64];
        ImuSmoke_Fix2_t yaw_f  = ImuSmoke_SplitFloat2(Mission_GetYaw());
        ImuSmoke_Fix2_t dist_f = ImuSmoke_SplitFloat2(s_state_start_dist_cm);
        int len = snprintf(buf, sizeof(buf),
                           "[MIS] -> st=%u yaw=%s%ld.%02ld dist=%s%ld.%02ld cm\r\n",
                           (unsigned int)next_state,
                           yaw_f.sign, yaw_f.whole, yaw_f.frac,
                           dist_f.sign, dist_f.whole, dist_f.frac);
        ImuSmoke_UartSend(buf, len, sizeof(buf));
    }
#endif
}

/* 横线/路口窄线重武装（1 ms 节拍）：需先连续 60 ms 稳定窄线（1..2 路压黑）才允许触发下一次横线/路口 */
static void Mission_UpdateCrossRearm(uint8_t track_tick)
{
    if (track_tick != 0U && s_cross_rearmed == 0U)
    {
        uint8_t cnt = Track_BlackCount();

        if (cnt >= 1U && cnt <= 2U)
        {
            if (s_narrow_cnt < 0xFFFFU)
            {
                s_narrow_cnt++;
            }
            if (s_narrow_cnt >= MISSION_CROSS_REARM_MS)
            {
                s_cross_rearmed = 1U;
            }
        }
        else
        {
            s_narrow_cnt = 0U;
        }
    }
}

/* 快速横线/路口检测（1 ms 节拍）：连续 >=2 ms 压黑路数达到阈值或 Track_CrossFlag 置位即触发 */
static uint8_t Mission_CheckCrossBar(uint8_t track_tick)
{
    if (track_tick != 0U)
    {
        if (Track_BlackCount() >= MISSION_CROSS_BLACK_MIN_CNT)
        {
            if (s_bar_hit_cnt < 0xFFU)
            {
                s_bar_hit_cnt++;
            }
        }
        else
        {
            s_bar_hit_cnt = 0U;
        }
    }

    return (s_bar_hit_cnt >= 2U || Track_CrossFlag != 0U) ? 1U : 0U;
}

/* 启动一次停车视觉识别 */
static void Mission_StartRecog(uint8_t stage_id, Mission_State_t next_state, uint32_t now)
{
    Motion_StopAll();
    Mission_LedSet(1U);
#if (MISSION_NO_VISION_MODE != 0U)
    (void)stage_id;
#else
    Vision_ClearResult();
    (void)Vision_SendRequest(stage_id);
    s_recog_retry_tick = now;
#endif
    Mission_EnterState(next_state, now);
}

/* 通用非阻塞停车识别推进：完成返回 1，否则返回 0 */
static uint8_t Mission_StepRecog(uint8_t stage_id,
                                 uint8_t fallback_digit,
                                 uint8_t *out_digit,
                                 uint32_t now)
{
    Motion_StopAll();

#if (MISSION_NO_VISION_MODE != 0U)
    (void)stage_id;
    if ((uint32_t)(now - s_state_tick) >= MISSION_NO_VISION_PAUSE_MS)
    {
        *out_digit = fallback_digit;
        Mission_LedSet(0U);
        return 1U;
    }

    return 0U;
#else
    uint8_t digit = 0U;

    if (Vision_GetStageDigit(stage_id, &digit) != 0U)
    {
        *out_digit = digit;
        Mission_LedSet(0U);
        return 1U;
    }

    if ((uint32_t)(now - s_recog_retry_tick) >= MISSION_RECOG_RETRY_MS)
    {
        s_recog_retry_tick = now;
        (void)Vision_SendRequest(stage_id);
    }

    if ((uint32_t)(now - s_state_tick) >= MISSION_RECOG_TIMEOUT_MS)
    {
        *out_digit = fallback_digit;
        Mission_LedSet(0U);
        return 1U;
    }

    return 0U;
#endif
}

/* ======================== 非阻塞运动原语（双轮速度闭环 + IMU） ======================== */

/* 0. 双轮独立速度闭环 PI 执行器（每 10 ms 在 Encoder_Update() 与状态机之后运行） */
static void Motion_RunSpeedLoop10ms(void)
{
    if (s_speed_ctrl_active == 0U)
    {
        return;
    }

    /* 左轮速度环：前馈 + PI */
    if (Mission_Fabs(s_target_l_cms) < 0.5f)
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

        s_spd_int_l = Mission_ClampF(s_spd_int_l + (err_l * MISSION_SPD_KI),
                                     -MISSION_SPD_INT_LIMIT,
                                     MISSION_SPD_INT_LIMIT);
        out_l = ff_l + (MISSION_SPD_KP * err_l) + s_spd_int_l;

        if (out_l >= 0.0f)
        {
            LeftMotor(Mission_ClampI16((int32_t)(out_l + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
        else
        {
            LeftMotor_Back(Mission_ClampI16((int32_t)(-out_l + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
    }

    /* 右轮速度环：前馈 + PI */
    if (Mission_Fabs(s_target_r_cms) < 0.5f)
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

        s_spd_int_r = Mission_ClampF(s_spd_int_r + (err_r * MISSION_SPD_KI),
                                     -MISSION_SPD_INT_LIMIT,
                                     MISSION_SPD_INT_LIMIT);
        out_r = ff_r + (MISSION_SPD_KP * err_r) + s_spd_int_r;

        if (out_r >= 0.0f)
        {
            RightMotor(Mission_ClampI16((int32_t)(out_r + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
        else
        {
            RightMotor_Back(Mission_ClampI16((int32_t)(-out_r + 0.5f), 0, MISSION_SPD_PWM_MAX));
        }
    }
}

/* 1. 实线循迹（速度闭环 cm/s）：严格按中路 S2 压黑判据分层控速 + 脱线降速强回中 */
static void Motion_FollowSolidSpeed(uint8_t track_updated, float base_cms)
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
                float gz   = (s_imu_online != 0U) ? Mission_GetGyroZ() : 0.0f;
                float damp = Mission_ClampF(0.06f * gz, -1.5f, 1.5f);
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
static void Motion_DriveHeadingSpeed(float target_yaw, float base_cms)
{
    float err  = MPU6050_AngleDiff(target_yaw, Mission_GetYawWrapped());
    float gz   = (s_imu_online != 0U) ? Mission_GetGyroZ() : 0.0f;
    float diff = Mission_ClampF((0.45f * err) - (0.04f * gz), -8.0f, 8.0f);

    /* err > 0 需左转（逆时针） -> 左慢右快 */
    Motion_SetTargetSpeed(base_cms - diff, base_cms + diff);
}

/* 3. 虚线循迹（速度闭环 cm/s）：全白/丢线无缝切 IMU 定航向直行，压黑走实线循迹 */
static void Motion_FollowDashed(float target_yaw, uint8_t track_updated)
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

/* 4. IMU 闭环原地转向核心：单次连续顺滑 PD 驱动 + 惯性前瞻提前收油滑停（支持指定最大 PWM） */
static uint8_t Motion_TurnToHeadingCore(float target_yaw, int16_t max_pwm, uint32_t now)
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

    float err     = MPU6050_AngleDiff(target_yaw, Mission_GetYawWrapped());
    float abs_err = Mission_Fabs(err);
    float gz      = Mission_GetGyroZ();
    float abs_gz  = Mission_Fabs(gz);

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
    int16_t pwm = Mission_ClampI16((int32_t)(Mission_Fabs(pd_err) * MISSION_TURN_KP),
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

static uint8_t Motion_TurnToHeading(float target_yaw, uint32_t now)
{
    return Motion_TurnToHeadingCore(target_yaw, MISSION_TURN_MAX_PWM, now);
}

/* 辅助：原地转向并在接近目标航向时启用中路见线提前交接，避免把车推离黑线 */
static uint8_t Mission_TurnToHeadingWithLineCatch(float target_yaw,
                                                  float early_yaw_deg,
                                                  uint8_t track_tick,
                                                  uint32_t now)
{
    float yaw_err = Mission_Fabs(MPU6050_AngleDiff(target_yaw, Mission_GetYawWrapped()));

    if (yaw_err <= early_yaw_deg)
    {
        if (track_tick != 0U)
        {
            if (Track_ReadMiddleSensor() == 0U)
            {
                if (s_line_hit_cnt < 0xFFU)
                {
                    s_line_hit_cnt++;
                }
            }
            else
            {
                s_line_hit_cnt = 0U;
            }
        }

        if (s_line_hit_cnt >= MISSION_ALIGN0_CENTER_HITS)
        {
            Motion_StopAll();
            return 1U;
        }
    }
    else
    {
        s_line_hit_cnt = 0U;
    }

    return Motion_TurnToHeading(target_yaw, now);
}

/* 辅助：实线循迹（速度闭环）+ 丢线时按给定航向 IMU 保底（不退车） */
static void Motion_FollowSolidWithFallbackSpeed(float fallback_yaw,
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

/* 辅助：弯道专用实线循迹（速度闭环：入弧方向锁 + 丢线前 450 ms 温和差速追线，超时平速直行寻线） */
static void Motion_FollowCurve(uint8_t track_updated,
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

/* 辅助：检查圆弧是否走满目标有符号累计转角 */
static uint8_t Mission_IsArcAngleReached(float target_delta_deg)
{
    float delta = Mission_GetYaw() - s_arc_start_yaw;

    if (target_delta_deg < 0.0f)
    {
        return (delta <= (target_delta_deg + MISSION_ARC_YAW_TOL_DEG)) ? 1U : 0U;
    }
    else
    {
        return (delta >= (target_delta_deg - MISSION_ARC_YAW_TOL_DEG)) ? 1U : 0U;
    }
}

/* ======================== 对外接口实现 ======================== */

void Mission_Init(void)
{
    uint32_t now;

    Motion_StopAll();
    Mission_BuzzerSet(0U);
    Mission_LedSet(1U);

#if (MISSION_NO_VISION_MODE == 0U)
    Vision_Init();
#endif

    Encoder_Init();
    Motion_ResetSpeedPid();
    s_state_start_dist_cm = Encoder_GetDistanceCm();

    if (MPU6050_Init() == HAL_OK)
    {
        s_imu_online = 1U;
        /* 上电静止阶段完成 Z 轴陀螺仪零偏校准（不在运行期 Mission_Step 中阻塞） */
        (void)MPU6050_CalibrateGyroZ(MISSION_CALIB_SAMPLES, MISSION_CALIB_INTERVAL_MS);
    }
    else
    {
        s_imu_online = 0U;
    }

    MPU6050_ResetYaw(0.0f);
    Track_ResetState();
    PID_Reset();

    s_d1        = MISSION_FALLBACK_D1;
    s_d2        = MISSION_FALLBACK_D2;
    s_d3        = MISSION_FALLBACK_D3;
    s_exit_node = Mission_GetRingForwardPlan(s_d3)->exit_node;

    now = HAL_GetTick();
    s_last_imu_tick = now;
    s_last_trk_tick = now - MISSION_TRACK_PERIOD_MS;
    s_led_tick      = now;
#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    {
        char buf[32];
        int len = snprintf(buf, sizeof(buf),
                           "[MIS] INIT imu=%u\r\n",
                           (unsigned int)s_imu_online);
        ImuSmoke_UartSend(buf, len, sizeof(buf));
    }
#endif
    Mission_EnterState(MISSION_INIT_CALIB, now);
}

void Mission_Step(void)
{
    uint32_t now           = HAL_GetTick();
    uint32_t elapsed       = (uint32_t)(now - s_state_tick);
    uint8_t  track_updated = 0U;
    uint8_t  track_tick    = 0U;
    uint8_t  ctrl_10ms     = 0U;
    float    dist;

    /* 10 ms 固定节拍更新 MPU6050 航向角积分与双轮编码器 */
    if ((uint32_t)(now - s_last_imu_tick) >= MISSION_IMU_PERIOD_MS)
    {
        s_last_imu_tick = now;
        if (s_imu_online != 0U)
        {
            (void)MPU6050_Update();
        }
        Encoder_Update();
        ctrl_10ms = 1U;
    }

    /* 1 ms 固定节拍采样五路灰度传感器 */
    if ((uint32_t)(now - s_last_trk_tick) >= MISSION_TRACK_PERIOD_MS)
    {
        s_last_trk_tick = now;
        track_tick      = 1U;
        track_updated   = Track_Read();
    }

    dist = Mission_StateDistCm();

    switch (s_state)
    {
        /* -------------------- 0. 校准完成等待发车 -------------------- */
        case MISSION_INIT_CALIB:
        {
            Motion_StopAll();
            Track_ClearCrossFlag();
            Mission_LedBlink(now, MISSION_CALIB_LED_PERIOD_MS);

            if (elapsed >= MISSION_START_DELAY_MS)
            {
                Mission_LedSet(0U);
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
#if (MISSION_START_AT_TASK2 != 0U)
                Mission_EnterState(MISSION_T2_TO_MARK2, now);
#else
                Mission_EnterState(MISSION_T1_TO_MARK1, now);
#endif
            }
            break;
        }

        /* -------------------- 任务 1：1 号识别 + 45° 空白穿越 -------------------- */
        case MISSION_T1_TO_MARK1:
        {
            uint8_t mark1_hit = 0U;

            if (dist < MISSION_DIST_START_TO_MARK1_MIN_CM)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                mark1_hit = Mission_CheckCrossBar(track_tick);
            }

            if (mark1_hit != 0U ||
                dist >= (MISSION_DIST_START_TO_MARK1_CM + 20.0f) ||
                elapsed >= (MISSION_CM_TO_MS(65.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_StartRecog(1U, MISSION_T1_RECOG_D1, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T1_RECOG_D1:
        {
            Track_ClearCrossFlag();
            if (Mission_StepRecog(1U, MISSION_FALLBACK_D1, &s_d1, now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T1_TO_GAP_END, now);
            }
            break;
        }

        case MISSION_T1_TO_GAP_END:
        {
            Track_ClearCrossFlag();

            if (track_tick != 0U)
            {
                if (Track_IsAllWhite() != 0U)
                {
                    if (s_gap_white_cnt < 0xFFFFU)
                    {
                        s_gap_white_cnt++;
                    }
                }
                else
                {
                    s_gap_white_cnt = 0U;
                }
            }

            if ((dist >= 8.0f && s_gap_white_cnt >= MISSION_GAP_WHITE_CONFIRM_MS) ||
                dist >= 28.0f ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_MARK1_TO_GAP_CM + 15.0f) * 2U))
            {
                Mission_EnterState(MISSION_T1_GAP_ALIGN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T1_GAP_ALIGN:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(0.0f, MISSION_SPEED_ALIGN_CMS);

            if (dist >= MISSION_GAP_PIVOT_ALIGN_CM || elapsed >= 1500U)
            {
                Motion_StopAll();
                s_target_yaw = (s_d1 == 2U) ? MISSION_T1_GAP_TURN_DEG : -MISSION_T1_GAP_TURN_DEG;
                Mission_EnterState(MISSION_T1_TURN_45, now);
            }
            break;
        }

        case MISSION_T1_TURN_45:
        {
            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(s_target_yaw, now) != 0U)
            {
                Track_ResetState();
                Mission_EnterState(MISSION_T1_CROSS_GAP, now);
            }
            break;
        }

        case MISSION_T1_CROSS_GAP:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(s_target_yaw, MISSION_SPEED_ALIGN_CMS);

            if (dist >= MISSION_DIST_GAP_MIN_CM)
            {
                if (track_tick != 0U)
                {
                    if (Track_BlackCount() >= 1U)
                    {
                        if (s_line_hit_cnt < 0xFFU)
                        {
                            s_line_hit_cnt++;
                        }
                    }
                    else
                    {
                        s_line_hit_cnt = 0U;
                    }
                }

                if (s_line_hit_cnt >= MISSION_GAP_LINE_HIT_FRAMES)
                {
                    Mission_LedSet(1U);
                    Mission_EnterState(MISSION_T1_GAP_REJOIN_ADVANCE, now);
                    break;
                }
            }

            if (dist >= MISSION_DIST_GAP_MAX_CM || elapsed >= 4500U)
            {
                Mission_LedSet(0U);
                Mission_EnterState(MISSION_T1_GAP_REJOIN_ADVANCE, now);
            }
            break;
        }

        case MISSION_T1_GAP_REJOIN_ADVANCE:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(s_target_yaw, MISSION_SPEED_ALIGN_CMS);

            if (dist >= MISSION_GAP_REJOIN_ADVANCE_CM || elapsed >= 1000U)
            {
                Motion_StopAll();
                Mission_LedSet(0U);
                s_target_yaw = 0.0f;
                Mission_EnterState(MISSION_T1_ALIGN_0, now);
            }
            break;
        }

        case MISSION_T1_ALIGN_0:
        {
            float yaw_err = Mission_Fabs(MPU6050_AngleDiff(0.0f, Mission_GetYawWrapped()));

            Track_ClearCrossFlag();

            /* 航向进入 ±22° 内且中路 S2 连续压黑 3 ms：已正对 2 号线，立刻停转归零并无缝交接循迹 */
            if (yaw_err <= MISSION_ALIGN0_EARLY_YAW_DEG)
            {
                if (track_tick != 0U)
                {
                    if (Track_ReadMiddleSensor() == 0U)
                    {
                        if (s_line_hit_cnt < 0xFFU)
                        {
                            s_line_hit_cnt++;
                        }
                    }
                    else
                    {
                        s_line_hit_cnt = 0U;
                    }
                }

                if (s_line_hit_cnt >= MISSION_ALIGN0_CENTER_HITS)
                {
                    Motion_StopAll();
                    MPU6050_ResetYaw(0.0f);
                    Track_ResetState();
                    PID_Reset();
                    Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
                    break;
                }
            }
            else
            {
                s_line_hit_cnt = 0U;
            }

            if (Motion_TurnToHeading(0.0f, now) != 0U)
            {
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
            }
            break;
        }

        case MISSION_T1_ARC_TO_MAIN:
        {
            float   yaw          = Mission_GetYaw();
            int8_t  expected_dir = (s_d1 == 2U) ? -1 : 1;
            uint8_t in_arc       = (dist >= 25.0f ||
                                    (s_d1 == 2U && yaw <= -8.0f) ||
                                    (s_d1 == 3U && yaw >= 8.0f)) ? 1U : 0U;
            float   straight_spd = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                                   ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;
            float   arc_spd      = (Mission_Fabs(yaw) >= MISSION_ARC_SLOW_YAW_DEG)
                                   ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS;

#if (MISSION_STOP_AFTER_TASK1 != 0U)
            Track_ClearCrossFlag();
            if (dist >= 35.0f || elapsed >= (MISSION_CM_TO_MS(35.0f) * 3U))
            {
                Motion_StopAll();
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }
#else
            uint8_t merge_ready  = 0U;
            uint8_t force_merge  = 0U;
            uint8_t t_hit        = 0U;

            if (s_d1 == 2U)
            {
                /* 上方 2 号：顺时针向下拐，yaw 从 0° 降向 -90° */
                merge_ready = (yaw <= -MISSION_ARC_MERGE_YAW_DEG) ? 1U : 0U;
                force_merge = (yaw <= -MISSION_ARC_FORCE_YAW_DEG) ? 1U : 0U;
            }
            else
            {
                /* 下方 3 号：逆时针向上拐，yaw 从 0° 升向 +90° */
                merge_ready = (yaw >= MISSION_ARC_MERGE_YAW_DEG) ? 1U : 0U;
                force_merge = (yaw >= MISSION_ARC_FORCE_YAW_DEG) ? 1U : 0U;
            }

            if (merge_ready != 0U)
            {
                if (track_tick != 0U)
                {
                    if (Track_BlackCount() >= 3U)
                    {
                        if (s_bar_hit_cnt < 0xFFU)
                        {
                            s_bar_hit_cnt++;
                        }
                    }
                    else
                    {
                        s_bar_hit_cnt = 0U;
                    }
                }
                t_hit = (s_bar_hit_cnt >= 2U) ? 1U : 0U;
            }
            else
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }

            if (t_hit != 0U ||
                force_merge != 0U ||
                dist >= 110.0f ||
                elapsed >= (MISSION_CM_TO_MS(110.0f) * 2U))
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                Mission_EnterState(MISSION_T1_MERGE_MAIN, now);
                break;
            }
#endif

            if (in_arc == 0U)
            {
                /* 40 cm 水平短直线段：对称无偏循迹，瞬间丢线按 0° IMU 保直，不启用方向锁 */
                Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, straight_spd);
            }
            else
            {
                /* 已真正进入 R30 圆弧：启用顺弧追线，传 MISSION_ARC_LOCK_MS 避免弧中段误屏蔽 */
                Motion_FollowCurve(track_updated, expected_dir, MISSION_ARC_LOCK_MS, arc_spd);
            }
            break;
        }

        case MISSION_T1_MERGE_MAIN:
        {
            float   yaw     = Mission_GetYawWrapped();
            float   abs_yaw = Mission_Fabs(yaw);

            Track_ClearCrossFlag();

            if (s_merge_phase == 0U)
            {
                /* 子阶段 0：短刹车消圆弧惯性（60 ms） */
                Motion_StopAll();
                if (elapsed >= MISSION_MERGE_BRAKE_MS)
                {
                    s_merge_phase      = 1U;
                    s_merge_phase_tick = now;
                    s_line_hit_cnt     = 0U;
                }
            }
            else
            {
                /* 子阶段 1：单侧轮为圆心向前绕弯 + 盯住目标侧两路压线保线，回正 0° 后无缝切主直线 */
                uint8_t side_on;
                uint8_t mid_on;
                uint8_t opp_on;

                if (s_d1 == 2U)
                {
                    side_on = (Track_IsSensorBlack(0U) != 0U || Track_IsSensorBlack(1U) != 0U) ? 1U : 0U;
                    opp_on  = (Track_IsSensorBlack(3U) != 0U || Track_IsSensorBlack(4U) != 0U) ? 1U : 0U;
                }
                else
                {
                    side_on = (Track_IsSensorBlack(3U) != 0U || Track_IsSensorBlack(4U) != 0U) ? 1U : 0U;
                    opp_on  = (Track_IsSensorBlack(0U) != 0U || Track_IsSensorBlack(1U) != 0U) ? 1U : 0U;
                }
                mid_on = (Track_IsSensorBlack(2U) != 0U) ? 1U : 0U;

                if (track_tick != 0U)
                {
                    if (abs_yaw <= 12.0f && (side_on != 0U || mid_on != 0U))
                    {
                        if (s_line_hit_cnt < 0xFFU)
                        {
                            s_line_hit_cnt++;
                        }
                    }
                    else
                    {
                        s_line_hit_cnt = 0U;
                    }
                }

                if (s_line_hit_cnt >= 3U ||
                    (uint32_t)(now - s_merge_phase_tick) >= 2500U)
                {
                    Track_ResetState();
                    PID_Reset();
                    Mission_EnterState(MISSION_T2_TO_MARK2, now);
                }
                else
                {
                    float left_cms;
                    float right_cms;

                    if (opp_on != 0U && side_on == 0U && mid_on == 0U)
                    {
                        /* 车头绕过头偏到黑线对侧：温和向回拉 */
                        if (s_d1 == 2U)
                        {
                            left_cms  = 12.0f;
                            right_cms = 3.0f;
                        }
                        else
                        {
                            left_cms  = 3.0f;
                            right_cms = 12.0f;
                        }
                    }
                    else if (abs_yaw > 12.0f)
                    {
                        /* 以内侧轮为圆心向前绕弯：压住线慢速平稳转正，全白稍快扫上主线 */
                        float outer_cms = (side_on != 0U || mid_on != 0U) ? 12.5f : 14.5f;

                        if (s_d1 == 2U)
                        {
                            left_cms  = 0.0f;
                            right_cms = outer_cms;
                        }
                        else
                        {
                            left_cms  = outer_cms;
                            right_cms = 0.0f;
                        }
                    }
                    else
                    {
                        /* 航向已近 0° 但尚未满足压线退出：温和向前靠线 */
                        if (s_d1 == 2U)
                        {
                            left_cms  = 8.0f;
                            right_cms = 12.0f;
                        }
                        else
                        {
                            left_cms  = 12.0f;
                            right_cms = 8.0f;
                        }
                    }

                    Motion_SetTargetSpeed(left_cms, right_cms);
                }
            }
            break;
        }

        /* -------------------- 任务 2：2 号识别 + 正五边形绕圈 -------------------- */
        case MISSION_T2_TO_MARK2:
        {
            float   yaw_err   = Mission_Fabs(MPU6050_AngleDiff(0.0f, Mission_GetYawWrapped()));
            uint8_t mark2_hit = 0U;
            float   spd       = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                                ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;

            if (dist < 3.0f ||
                yaw_err > MISSION_MARK2_YAW_GATE_DEG)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                mark2_hit = Mission_CheckCrossBar(track_tick);
            }

            if (mark2_hit != 0U ||
                dist >= MISSION_DIST_REJOIN_TO_MARK2_MAX_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_REJOIN_TO_MARK2_MAX_CM) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_StartRecog(2U, MISSION_T2_RECOG_D2, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, spd);
            break;
        }

        case MISSION_T2_RECOG_D2:
        {
            Track_ClearCrossFlag();
            if (Mission_StepRecog(2U, MISSION_FALLBACK_D2, &s_d2, now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T2_TO_CROSS, now);
            }
            break;
        }

        case MISSION_T2_TO_CROSS:
        {
            uint8_t cross_hit = 0U;

            Mission_UpdateCrossRearm(track_tick);

            if (dist < 10.0f || s_cross_rearmed == 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                cross_hit = Mission_CheckCrossBar(track_tick);
            }

            if (cross_hit != 0U ||
                dist >= 50.0f ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_MARK2_TO_CROSS_CM + 20.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_EnterState(MISSION_T2_CROSS_ALIGN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T2_CROSS_ALIGN:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(0.0f, MISSION_SPEED_ALIGN_CMS);

            if (dist >= MISSION_PIVOT_ALIGN_CM || elapsed >= 1500U)
            {
                Motion_StopAll();
                s_target_yaw = (s_d2 == 4U) ? 90.0f : -90.0f;
                Mission_EnterState(MISSION_T2_TURN_BRANCH, now);
            }
            break;
        }

        case MISSION_T2_TURN_BRANCH:
        {
            Track_ClearCrossFlag();
            if (Mission_TurnToHeadingWithLineCatch(s_target_yaw,
                                                   MISSION_ALIGN0_EARLY_YAW_DEG,
                                                   track_tick,
                                                   now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T2_BRANCH_OUT, now);
            }
            break;
        }

        case MISSION_T2_BRANCH_OUT:
        {
            uint8_t vertex_hit = 0U;

            if (dist < 12.0f)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                vertex_hit = Mission_CheckCrossBar(track_tick);
            }

            if (vertex_hit != 0U ||
                dist >= 26.0f ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_BRANCH_CM + 10.0f) * 2U))
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                s_pent_edge = 0U;
                Mission_EnterState(MISSION_T2_PENT_TURN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(s_target_yaw, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T2_PENT_TURN:
        {
            const float *pent_table = (s_d2 == 4U) ? kPentYawCCW : kPentYawCW;
            float edge_yaw = pent_table[s_pent_edge];

            Track_ClearCrossFlag();
            if (Mission_TurnToHeadingWithLineCatch(edge_yaw,
                                                   MISSION_PENT_EARLY_YAW_DEG,
                                                   track_tick,
                                                   now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T2_PENT_EDGE, now);
            }
            break;
        }

        case MISSION_T2_PENT_EDGE:
        {
            const float *pent_table = (s_d2 == 4U) ? kPentYawCCW : kPentYawCW;
            float edge_yaw = pent_table[s_pent_edge];
            float spd      = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                             ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;

            if (s_pent_align_active != 0U)
            {
                float align_dist = Encoder_GetDistanceCm() - s_pent_corner_dist_cm;

                Track_ClearCrossFlag();
                Motion_DriveHeadingSpeed(edge_yaw, MISSION_SPEED_ALIGN_CMS);

                if (align_dist >= MISSION_PENT_CORNER_ALIGN_CM ||
                    (uint32_t)(now - s_pent_corner_tick) >= 1200U)
                {
                    Motion_StopAll();
                    s_pent_align_active = 0U;
                    s_pent_edge++;
                    if (s_pent_edge < MISSION_PENT_EDGE_COUNT)
                    {
                        Mission_EnterState(MISSION_T2_PENT_TURN, now);
                    }
                    else
                    {
                        s_target_yaw = (s_d2 == 4U) ? -90.0f : 90.0f;
                        Mission_EnterState(MISSION_T2_TURN_BACK_BRANCH, now);
                    }
                }
                break;
            }

            if (dist < 22.0f)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt   = 0U;
                s_gap_white_cnt = 0U;
            }
            else
            {
                uint8_t corner_hit = 0U;

                if (track_tick != 0U)
                {
                    if (Track_IsAllWhite() != 0U)
                    {
                        if (s_gap_white_cnt < 0xFFFFU)
                        {
                            s_gap_white_cnt++;
                        }
                    }
                    else
                    {
                        s_gap_white_cnt = 0U;
                    }
                }

                if (s_pent_edge < (MISSION_PENT_EDGE_COUNT - 1U))
                {
                    Track_ClearCrossFlag();
                    if (s_gap_white_cnt >= MISSION_PENT_WHITE_CONFIRM_MS ||
                        dist >= 43.0f ||
                        elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_PENT_EDGE_CM + 10.0f) * 2U))
                    {
                        corner_hit = 1U;
                    }
                }
                else
                {
                    uint8_t t_hit = Mission_CheckCrossBar(track_tick);
                    if (t_hit != 0U ||
                        s_gap_white_cnt >= MISSION_PENT_WHITE_CONFIRM_MS ||
                        dist >= 43.0f ||
                        elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_PENT_EDGE_CM + 10.0f) * 2U))
                    {
                        corner_hit = 1U;
                    }
                }

                if (corner_hit != 0U)
                {
                    Track_ClearCrossFlag();
                    s_pent_align_active   = 1U;
                    s_pent_corner_tick    = now;
                    s_pent_corner_dist_cm = Encoder_GetDistanceCm();
                    Motion_DriveHeadingSpeed(edge_yaw, MISSION_SPEED_ALIGN_CMS);
                    break;
                }
            }

            Motion_FollowSolidWithFallbackSpeed(edge_yaw, track_updated, spd);
            break;
        }

        case MISSION_T2_TURN_BACK_BRANCH:
        {
            Track_ClearCrossFlag();
            if (Mission_TurnToHeadingWithLineCatch(s_target_yaw,
                                                   MISSION_ALIGN0_EARLY_YAW_DEG,
                                                   track_tick,
                                                   now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T2_BRANCH_BACK, now);
            }
            break;
        }

        case MISSION_T2_BRANCH_BACK:
        {
            uint8_t cross_hit = 0U;

            Mission_UpdateCrossRearm(track_tick);

            if (dist < 14.0f || s_cross_rearmed == 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                cross_hit = Mission_CheckCrossBar(track_tick);
            }

            if (cross_hit != 0U ||
                dist >= 34.0f ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_BRANCH_CM + 12.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_EnterState(MISSION_T2_BACK_ALIGN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(s_target_yaw, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T2_BACK_ALIGN:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(s_target_yaw, MISSION_SPEED_ALIGN_CMS);

            if (dist >= MISSION_PIVOT_ALIGN_CM || elapsed >= 1500U)
            {
                Motion_StopAll();
                s_target_yaw = 0.0f;
                Mission_EnterState(MISSION_T2_TURN_MAIN, now);
            }
            break;
        }

        case MISSION_T2_TURN_MAIN:
        {
            Track_ClearCrossFlag();
            if (Mission_TurnToHeadingWithLineCatch(0.0f,
                                                   MISSION_ALIGN0_EARLY_YAW_DEG,
                                                   track_tick,
                                                   now) != 0U)
            {
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T3_TO_MARK3, now);
            }
            break;
        }

        /* -------------------- 任务 3 & 4：3 号识别 + 圆环选点 + 虚线穿 O -------------------- */
        case MISSION_T3_TO_MARK3:
        {
            float spd = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                        ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;
#if (MISSION_STOP_AFTER_TASK2 != 0U)
            Track_ClearCrossFlag();
            if (dist >= 25.0f || elapsed >= (MISSION_CM_TO_MS(25.0f) * 3U))
            {
                Motion_StopAll();
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, spd);
            break;
#else
            uint8_t mark3_hit = 0U;

            Mission_UpdateCrossRearm(track_tick);

            if (dist < (MISSION_DIST_CROSS_TO_MARK3_CM * 0.65f) ||
                s_cross_rearmed == 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                mark3_hit = Mission_CheckCrossBar(track_tick);
            }

            if (mark3_hit != 0U ||
                dist >= (MISSION_DIST_CROSS_TO_MARK3_CM + 25.0f) ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_CROSS_TO_MARK3_CM + 25.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_StartRecog(3U, MISSION_T3_RECOG_D3, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, spd);
            break;
#endif
        }

        case MISSION_T3_RECOG_D3:
        {
            Track_ClearCrossFlag();
            if (Mission_StepRecog(3U, MISSION_FALLBACK_D3, &s_d3, now) != 0U)
            {
                s_exit_node = Mission_GetRingForwardPlan(s_d3)->exit_node;
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T3_TO_RING_ENTRY, now);
            }
            break;
        }

        case MISSION_T3_TO_RING_ENTRY:
        {
            if (dist < (MISSION_DIST_MARK3_TO_RING_CM * 0.55f))
            {
                Track_ClearCrossFlag();
            }

            if (Track_CrossFlag != 0U ||
                dist >= (MISSION_DIST_MARK3_TO_RING_CM + 12.0f) ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_MARK3_TO_RING_CM + 12.0f) * 2U))
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                Mission_EnterState(MISSION_T3_RING_ENTRY_TURN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T3_RING_ENTRY_TURN:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);

            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(plan->entry_yaw, now) != 0U)
            {
                s_arc_start_yaw = Mission_GetYaw();
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T3_RING_ARC, now);
            }
            break;
        }

        case MISSION_T3_RING_ARC:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);
            float    min_cm       = plan->arc_len_cm * 0.50f;
            float    max_cm       = plan->arc_len_cm * 1.45f;
            uint32_t max_ms       = MISSION_CM_TO_MS(max_cm) * 2U;
            int8_t   expected_dir = (plan->arc_delta_deg < 0.0f) ? -1 : 1;
            float    delta_yaw    = Mission_GetYaw() - s_arc_start_yaw;
            float    remain_deg   = (plan->arc_delta_deg < 0.0f)
                                    ? (delta_yaw - plan->arc_delta_deg)
                                    : (plan->arc_delta_deg - delta_yaw);
            float    arc_spd      = (remain_deg <= MISSION_RING_SLOW_REMAIN_DEG)
                                    ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS;

            /* 沿圆环行驶途经 6/7 分支时直接忽略横向交叉标志 */
            Track_ClearCrossFlag();

            if ((dist >= min_cm && Mission_IsArcAngleReached(plan->arc_delta_deg) != 0U) ||
                dist >= max_cm ||
                elapsed >= max_ms)
            {
                Motion_StopAll();
                Mission_EnterState(MISSION_T4_TURN_DIAG, now);
                break;
            }

            Motion_FollowCurve(track_updated, expected_dir, elapsed, arc_spd);
            break;
        }

        case MISSION_T4_TURN_DIAG:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);

            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(plan->diag_yaw, now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T4_CROSS_O_DASHED, now);
            }
            break;
        }

        case MISSION_T4_CROSS_O_DASHED:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);
            uint8_t exit_hit = 0U;

            if (dist < (MISSION_DIST_RING_DIAG_CM * 0.78f))
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt    = 0U;
                s_line_hit_cnt   = 0U;
                s_diag_black_cnt = 0U;
            }
            else
            {
                uint8_t cross_hit = Mission_CheckCrossBar(track_tick);

                if (track_tick != 0U)
                {
                    uint8_t black_cnt = Track_BlackCount();

                    if (black_cnt >= 3U)
                    {
                        if (s_line_hit_cnt < 0xFFU)
                        {
                            s_line_hit_cnt++;
                        }
                    }
                    else
                    {
                        s_line_hit_cnt = 0U;
                    }

                    if (black_cnt >= 1U)
                    {
                        if (s_diag_black_cnt < 0xFFFFU)
                        {
                            s_diag_black_cnt++;
                        }
                    }
                    else
                    {
                        s_diag_black_cnt = 0U;
                    }
                }

                if (cross_hit != 0U ||
                    s_line_hit_cnt >= 3U ||
                    s_diag_black_cnt >= 120U)
                {
                    exit_hit = 1U;
                }
            }

            if (exit_hit != 0U ||
                dist >= MISSION_DIST_RING_DIAG_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_RING_DIAG_CM) * 2U))
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                s_exit_node = plan->exit_node;
                Mission_EnterState(MISSION_T5_TURN_RETURN_ARC, now);
                break;
            }

            Motion_FollowDashed(plan->diag_yaw, track_updated);
            break;
        }

        /* -------------------- 任务 5：自主最短返程与停稳提示 -------------------- */
        case MISSION_T5_TURN_RETURN_ARC:
        {
            const RingReturnPlan_t *ret_plan = Mission_GetRingReturnPlan(s_exit_node);

            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(ret_plan->start_yaw, now) != 0U)
            {
                s_arc_start_yaw = Mission_GetYaw();
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T5_RETURN_ARC, now);
            }
            break;
        }

        case MISSION_T5_RETURN_ARC:
        {
            const RingReturnPlan_t *ret_plan = Mission_GetRingReturnPlan(s_exit_node);
            float    min_cm       = ret_plan->arc_len_cm * 0.50f;
            float    max_cm       = ret_plan->arc_len_cm * 1.45f;
            uint32_t max_ms       = MISSION_CM_TO_MS(max_cm) * 2U;
            int8_t   expected_dir = (ret_plan->arc_delta_deg < 0.0f) ? -1 : 1;
            float    delta_yaw    = Mission_GetYaw() - s_arc_start_yaw;
            float    remain_deg   = (ret_plan->arc_delta_deg < 0.0f)
                                    ? (delta_yaw - ret_plan->arc_delta_deg)
                                    : (ret_plan->arc_delta_deg - delta_yaw);
            float    arc_spd      = (remain_deg <= MISSION_RING_SLOW_REMAIN_DEG)
                                    ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS;

            Track_ClearCrossFlag();

            if ((dist >= min_cm && Mission_IsArcAngleReached(ret_plan->arc_delta_deg) != 0U) ||
                dist >= max_cm ||
                elapsed >= max_ms)
            {
                Motion_StopAll();
                Mission_EnterState(MISSION_T5_TURN_MAIN_180, now);
                break;
            }

            Motion_FollowCurve(track_updated, expected_dir, elapsed, arc_spd);
            break;
        }

        case MISSION_T5_TURN_MAIN_180:
        {
            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(180.0f, now) != 0U)
            {
                if (Mission_Fabs(MPU6050_AngleDiff(180.0f, Mission_GetYawWrapped())) <= 20.0f)
                {
                    MPU6050_ResetYaw(180.0f);
                }
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T5_MAIN_TO_CROSS, now);
            }
            break;
        }

        case MISSION_T5_MAIN_TO_CROSS:
        {
            if (dist < (MISSION_DIST_RETURN_MAIN_CM * 0.65f))
            {
                Track_ClearCrossFlag();
            }

            if (Track_CrossFlag != 0U ||
                dist >= MISSION_DIST_RETURN_MAIN_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_RETURN_MAIN_CM) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_EnterState(MISSION_T5_PASS_CROSS, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(180.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        case MISSION_T5_PASS_CROSS:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(180.0f, MISSION_SPEED_STRAIGHT_CMS);

            if (dist >= MISSION_DIST_PASS_CROSS_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_PASS_CROSS_CM) * 3U))
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T5_TO_RETURN_GAP, now);
            }
            break;
        }

        case MISSION_T5_TO_RETURN_GAP:
        {
            if (s_ret_subphase == 0U)
            {
                /* 子阶段 0：沿主路 180° 循迹至 R30 分路 T 字口（门控 35 cm + 窄线重武装） */
                uint8_t t_hit = 0U;
                float   spd   = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                                ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;

                Mission_UpdateCrossRearm(track_tick);

                if (dist < 35.0f || s_cross_rearmed == 0U)
                {
                    Track_ClearCrossFlag();
                    s_bar_hit_cnt = 0U;
                }
                else
                {
                    t_hit = Mission_CheckCrossBar(track_tick);
                }

                if (t_hit != 0U ||
                    dist >= 85.0f ||
                    elapsed >= (MISSION_CM_TO_MS(85.0f) * 2U))
                {
                    Track_ClearCrossFlag();
                    s_ret_subphase    = 1U;
                    s_ret_sub_tick    = now;
                    s_ret_sub_dist_cm = Encoder_GetDistanceCm();
                    Motion_DriveHeadingSpeed(180.0f, MISSION_SPEED_ALIGN_CMS);
                    break;
                }

                Motion_FollowSolidWithFallbackSpeed(180.0f, track_updated, spd);
            }
            else if (s_ret_subphase == 1U)
            {
                /* 子阶段 1：T 字口短前移对齐转弯圆心 */
                Track_ClearCrossFlag();
#if (MISSION_ARC_MERGE_ALIGN_MS == 0U)
                Motion_StopAll();
                s_ret_subphase = 2U;
                s_ret_sub_tick = now;
                s_line_hit_cnt = 0U;
                Motion_ResetTurn(now);
#else
                Motion_DriveHeadingSpeed(180.0f, MISSION_SPEED_ALIGN_CMS);

                if ((uint32_t)(now - s_ret_sub_tick) >= MISSION_ARC_MERGE_ALIGN_MS)
                {
                    Motion_StopAll();
                    s_ret_subphase = 2U;
                    s_ret_sub_tick = now;
                    s_line_hit_cnt = 0U;
                    Motion_ResetTurn(now);
                }
#endif
            }
            else if (s_ret_subphase == 2U)
            {
                /* 子阶段 2：原地转 +90°(2号) 或 -90°(3号) 切入 R30 圆弧 */
                float arc_entry_yaw = (MISSION_RETURN_SIDE == 2U) ? 90.0f : -90.0f;

                Track_ClearCrossFlag();
                if (Mission_TurnToHeadingWithLineCatch(arc_entry_yaw,
                                                       MISSION_ALIGN0_EARLY_YAW_DEG,
                                                       track_tick,
                                                       now) != 0U)
                {
                    Track_ResetState();
                    PID_Reset();
                    s_gap_white_cnt   = 0U;
                    s_ret_subphase    = 3U;
                    s_ret_sub_tick    = now;
                    s_ret_sub_dist_cm = Encoder_GetDistanceCm();
                }
            }
            else
            {
                /* 子阶段 3：沿 R30 圆弧 + 40 cm 水平段循迹至 2/3 断线端（连续 35 ms 全白） */
                uint32_t arc_elapsed  = (uint32_t)(now - s_ret_sub_tick);
                float    arc_dist     = Encoder_GetDistanceCm() - s_ret_sub_dist_cm;
                int8_t   expected_dir = (MISSION_RETURN_SIDE == 2U) ? 1 : -1;
                float    rem_180      = Mission_Fabs(MPU6050_AngleDiff(180.0f, Mission_GetYawWrapped()));
                float    arc_spd      = (rem_180 <= (90.0f - MISSION_ARC_SLOW_YAW_DEG))
                                        ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS;

                Track_ClearCrossFlag();

                if (arc_dist < 65.0f)
                {
                    s_gap_white_cnt = 0U;
                }
                else if (track_tick != 0U)
                {
                    if (Track_IsAllWhite() != 0U)
                    {
                        if (s_gap_white_cnt < 0xFFFFU)
                        {
                            s_gap_white_cnt++;
                        }
                    }
                    else
                    {
                        s_gap_white_cnt = 0U;
                    }
                }

                if ((arc_dist >= 65.0f && s_gap_white_cnt >= MISSION_GAP_WHITE_CONFIRM_MS) ||
                    arc_dist >= 130.0f ||
                    arc_elapsed >= (MISSION_CM_TO_MS(130.0f) * 2U))
                {
                    Motion_StopAll();
                    s_target_yaw = (MISSION_RETURN_SIDE == 2U) ? -135.0f : 135.0f;
                    Mission_EnterState(MISSION_T5_TURN_GAP_135, now);
                    break;
                }

                Motion_FollowCurve(track_updated, expected_dir, arc_elapsed, arc_spd);
            }
            break;
        }

        case MISSION_T5_TURN_GAP_135:
        {
            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(s_target_yaw, now) != 0U)
            {
                Track_ResetState();
                Mission_EnterState(MISSION_T5_CROSS_GAP_BACK, now);
            }
            break;
        }

        case MISSION_T5_CROSS_GAP_BACK:
        {
            Track_ClearCrossFlag();
            Motion_DriveHeadingSpeed(s_target_yaw, MISSION_SPEED_ALIGN_CMS);

            if (s_ret_subphase != 0U)
            {
                float adv_dist = Encoder_GetDistanceCm() - s_ret_sub_dist_cm;

                if (adv_dist >= MISSION_GAP_REJOIN_ADVANCE_CM ||
                    (uint32_t)(now - s_ret_sub_tick) >= 1000U)
                {
                    Motion_StopAll();
                    Mission_LedSet(0U);
                    Mission_EnterState(MISSION_T5_ALIGN_180, now);
                }
                break;
            }

            if (dist >= MISSION_DIST_GAP_MIN_CM)
            {
                if (track_tick != 0U)
                {
                    if (Track_BlackCount() >= 1U)
                    {
                        if (s_line_hit_cnt < 0xFFU)
                        {
                            s_line_hit_cnt++;
                        }
                    }
                    else
                    {
                        s_line_hit_cnt = 0U;
                    }
                }

                if (s_line_hit_cnt >= MISSION_GAP_LINE_HIT_FRAMES)
                {
                    Mission_LedSet(1U);
                    s_ret_subphase    = 1U;
                    s_ret_sub_tick    = now;
                    s_ret_sub_dist_cm = Encoder_GetDistanceCm();
                    break;
                }
            }

            if (dist >= MISSION_DIST_GAP_MAX_CM || elapsed >= 4500U)
            {
                Mission_LedSet(0U);
                s_ret_subphase    = 1U;
                s_ret_sub_tick    = now;
                s_ret_sub_dist_cm = Encoder_GetDistanceCm();
            }
            break;
        }

        case MISSION_T5_ALIGN_180:
        {
            Track_ClearCrossFlag();
            if (Motion_TurnToHeading(180.0f, now) != 0U)
            {
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T5_TO_START, now);
            }
            break;
        }

        case MISSION_T5_TO_START:
        {
            if (dist < (MISSION_DIST_START_SEG_CM * 0.70f))
            {
                Track_ClearCrossFlag();
            }

            if (Track_CrossFlag != 0U ||
                dist >= MISSION_DIST_START_SEG_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_START_SEG_CM) * 2U))
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                Mission_BuzzerSet(1U);
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(180.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
            break;
        }

        /* -------------------- 完成停稳与声光提示 -------------------- */
        case MISSION_FINISH:
        default:
        {
            Motion_StopAll();
            Mission_LedBlink(now, MISSION_LED_FINISH_PERIOD_MS);
            break;
        }
    }

    /* 状态机更新完目标速度或停机标志后，在同一 10 ms 节拍立即执行双轮速度闭环输出 */
    if (ctrl_10ms != 0U)
    {
        Motion_RunSpeedLoop10ms();
    }
}

Mission_State_t Mission_GetState(void)
{
    return s_state;
}

void Mission_GetDigits(uint8_t *d1, uint8_t *d2, uint8_t *d3)
{
    if (d1 != NULL)
    {
        *d1 = s_d1;
    }
    if (d2 != NULL)
    {
        *d2 = s_d2;
    }
    if (d3 != NULL)
    {
        *d3 = s_d3;
    }
}

uint8_t Mission_GetExitNode(void)
{
    return s_exit_node;
}

/* ======================== MPU6050 / I2C4 冒烟测试 ======================== */

volatile uint8_t  g_imu_smoke_ok       = 0U;
volatile uint8_t  g_imu_smoke_who_am_i = 0U;
volatile float    g_imu_smoke_yaw_deg  = 0.0f;
volatile float    g_imu_smoke_gz_dps   = 0.0f;
volatile uint32_t g_imu_smoke_i2c_err  = 0U;

typedef enum
{
    IMU_SMOKE_FAULT = 0,
    IMU_SMOKE_HAND_TURN,
    IMU_SMOKE_MOTOR_WAIT_START,
    IMU_SMOKE_MOTOR_TURN_P90,
    IMU_SMOKE_MOTOR_PAUSE_1,
    IMU_SMOKE_MOTOR_TURN_0A,
    IMU_SMOKE_MOTOR_PAUSE_2,
    IMU_SMOKE_MOTOR_TURN_N90,
    IMU_SMOKE_MOTOR_PAUSE_3,
    IMU_SMOKE_MOTOR_TURN_0B,
    IMU_SMOKE_MOTOR_DONE
} ImuSmoke_State_t;

static ImuSmoke_State_t s_smoke_state         = IMU_SMOKE_FAULT;
static uint8_t          s_smoke_motor_enable  = 0U;
static uint32_t         s_smoke_last_imu_tick = 0U;
static uint32_t         s_smoke_state_tick    = 0U;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
static uint32_t         s_smoke_last_print_tick = 0U;
static uint8_t          s_smoke_i2c_found_cnt   = 0U;
static uint8_t          s_smoke_fault_print_cnt = 0U;

static void ImuSmoke_PrintI2cDiag(void)
{
    char buf[80];
    uint32_t hal_err = HAL_I2C_GetError(&hi2c4);
    unsigned int state = (unsigned int)HAL_I2C_GetState(&hi2c4);
    unsigned int scl = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET) ? 1U : 0U;
    unsigned int sda = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET) ? 1U : 0U;
    uint8_t found = 0U;
    int len;

    len = snprintf(buf, sizeof(buf),
                   "[IMU] DIAG hal_err=0x%02lX state=0x%02X scl=%u sda=%u\r\n",
                   (unsigned long)hal_err,
                   state,
                   scl,
                   sda);
    ImuSmoke_UartSend(buf, len, sizeof(buf));

    for (uint8_t addr = 0x08U; addr <= 0x77U; addr++)
    {
        if (HAL_I2C_IsDeviceReady(&hi2c4, (uint16_t)((uint16_t)addr << 1), 1U, 5U) == HAL_OK)
        {
            found++;
            len = snprintf(buf, sizeof(buf),
                           "[IMU] I2C4 found 0x%02X\r\n",
                           (unsigned int)addr);
            ImuSmoke_UartSend(buf, len, sizeof(buf));
        }
    }

    s_smoke_i2c_found_cnt = found;
    if (found == 0U)
    {
        len = snprintf(buf, sizeof(buf), "[IMU] I2C4 scan: none\r\n");
        ImuSmoke_UartSend(buf, len, sizeof(buf));
    }
}
#endif

static void ImuSmoke_SyncTelemetry(void)
{
    MPU6050_Data_t  data;
    MPU6050_Stats_t stats;

    MPU6050_GetData(&data);
    MPU6050_GetStats(&stats);

    g_imu_smoke_yaw_deg = Mission_GetYaw();
    g_imu_smoke_gz_dps  = data.gz_dps;
    g_imu_smoke_i2c_err = stats.i2c_errors;
    if (stats.who_am_i != 0U)
    {
        g_imu_smoke_who_am_i = stats.who_am_i;
    }
}

static void ImuSmoke_EnterFault(uint32_t now)
{
    Motor_Stop();
    g_imu_smoke_ok = 0U;
    s_smoke_state  = IMU_SMOKE_FAULT;
    s_led_tick     = now;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    s_smoke_last_print_tick = now;
    s_smoke_fault_print_cnt = 0U;
#endif
    Mission_LedSet(1U);
}

void Mission_ImuSmokeTest_Init(uint8_t enable_motor_test)
{
    uint8_t  who_am_i = 0U;
    uint32_t now;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    char     buf[64];
    int      len;
#endif

    Motor_Stop();
    Mission_BuzzerSet(0U);

    g_imu_smoke_ok       = 0U;
    g_imu_smoke_who_am_i = 0U;
    g_imu_smoke_yaw_deg  = 0.0f;
    g_imu_smoke_gz_dps   = 0.0f;
    g_imu_smoke_i2c_err  = 0U;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    s_smoke_i2c_found_cnt   = 0U;
    s_smoke_fault_print_cnt = 0U;
#endif

    s_smoke_motor_enable = (enable_motor_test != 0U) ? 1U : 0U;

    if (MPU6050_ReadWhoAmI(&who_am_i) == HAL_OK)
    {
        g_imu_smoke_who_am_i = who_am_i;
    }

    if (MPU6050_Init() != HAL_OK)
    {
        ImuSmoke_SyncTelemetry();
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
        len = snprintf(buf, sizeof(buf),
                       "[IMU] INIT FAIL who=0x%02X err=%lu\r\n",
                       (unsigned int)g_imu_smoke_who_am_i,
                       (unsigned long)g_imu_smoke_i2c_err);
        ImuSmoke_UartSend(buf, len, sizeof(buf));
        ImuSmoke_PrintI2cDiag();
#endif
        ImuSmoke_EnterFault(HAL_GetTick());
        return;
    }

    ImuSmoke_SyncTelemetry();
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    len = snprintf(buf, sizeof(buf),
                   "[IMU] WHO_AM_I=0x%02X calibrating...\r\n",
                   (unsigned int)g_imu_smoke_who_am_i);
    ImuSmoke_UartSend(buf, len, sizeof(buf));
#endif

    /* 通信正常：PA12 LED 常亮，提示保持小车静止进行零偏校准 */
    Mission_LedSet(1U);
    if (MPU6050_CalibrateGyroZ(MISSION_CALIB_SAMPLES, MISSION_CALIB_INTERVAL_MS) != HAL_OK)
    {
        ImuSmoke_SyncTelemetry();
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
        len = snprintf(buf, sizeof(buf),
                       "[IMU] CALIB FAIL err=%lu\r\n",
                       (unsigned long)g_imu_smoke_i2c_err);
        ImuSmoke_UartSend(buf, len, sizeof(buf));
        ImuSmoke_PrintI2cDiag();
#endif
        ImuSmoke_EnterFault(HAL_GetTick());
        return;
    }

#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    {
        ImuSmoke_Fix2_t bias_f = ImuSmoke_SplitFloat2(MPU6050_GetGyroZBias());
        len = snprintf(buf, sizeof(buf),
                       "[IMU] CALIB OK bias=%s%ld.%02ld dps\r\n",
                       bias_f.sign, bias_f.whole, bias_f.frac);
        ImuSmoke_UartSend(buf, len, sizeof(buf));
    }
#endif

    MPU6050_ResetYaw(0.0f);
    g_imu_smoke_ok = 1U;

    /* 校准完成：慢闪 3 下（200 ms 亮 / 200 ms 灭 × 3）提示“通信 + 校准 OK” */
    Mission_LedSet(0U);
    HAL_Delay(200U);
    for (uint8_t i = 0U; i < 3U; i++)
    {
        Mission_LedSet(1U);
        HAL_Delay(200U);
        Mission_LedSet(0U);
        HAL_Delay(200U);
    }

    /* 预读一帧建立在线时间戳并清零航向角 */
    (void)MPU6050_Update();
    MPU6050_ResetYaw(0.0f);
    ImuSmoke_SyncTelemetry();

    now = HAL_GetTick();
    s_smoke_last_imu_tick = now;
    s_smoke_state_tick    = now;
    s_led_tick            = now;
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    s_smoke_last_print_tick = now;
    s_smoke_fault_print_cnt = 0U;
#endif
    Motion_ResetTurn(now);

    s_smoke_state = (s_smoke_motor_enable != 0U) ? IMU_SMOKE_MOTOR_WAIT_START : IMU_SMOKE_HAND_TURN;
}

void Mission_ImuSmokeTest_Step(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t elapsed = (uint32_t)(now - s_smoke_state_tick);

    if (s_smoke_state == IMU_SMOKE_FAULT)
    {
        Motor_Stop();
        Mission_LedBlink(now, 100U);
#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
        if ((uint32_t)(now - s_smoke_last_print_tick) >= 500U)
        {
            char buf[96];
            unsigned int scl = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_6) == GPIO_PIN_SET) ? 1U : 0U;
            unsigned int sda = (HAL_GPIO_ReadPin(GPIOC, GPIO_PIN_7) == GPIO_PIN_SET) ? 1U : 0U;
            int len;

            s_smoke_last_print_tick = now;
            len = snprintf(buf, sizeof(buf),
                           "[IMU] FAULT who=0x%02X err=%lu hal_err=0x%02lX scl=%u sda=%u found=%u\r\n",
                           (unsigned int)g_imu_smoke_who_am_i,
                           (unsigned long)g_imu_smoke_i2c_err,
                           (unsigned long)HAL_I2C_GetError(&hi2c4),
                           scl,
                           sda,
                           (unsigned int)s_smoke_i2c_found_cnt);
            ImuSmoke_UartSend(buf, len, sizeof(buf));

            s_smoke_fault_print_cnt++;
            if (s_smoke_fault_print_cnt >= 4U)
            {
                s_smoke_fault_print_cnt = 0U;
                ImuSmoke_PrintI2cDiag();
                s_smoke_last_print_tick = HAL_GetTick();
            }
        }
#endif
        return;
    }

    /* 10 ms 固定周期更新 IMU 并刷新全局观测变量 */
    if ((uint32_t)(now - s_smoke_last_imu_tick) >= MISSION_IMU_PERIOD_MS)
    {
        s_smoke_last_imu_tick = now;
        (void)MPU6050_Update();
        ImuSmoke_SyncTelemetry();
    }

    /* 运行中失联监测：连续 800 ms 无有效读数立即停机并急闪报警 */
    if (MPU6050_IsOnline(800U) == 0U)
    {
        ImuSmoke_EnterFault(now);
        return;
    }

#if (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    if ((uint32_t)(now - s_smoke_last_print_tick) >= MISSION_IMU_SMOKE_PRINT_PERIOD_MS)
    {
        char buf[96];
        MPU6050_Stats_t stats;
        ImuSmoke_Fix2_t yaw_f = ImuSmoke_SplitFloat2(g_imu_smoke_yaw_deg);
        ImuSmoke_Fix2_t gz_f  = ImuSmoke_SplitFloat2(g_imu_smoke_gz_dps);
        int len;

        MPU6050_GetStats(&stats);
        s_smoke_last_print_tick = now;
        len = snprintf(buf, sizeof(buf),
                       "[IMU] st=%u yaw=%s%ld.%02ld deg | gz=%s%ld.%02ld dps | err=%lu rec=%lu\r\n",
                       (unsigned int)s_smoke_state,
                       yaw_f.sign, yaw_f.whole, yaw_f.frac,
                       gz_f.sign, gz_f.whole, gz_f.frac,
                       (unsigned long)g_imu_smoke_i2c_err,
                       (unsigned long)stats.bus_recoveries);
        ImuSmoke_UartSend(buf, len, sizeof(buf));
    }
#endif

    switch (s_smoke_state)
    {
        /* 模式 A：默认安全手转验证（电机全程不转） */
        case IMU_SMOKE_HAND_TURN:
        {
            float yaw = g_imu_smoke_yaw_deg;

            Motor_Stop();
            if (yaw >= 45.0f)
            {
                /* 逆时针左转 ≥45°：PA12 常亮 */
                Mission_LedSet(1U);
            }
            else if (yaw <= -45.0f)
            {
                /* 顺时针右转 ≥45°：双闪（80 亮 / 120 灭 / 80 亮 / 620 灭，周期 900 ms） */
                uint32_t phase = elapsed % 900U;
                uint8_t on = (phase < 80U || (phase >= 200U && phase < 280U)) ? 1U : 0U;
                Mission_LedSet(on);
            }
            else
            {
                /* 零位附近：单闪心跳（80 亮 / 920 灭，周期 1000 ms） */
                uint32_t phase = elapsed % 1000U;
                Mission_LedSet((phase < 80U) ? 1U : 0U);
            }
            break;
        }

        /* 模式 B：落地闭环 ±90° 实测 */
        case IMU_SMOKE_MOTOR_WAIT_START:
        {
            Motor_Stop();
            Mission_LedSet(0U);
            if (elapsed >= 1500U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_P90;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_P90:
        {
            if (Motion_TurnToHeading(90.0f, now) != 0U)
            {
                Motor_Stop();
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_PAUSE_1;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_PAUSE_1:
        {
            Motor_Stop();
            if (elapsed >= 1000U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_0A;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_0A:
        {
            if (Motion_TurnToHeading(0.0f, now) != 0U)
            {
                Motor_Stop();
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_PAUSE_2;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_PAUSE_2:
        {
            Motor_Stop();
            if (elapsed >= 1000U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_N90;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_N90:
        {
            if (Motion_TurnToHeading(-90.0f, now) != 0U)
            {
                Motor_Stop();
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_PAUSE_3;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_PAUSE_3:
        {
            Motor_Stop();
            if (elapsed >= 1000U)
            {
                Motion_ResetTurn(now);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_TURN_0B;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_TURN_0B:
        {
            if (Motion_TurnToHeading(0.0f, now) != 0U)
            {
                Motor_Stop();
                Mission_LedSet(1U);
                s_smoke_state_tick = now;
                s_smoke_state = IMU_SMOKE_MOTOR_DONE;
            }
            break;
        }

        case IMU_SMOKE_MOTOR_DONE:
        default:
        {
            Motor_Stop();
            Mission_LedSet(1U);
            break;
        }
    }
}

/* ======================== 五路循迹传感器串口冒烟测试 ======================== */

static uint32_t s_trk_smoke_last_trk_tick   = 0U;
static uint32_t s_trk_smoke_last_print_tick = 0U;

void Mission_TrackSmokeTest_Init(void)
{
    static const char kBanner[] =
        "[TRK] Track Smoke Test Start (Left->Right: S0=PD3 S1=PD0 S2=PD1 S3=PD2 S4=PD4, #=BLACK .=WHITE)\r\n";
    uint32_t now;

    Motor_Stop();
    Track_ResetState();
    Mission_LedSet(0U);

    (void)HAL_UART_Transmit(&huart3,
                            (uint8_t *)kBanner,
                            (uint16_t)(sizeof(kBanner) - 1U),
                            20U);

    now = HAL_GetTick();
    s_trk_smoke_last_trk_tick   = now;
    s_trk_smoke_last_print_tick = now;
}

void Mission_TrackSmokeTest_Step(void)
{
    uint32_t now = HAL_GetTick();

    /* 电机全程绝对不工作 */
    Motor_Stop();

    /* 1 ms 节拍更新循迹状态 */
    if ((uint32_t)(now - s_trk_smoke_last_trk_tick) >= 1U)
    {
        s_trk_smoke_last_trk_tick = now;
        (void)Track_Read();
    }

    /* PA12 LED 实时反映是否检测到黑线（任意一路压黑亮灯，全白灭灯） */
    Mission_LedSet((Track_BlackCount() > 0U) ? 1U : 0U);

    /* 每 100 ms 通过 USART3 打印 5 路实时状态 */
    if ((uint32_t)(now - s_trk_smoke_last_print_tick) >= 100U)
    {
        uint8_t s0    = Track_IsSensorBlack(0U);
        uint8_t s1    = Track_IsSensorBlack(1U);
        uint8_t s2    = Track_IsSensorBlack(2U);
        uint8_t s3    = Track_IsSensorBlack(3U);
        uint8_t s4    = Track_IsSensorBlack(4U);
        uint8_t cnt   = (uint8_t)(s0 + s1 + s2 + s3 + s4);
        uint8_t cross = Track_CrossFlag;
        char buf[128];
        int len;

        s_trk_smoke_last_print_tick = now;
        len = snprintf(buf, sizeof(buf),
                       "[TRK] [%c%c%c%c%c] S0:%u S1:%u S2:%u S3:%u S4:%u | cnt=%u err=%+d dir=%+d lost=%u cross=%u\r\n",
                       (s0 != 0U) ? '#' : '.',
                       (s1 != 0U) ? '#' : '.',
                       (s2 != 0U) ? '#' : '.',
                       (s3 != 0U) ? '#' : '.',
                       (s4 != 0U) ? '#' : '.',
                       (unsigned int)s0,
                       (unsigned int)s1,
                       (unsigned int)s2,
                       (unsigned int)s3,
                       (unsigned int)s4,
                       (unsigned int)cnt,
                       (int)Track_Error,
                       (int)LastDirection,
                       (unsigned int)Lost_Flag,
                       (unsigned int)cross);
        if (len > 0)
        {
            uint16_t tx_len = (len < (int)sizeof(buf)) ? (uint16_t)len : (uint16_t)(sizeof(buf) - 1U);
            (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, tx_len, 20U);
        }

        if (cross != 0U)
        {
            Track_ClearCrossFlag();
        }
    }
}

/* ======================== 双轮编码器串口冒烟测试 ======================== */

static uint32_t s_enc_smoke_last_upd_tick   = 0U;
static uint32_t s_enc_smoke_last_print_tick = 0U;

void Mission_EncSmokeTest_Init(void)
{
    static const char kBanner[] =
        "[ENC] Encoder Smoke Test Start (Left=TIM3 PB4/PB5, Right=TIM4 PD12/PD13, Motors OFF)\r\n";
    uint32_t now;

    Motor_Stop();
    Encoder_Init();
    Mission_LedSet(0U);

    (void)HAL_UART_Transmit(&huart3,
                            (uint8_t *)kBanner,
                            (uint16_t)(sizeof(kBanner) - 1U),
                            20U);

    now = HAL_GetTick();
    s_enc_smoke_last_upd_tick   = now;
    s_enc_smoke_last_print_tick = now;
}

void Mission_EncSmokeTest_Step(void)
{
    uint32_t now = HAL_GetTick();

    /* 电机全程绝对禁转 */
    Motor_Stop();

    /* 10 ms 节拍采样双轮编码器，有转动时点亮 PA12 LED，静止时熄灭 */
    if ((uint32_t)(now - s_enc_smoke_last_upd_tick) >= 10U)
    {
        Encoder_Data_t enc;

        s_enc_smoke_last_upd_tick = now;
        Encoder_Update();
        Encoder_GetData(&enc);
        Mission_LedSet((enc.left_delta != 0 || enc.right_delta != 0) ? 1U : 0U);
    }

    /* 每 150 ms 经 USART3 打印一行编码器实时数据（不用 %f） */
    if ((uint32_t)(now - s_enc_smoke_last_print_tick) >= 150U)
    {
        Encoder_Data_t  enc;
        ImuSmoke_Fix2_t dist_f;
        long            l_cps;
        long            r_cps;
        char            buf[128];
        int             len;

        s_enc_smoke_last_print_tick = now;
        Encoder_GetData(&enc);
        dist_f = ImuSmoke_SplitFloat2(enc.dist_cm);
        l_cps  = (long)(enc.left_cps + ((enc.left_cps >= 0.0f) ? 0.5f : -0.5f));
        r_cps  = (long)(enc.right_cps + ((enc.right_cps >= 0.0f) ? 0.5f : -0.5f));

        len = snprintf(buf, sizeof(buf),
                       "[ENC] L_tot=%ld R_tot=%ld | dL=%d dR=%d | L_cps=%ld R_cps=%ld | dist=%s%ld.%02ld cm\r\n",
                       (long)enc.left_total,
                       (long)enc.right_total,
                       (int)enc.left_delta,
                       (int)enc.right_delta,
                       l_cps,
                       r_cps,
                       dist_f.sign, dist_f.whole, dist_f.frac);
        if (len > 0)
        {
            uint16_t tx_len = (len < (int)sizeof(buf)) ? (uint16_t)len : (uint16_t)(sizeof(buf) - 1U);
            (void)HAL_UART_Transmit(&huart3, (uint8_t *)buf, tx_len, 20U);
        }
    }
}
