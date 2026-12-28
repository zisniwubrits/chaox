#include "mission.h"
#include "mission_config.h"
#include "motion.h"
#include "encoder.h"
#include "PID.h"
#include "track.h"
#include "mpu6050.h"
#include "vision_uart.h"
#include "usart.h"
#include <stdio.h>

/*
 * 无机械臂组完整赛题任务状态机（分阶段函数化调度器）。
 *
 * 全局航向约定：
 *   - 1 号起点朝右（+X）为 0°
 *   - 逆时针（左转）为正：+90° 朝上，-90° 朝下，±180° 朝左
 *   - 航向角与运动原语统一由 motion 模块封装
 */

/* ======================== 预存场地拓扑表 ======================== */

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

/* 识别到的三阶段数字与对侧出口 */
static uint8_t         s_run_mirror     = (CHAOX_ROUTE_MIRROR == 1U) ? 1U : 0U;
static uint8_t         s_d1             = MISSION_FALLBACK_D1;
static uint8_t         s_d2             = MISSION_FALLBACK_D2;
static uint8_t         s_d3             = MISSION_FALLBACK_D3;

static uint8_t Mission_FallbackD1(void) { return (s_run_mirror != 0U) ? 3U : 2U; }
static uint8_t Mission_FallbackD2(void) { return (s_run_mirror != 0U) ? 5U : 4U; }
static uint8_t Mission_FallbackD3(void) { return (s_run_mirror != 0U) ? 7U : 6U; }
static uint8_t         s_exit_node      = 9U;

/* 视觉停车识别计时 */
#if (MISSION_NO_VISION_MODE == 0U)
static uint32_t        s_recog_retry_tick = 0U;
#endif

/* 任务流程辅助变量 */
static float           s_target_yaw          = 0.0f;
static float           s_t2_branch_back_yaw  = 0.0f;
static float           s_arc_start_yaw       = 0.0f;
static float           s_state_start_dist_cm = 0.0f;
static float           s_ret_sub_dist_cm     = 0.0f;
static uint8_t         s_ret_subphase        = 0U;
static uint32_t        s_ret_sub_tick        = 0U;
static uint8_t         s_line_hit_cnt        = 0U;
static uint8_t         s_bar_hit_cnt         = 0U;
static uint8_t         s_mark1_history[5];
static uint32_t        s_mark1_last_tick;
static uint16_t        s_gap_white_cnt       = 0U;
static int8_t          s_t3_last_dir         = 0;
static uint8_t         s_merge_phase         = 0U;
static uint32_t        s_merge_phase_tick    = 0U;
static float           s_merge_seek_dist_cm  = 0.0f;
static float           s_merge_hold_yaw      = 0.0f;
static float           s_merge_turn_start_yaw = 0.0f;
static uint8_t         s_merge_line_reanchored = 0U;
static uint16_t        s_narrow_cnt          = 0U;
static uint8_t         s_cross_rearmed       = 0U;

#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_LOG_ENABLE != 0U)
static char            s_log_buf[128];
static uint32_t        s_last_log_tick       = 0U;
static uint8_t         s_log_state_changed   = 0U;

typedef struct
{
    const char *sign;
    long        whole;
    long        frac;
} Mission_Fix1_t;

static Mission_Fix1_t Mission_SplitFloat1(float val)
{
    Mission_Fix1_t out;
    int32_t scaled = (int32_t)(val * 10.0f + ((val >= 0.0f) ? 0.5f : -0.5f));

    if (scaled < 0)
    {
        out.sign = "-";
        scaled   = -scaled;
    }
    else
    {
        out.sign = "";
    }

    out.whole = (long)(scaled / 10);
    out.frac  = (long)(scaled % 10);
    return out;
}
#endif

/* ======================== 底层工具函数 ======================== */

static float Mission_Fabs(float x)
{
    return (x < 0.0f) ? -x : x;
}

static float Mission_Wrap180(float deg)
{
    return MPU6050_AngleDiff(deg, 0.0f);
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

static uint8_t  s_arc_committed;
static uint8_t  s_main_entry;
static float    s_ret_axis_yaw     = 180.0f;
static uint32_t s_ret_ref_tick     = 0U;
static float    s_t3_align_dist_cm = 0.0f;
static uint8_t  s_t3_align_active  = 0U;
static uint32_t s_t3_align_tick    = 0U;
#if (MISSION_MAP_GUIDED_T1 != 0U)
static float    s_align0_best_abs_yaw;
static uint8_t  s_align0_imu_glitch;
#else
/* 只在任务一水平段及 R30 使用，重找线不丢失已经走过的里程。 */
static uint8_t s_scan_phase, s_rejoin_retry;
static uint32_t s_last_line_tick;
static float s_rejoin_dist, s_arc_diff;
#endif

/* 统一状态切换入口 */
static void Mission_EnterState(Mission_State_t next_state, uint32_t now)
{
#if (MISSION_MAP_GUIDED_T1 != 0U)
    if (next_state == MISSION_T1_ALIGN_0)
    {
        s_align0_best_abs_yaw = Mission_Fabs(MPU6050_AngleDiff(0.0f, Motion_GetYawWrapped()));
        s_align0_imu_glitch   = 0U;
    }
#else
    if (next_state == MISSION_T1_CROSS_GAP)
    {
        s_rejoin_retry = 0U;
        s_rejoin_dist = 0.0f;
    }
    if (next_state == MISSION_T1_ALIGN_0)
    {
        s_scan_phase = 0U;
    }
#endif
    if (next_state == MISSION_T1_ARC_TO_MAIN)
    {
        s_arc_committed = 0U;
#if (MISSION_MAP_GUIDED_T1 == 0U)
        s_arc_diff = 0.0f;
        s_last_line_tick = now;
#endif
    }
    /* 仅从弧后原地回正且全白时启用，直接从任务二起跑不带偏角。 */
    s_main_entry = (s_state == MISSION_T1_MERGE_MAIN && next_state == MISSION_T2_TO_MARK2 &&
                    Track_BlackCount() == 0U);
    s_state               = next_state;
    s_state_tick          = now;
    s_state_start_dist_cm = Encoder_GetDistanceCm();
    s_ret_sub_dist_cm     = s_state_start_dist_cm;
    s_ret_subphase        = 0U;
    s_ret_sub_tick        = now;
    s_t3_align_dist_cm    = s_state_start_dist_cm;
    s_t3_align_active     = 0U;
    s_t3_align_tick       = now;
    s_line_hit_cnt        = 0U;
    s_bar_hit_cnt         = 0U;
    s_mark1_last_tick     = now - MISSION_MARK1_WINDOW_MS;
    s_gap_white_cnt       = 0U;
    s_t3_last_dir         = 0;
    s_merge_phase         = 0U;
    s_merge_phase_tick    = now;
    s_merge_seek_dist_cm  = s_state_start_dist_cm;
    s_merge_hold_yaw      = 0.0f;
    s_merge_turn_start_yaw = 0.0f;
    s_merge_line_reanchored = 0U;
    s_narrow_cnt          = 0U;
    s_cross_rearmed       = 0U;
    Motion_ResetCurveLost();
    Motion_ResetSpeedPid();
    if (next_state == MISSION_T2_TO_MARK2)
    {
        Track_ResetState();
        PID_Reset();
    }
    if (next_state == MISSION_T2_TURN_BRANCH ||
        next_state == MISSION_T2_PENT_TURN ||
        next_state == MISSION_T2_TURN_BACK_BRANCH ||
        next_state == MISSION_T2_TURN_MAIN ||
        next_state == MISSION_T3_RING_ENTRY_TURN ||
        next_state == MISSION_T4_TURN_DIAG ||
        next_state == MISSION_T5_TURN_RETURN_ARC ||
        next_state == MISSION_T5_TURN_MAIN_180)
    {
        /* 转向前的短刹停不占用自转超时窗口。 */
        Motion_ResetTurn(now + MISSION_T1_GAP_BRAKE_MS);
    }
    else
    {
        Motion_ResetTurn(now);
    }

#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_LOG_ENABLE != 0U)
    s_log_state_changed = 1U;
#elif (MISSION_NO_VISION_MODE != 0U) && (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    {
        char buf[64];
        Mission_Fix2_t yaw_f  = Mission_SplitFloat2(Motion_GetYaw());
        Mission_Fix2_t dist_f = Mission_SplitFloat2(s_state_start_dist_cm);
        int len = snprintf(buf, sizeof(buf),
                           "[MIS] -> st=%u yaw=%s%ld.%02ld dist=%s%ld.%02ld cm\r\n",
                           (unsigned int)next_state,
                           yaw_f.sign, yaw_f.whole, yaw_f.frac,
                           dist_f.sign, dist_f.whole, dist_f.frac);
        Mission_UartSend(buf, len, sizeof(buf));
    }
#endif
}

#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_LOG_ENABLE != 0U)
static const char *s_t3_exit_reason = NULL;
#define MISSION_SET_T3_EXIT_REASON(reason) (s_t3_exit_reason = (reason))
/* 非阻塞串口日志：检查 USART3 空闲后通过中断发送一帧，绝不阻塞控制环路 */
static void Mission_LogStep(uint32_t now)
{
    uint8_t due = (s_log_state_changed != 0U ||
                   (uint32_t)(now - s_last_log_tick) >= MISSION_LOG_PERIOD_MS) ? 1U : 0U;

    if (due == 0U || huart3.gState != HAL_UART_STATE_READY)
    {
        return;
    }

    Mission_Fix1_t yaw_f  = Mission_SplitFloat1(Motion_GetYaw());
    Mission_Fix1_t dist_f = Mission_SplitFloat1(Mission_StateDistCm());
    int len;
    if (s_log_state_changed != 0U && s_t3_exit_reason != NULL)
    {
        len = snprintf(s_log_buf, sizeof(s_log_buf),
                       "[LOG %lu] st=%s mode=%s trk=%u%u%u%u%u yaw=%s%ld.%ld d=%s%ld.%ld by=%s\r\n",
                       (unsigned long)now,
                       Mission_StateName(s_state),
                       Motion_GetModeName(),
                       (unsigned int)Track_IsSensorBlackFiltered(0U),
                       (unsigned int)Track_IsSensorBlackFiltered(1U),
                       (unsigned int)Track_IsSensorBlackFiltered(2U),
                       (unsigned int)Track_IsSensorBlackFiltered(3U),
                       (unsigned int)Track_IsSensorBlackFiltered(4U),
                       yaw_f.sign, yaw_f.whole, yaw_f.frac,
                       dist_f.sign, dist_f.whole, dist_f.frac,
                       s_t3_exit_reason);
    }
    else
    {
        len = snprintf(s_log_buf, sizeof(s_log_buf),
                       "[LOG %lu] st=%s mode=%s trk=%u%u%u%u%u yaw=%s%ld.%ld d=%s%ld.%ld\r\n",
                       (unsigned long)now,
                       Mission_StateName(s_state),
                       Motion_GetModeName(),
                       (unsigned int)Track_IsSensorBlackFiltered(0U),
                       (unsigned int)Track_IsSensorBlackFiltered(1U),
                       (unsigned int)Track_IsSensorBlackFiltered(2U),
                       (unsigned int)Track_IsSensorBlackFiltered(3U),
                       (unsigned int)Track_IsSensorBlackFiltered(4U),
                       yaw_f.sign, yaw_f.whole, yaw_f.frac,
                       dist_f.sign, dist_f.whole, dist_f.frac);
    }
    if (len > 0)
    {
        uint16_t tx_len = (len < (int)sizeof(s_log_buf))
                          ? (uint16_t)len
                          : (uint16_t)(sizeof(s_log_buf) - 1U);
        if (HAL_UART_Transmit_IT(&huart3, (uint8_t *)s_log_buf, tx_len) == HAL_OK)
        {
            s_last_log_tick     = now;
            if (s_log_state_changed != 0U)
            {
                s_t3_exit_reason = NULL;
            }
            s_log_state_changed = 0U;
        }
    }
}
#else
#define MISSION_SET_T3_EXIT_REASON(reason) ((void)(reason))
#endif

/* 横线/路口重武装（1 ms 节拍）：需先连续 60 ms 脱离宽横线（0..2 路压黑，兼容细黑线落入探头缝隙呈全白）才允许触发下一次横线/路口 */
static void Mission_UpdateCrossRearm(uint8_t track_tick)
{
    if (track_tick != 0U && s_cross_rearmed == 0U)
    {
        uint8_t cnt = Track_BlackCount();

        if (cnt <= 2U)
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

/* 首横线斜着掠过探头时，左右两侧可能先后见黑。每路保留最近几毫秒的命中位，
 * 仅统计至少两路同时压黑的采样，避免把普通单路循迹扫过的轨迹拼成横线。 */
static uint8_t Mission_CheckThinMark1(float dist, uint32_t now)
{
    uint32_t dt = now - s_mark1_last_tick;
    uint8_t sample[5];
    uint8_t count = 0U;
    uint8_t confirmed = 0U;
    uint8_t mask = 0U;

    if (Mission_Fabs(dist - MISSION_DIST_START_TO_MARK1_CM) > MISSION_MARK1_WINDOW_CM)
    {
        s_mark1_last_tick = now - MISSION_MARK1_WINDOW_MS;
        return 0U;
    }

    s_mark1_last_tick = now;
    for (uint8_t i = 0U; i < 5U; ++i)
    {
        sample[i] = Track_IsSensorBlack(i);
        count += sample[i];
    }

    for (uint8_t i = 0U; i < 5U; ++i)
    {
        /* 按实际时间移位，采样间断或状态刚切换时丢弃窗口外的旧命中。 */
        uint32_t hits = (dt >= MISSION_MARK1_WINDOW_MS) ? 0U : ((uint32_t)s_mark1_history[i] << dt);
        hits = (hits | ((count >= 2U) ? sample[i] : 0U)) & ((1U << MISSION_MARK1_WINDOW_MS) - 1U);
        s_mark1_history[i] = (uint8_t)hits;
        if ((hits & (hits - 1U)) != 0U) /* 至少两个不同采样时刻见黑 */
        {
            ++confirmed;
            mask |= (uint8_t)(1U << i);
        }
    }

    /* 至少包含 S0/S1 和 S3/S4 各一路，排除单侧连续三路压黑。 */
    return (confirmed >= 3U && (mask & 0x03U) && (mask & 0x18U)) ? 1U : 0U;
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

/* ======================== 7 个阶段执行函数 ======================== */

/* 阶段 0：校准完成等待发车 */
static void Mission_RunInitCalib(uint32_t now, uint32_t elapsed)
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
#if (MISSION_START_AT_T2_CROSS != 0U)
        s_d2 = MISSION_FALLBACK_D2;
        Mission_EnterState(MISSION_T2_TO_CROSS, now);
#elif (MISSION_START_AT_TASK3 != 0U)
        s_d3        = MISSION_FALLBACK_D3;
        s_exit_node = Mission_GetRingForwardPlan(s_d3)->exit_node;
        Mission_EnterState(MISSION_T3_TO_RING_ENTRY, now);
#elif (MISSION_START_AT_TASK2 != 0U)
        Mission_EnterState(MISSION_T2_TO_MARK2, now);
#else
        Mission_EnterState(MISSION_T1_TO_MARK1, now);
#endif
    }
}

/* 任务三地图主导控制：IMU 航向闭环为主，见窄线轻柔灰度纠偏，全白时查询循迹历史方向温和找线。
 * curve_dir: 0=直道/斜线，+1=逆时针圆弧，-1=顺时针圆弧（用于叠加曲率前馈与无历史时的向内兜底）。 */
static void Mission_DriveTask3Map(float target_yaw,
                                  float speed_cms,
                                  uint8_t allow_history_search,
                                  int8_t curve_dir,
                                  Motion_Mode_t mode)
{
    uint8_t cnt     = Track_BlackCount();
    uint8_t narrow  = (Lost_Flag == 0U && cnt >= 1U && cnt <= 2U) ? 1U : 0U;
    float   yaw_err = MPU6050_AngleDiff(target_yaw, Motion_GetYawWrapped());
    float   gz      = (Motion_IsImuOnline() != 0U) ? Motion_GetGyroZ() : 0.0f;
    float   ff_diff = (float)curve_dir * MISSION_T3_ARC_FF_CMS;
    float   diff;

    if (narrow != 0U)
    {
        if (Track_Error > 0)
        {
            s_t3_last_dir = 1;
        }
        else if (Track_Error < 0)
        {
            s_t3_last_dir = -1;
        }
        else
        {
            s_t3_last_dir = 0;
        }

        float yaw_band = (curve_dir != 0) ? MISSION_T3_ARC_YAW_BAND_DEG : MISSION_T2_MAIN_YAW_BAND_DEG;
        yaw_err -= Mission_ClampF(yaw_err, -yaw_band, yaw_band);
    }

    diff = Mission_ClampF(ff_diff + (0.45f * yaw_err) - (0.04f * gz), -10.0f, 10.0f);

    if (narrow != 0U)
    {
        float trk_trim = Mission_ClampF((float)Track_Error * MISSION_T3_TRACK_KP,
                                        -MISSION_T3_TRACK_MAX_CMS,
                                        MISSION_T3_TRACK_MAX_CMS);
        diff = Mission_ClampF(diff + trk_trim, -10.0f, 10.0f);
    }
    else if (allow_history_search != 0U && cnt == 0U)
    {
        /* 全白丢线：按本段循迹历史方向往对应侧找线；若圆弧段尚未见过线则向圆心方向找线。 */
        int8_t search_dir = (s_t3_last_dir != 0) ? s_t3_last_dir : curve_dir;
        if (search_dir != 0)
        {
            float signed_dev = (float)search_dir * (-yaw_err);
            if (signed_dev < MISSION_T3_LOST_MAX_YAW_DEG)
            {
                diff = Mission_ClampF(diff + ((float)search_dir * MISSION_T3_LOST_SEARCH_CMS),
                                      -10.0f, 10.0f);
                mode = MOTION_MODE_RECOVER;
            }
        }
    }

    float left_cms  = Mission_ClampF(speed_cms - diff, 1.5f, 22.0f);
    float right_cms = Mission_ClampF(speed_cms + diff, 1.5f, 22.0f);
    Motion_SetTargetSpeed(left_cms, right_cms);
    Motion_SetMode(mode);
}

/* 任务三/五圆弧纯灰度主导循迹：不让 IMU 与灰度抢方向，支持偏心对黑（S1=+4.0f / S3=-4.0f）。 */
static void Mission_TrackTask3Arc(int8_t arc_dir, float speed_cms, float target_err)
{
    if (Lost_Flag != 0U)
    {
        int8_t recover_dir = (s_t3_last_dir != 0) ? s_t3_last_dir : arc_dir;
        float  outer       = MISSION_T3_ARC_RECOVER_OUTER_CMS;

        Motion_SetTargetSpeed((recover_dir < 0) ? outer : 0.0f,
                              (recover_dir > 0) ? outer : 0.0f);
        Motion_SetMode(MOTION_MODE_RECOVER);
        return;
    }

    float ctrl_err = (float)Track_Error - target_err;

    if (ctrl_err > 0.0f)
    {
        s_t3_last_dir = 1;
    }
    else if (ctrl_err < 0.0f)
    {
        s_t3_last_dir = -1;
    }
    else
    {
        s_t3_last_dir = 0;
    }

    float diff = Mission_ClampF(((float)arc_dir * 1.5f) + (MISSION_T3_ARC_TRACK_KP * ctrl_err),
                                -speed_cms, speed_cms);
    Motion_SetTargetSpeed(speed_cms - diff, speed_cms + diff);
    Motion_SetMode(MOTION_MODE_CURVE);
}

/* 任务五返程中轴直道控制：1..2 路窄线纯灰度循迹（居中走稳时低通更新中轴基准航向），
 * 压宽黑带（≥3 路）或全白丢线时屏蔽灰度，纯 IMU 锁 ref_yaw 笔直冲过。 */
static void Mission_TrackReturnStraight(float ref_yaw, float speed_cms, uint8_t update_ref_yaw)
{
    uint8_t cnt    = Track_BlackCount();
    uint8_t narrow = (Lost_Flag == 0U && cnt >= 1U && cnt <= 2U) ? 1U : 0U;

    if (narrow != 0U)
    {
        float gz = (Motion_IsImuOnline() != 0U) ? Motion_GetGyroZ() : 0.0f;
        float diff = Mission_ClampF(((float)Track_Error * MISSION_T5_RET_TRACK_KP) - (0.04f * gz),
                                    -MISSION_T5_RET_TRACK_MAX_CMS,
                                    MISSION_T5_RET_TRACK_MAX_CMS);
        float left_cms  = Mission_ClampF(speed_cms - diff, 1.5f, 22.0f);
        float right_cms = Mission_ClampF(speed_cms + diff, 1.5f, 22.0f);

        Motion_SetTargetSpeed(left_cms, right_cms);
        Motion_SetMode(MOTION_MODE_STRAIGHT);

        if (update_ref_yaw != 0U &&
            cnt == 1U &&
            Track_IsSensorBlack(2U) != 0U &&
            Mission_Fabs(gz) <= MISSION_T5_RET_REF_MAX_GZ_DPS)
        {
            uint32_t now = HAL_GetTick();

            if ((uint32_t)(now - s_ret_ref_tick) >= 10U)
            {
                float err = MPU6050_AngleDiff(Motion_GetYawWrapped(), s_ret_axis_yaw);

                s_ret_ref_tick = now;
                s_ret_axis_yaw = MPU6050_AngleDiff(s_ret_axis_yaw + (MISSION_T5_RET_REF_ALPHA * err), 0.0f);
            }
        }
    }
    else
    {
        Motion_DriveHeadingSpeed(ref_yaw, speed_cms);
    }
}

/* 主直道见窄线优先回中，进缝全白和横带只保向。其余地图段仍用轻微灰度修正。 */
static void Mission_DriveMapHeading(float target_yaw, float speed_cms, uint8_t use_light_track)
{
    uint8_t cnt = Track_BlackCount();
    uint8_t narrow = (use_light_track != 0U && Lost_Flag == 0U && cnt >= 1U && cnt <= 2U);
    uint8_t main_line = (s_state == MISSION_T1_TO_MARK1 ||
                         s_state == MISSION_T2_TO_MARK2 || s_state == MISSION_T2_TO_CROSS ||
                         s_state == MISSION_T2_CROSS_ALIGN);

    if (s_main_entry != 0U)
    {
        if (narrow || Mission_StateDistCm() >= MISSION_T2_MAIN_ENTRY_CM)
        {
            s_main_entry = 0U;
        }
        else if (cnt == 0U)
        {
            target_yaw += (s_d1 == 2U) ? MISSION_T2_MAIN_ENTRY_YAW_DEG : -MISSION_T2_MAIN_ENTRY_YAW_DEG;
        }
    }

    float yaw_err = MPU6050_AngleDiff(target_yaw, Motion_GetYawWrapped());
    float gz = (Motion_IsImuOnline() != 0U) ? Motion_GetGyroZ() : 0.0f;
    if (main_line && narrow)
    {
        yaw_err -= Mission_ClampF(yaw_err, -MISSION_T2_MAIN_YAW_BAND_DEG, MISSION_T2_MAIN_YAW_BAND_DEG);
    }
    float diff = Mission_ClampF((0.45f * yaw_err) - (0.04f * gz), -8.0f, 8.0f);
    if (narrow)
    {
        float gain = main_line ? MISSION_T2_MAIN_TRACK_KP : 0.7f;
        float limit = main_line ? MISSION_T2_MAIN_TRACK_MAX_CMS : MISSION_MAP_LIGHT_TRACK_MAX_CMS;
        float trk_trim = Mission_ClampF((float)Track_Error * gain, -limit, limit);
        diff = Mission_ClampF(diff + trk_trim, -8.0f, 8.0f);
    }

    float left_cms  = Mission_ClampF(speed_cms - diff, 1.5f, 22.0f);
    float right_cms = Mission_ClampF(speed_cms + diff, 1.5f, 22.0f);
    Motion_SetTargetSpeed(left_cms, right_cms);
    Motion_SetMode((s_state == MISSION_T2_CROSS_ALIGN) ? MOTION_MODE_HEADING : MOTION_MODE_STRAIGHT);
}

#if (MISSION_MAP_GUIDED_T1 != 0U)
/* R30 有线时叠加沿弯道方向的曲率前馈与滤波灰度纠偏，丢线时按已知弯向刹住内轮找线。 */
static void Mission_TrackR30Arc(int8_t dir, float turn)
{
    uint8_t slow = (turn >= MISSION_T1_ARC_SLOW_YAW_DEG);
    if (Lost_Flag != 0U)
    {
        float outer = slow ? MISSION_T1_ARC_SLOW_OUTER_CMS : MISSION_T1_ARC_RECOVER_OUTER_CMS;
        Motion_SetTargetSpeed((dir < 0) ? outer : 0.0f, (dir > 0) ? outer : 0.0f);
        Motion_SetMode(MOTION_MODE_RECOVER);
        return;
    }

    float speed   = slow ? MISSION_T1_ARC_SLOW_CMS : MISSION_T1_ARC_SPEED_CMS;
    float ff_diff = slow ? MISSION_T1_ARC_SLOW_FF_DIFF_CMS : MISSION_T1_ARC_FF_DIFF_CMS;
    /* S0/S1 压黑时误差为正，左慢右快向左纠偏；S3/S4 压黑时向右纠偏。
     * 叠加沿弯道方向的前馈差速：d1==2(dir=-1 右弯)左快右慢，d1==3(dir=+1 左弯)左慢右快。 */
    float diff = Mission_ClampF(((float)dir * ff_diff) +
                                (MISSION_T1_ARC_TRACK_KP * (float)Track_Error),
                                -speed, speed);
    Motion_SetTargetSpeed(speed - diff, speed + diff);
    Motion_SetMode(MOTION_MODE_CURVE);
}
#else
/* 运动中即捕即切：先平滑回正 0°，回正阶段必须先转到 |yaw| <= 8° 才允许 S1/S2/S3 捕线切入；
 * 若回正到 0° 后仍未捕线，才做 ±20° 小幅往返搜线，且扫线过程仅在 |yaw| <= 14° 内允许捕获，
 * 避免车身歪着大角度斜冲出赛道；搜线超时或扫完回正后降级切入 MISSION_T1_ARC_TO_MAIN。 */
static void Mission_SearchHorizontal(uint32_t now, uint32_t elapsed, uint8_t track_tick)
{
    float abs_yaw = Mission_Fabs(Motion_GetYawWrapped());
    float capture_yaw = (s_scan_phase == 0U) ? MISSION_T1_CAPTURE_DEG
                                             : MISSION_T1_SCAN_CAPTURE_DEG;
    uint8_t black_cnt = Track_BlackCount();
    uint8_t center_hit = (Track_IsSensorBlack(1U) != 0U ||
                          Track_IsSensorBlack(2U) != 0U ||
                          Track_IsSensorBlack(3U) != 0U) ? 1U : 0U;
    uint8_t capture_ok = (abs_yaw <= capture_yaw &&
                          center_hit != 0U && black_cnt <= 3U) ? 1U : 0U;
    float first = (s_d1 == 2U) ? -MISSION_T1_SCAN_DEG : MISSION_T1_SCAN_DEG;
    float target;

    Track_ClearCrossFlag();

    if (track_tick != 0U)
    {
        if (capture_ok != 0U)
        {
            if (++s_line_hit_cnt >= MISSION_T1_CAPTURE_MS)
            {
                Motion_StopAll();
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
                return;
            }
        }
        else
        {
            s_line_hit_cnt = 0U;
        }
    }

    if (elapsed >= MISSION_T1_SEARCH_MS || !MPU6050_IsOnline(60U))
    {
        Motion_StopAll();
        Track_ResetState();
        PID_Reset();
        Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
        return;
    }

    /* 刚进入时车身已在 ±8° 内且中三路见黑：原地等待计满 4 ms 无缝切入，不启动摆头。 */
    if (s_scan_phase == 0U && abs_yaw <= MISSION_ALIGN0_EARLY_YAW_DEG && capture_ok != 0U)
    {
        Motion_StopAll();
        return;
    }

    if (s_scan_phase == 0U || s_scan_phase >= 3U)
    {
        target = 0.0f;
    }
    else if (s_scan_phase == 1U)
    {
        target = first;
    }
    else
    {
        target = -first;
    }

    if (Motion_TurnToHeadingCore(target, MISSION_MERGE_TURN_PWM, now))
    {
        if (s_scan_phase >= 3U)
        {
            Track_ResetState();
            PID_Reset();
            Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
            return;
        }
        ++s_scan_phase;
        Motion_ResetTurn(now);
    }
}

/* R30 前馈只作用于任务一；正差速为左转。以目标角速度而非零角速度作阻尼参考。 */
static void Mission_FollowR30(int8_t dir, float speed, uint8_t track_tick)
{
    Motion_SetMode((Lost_Flag != 0U) ? MOTION_MODE_RECOVER : MOTION_MODE_CURVE);
    if (!track_tick) return;
    float diff;
    if (Lost_Flag != 0U)
    {
        /* 已入弯丢线：保持不倒车并明显向弯心拐弯找线（内轮 >= 1.5 cm/s，外轮 16.5 cm/s）。 */
        speed = 9.5f;
        diff = 7.0f * (float)dir;
    }
    else
    {
        float desired_rate = (float)dir * speed * (57.29578f / 30.0f);
        float error = (Track_BlackCount() >= 3U) ? 0.0f : (float)Track_Error;
        diff = (float)dir * MISSION_T1_ARC_DIFF_CMS * (speed / MISSION_SPEED_ARC_CMS)
               + 1.15f * error + 0.035f * (desired_rate - Motion_GetGyroZ());
        if (diff > 9.5f) diff = 9.5f;
        if (diff < -9.5f) diff = -9.5f;
    }
    s_arc_diff += 0.2f * (diff - s_arc_diff);
    float left_cms  = speed - s_arc_diff;
    float right_cms = speed + s_arc_diff;
    if (left_cms < 1.5f)  left_cms  = 1.5f;
    if (right_cms < 1.5f) right_cms = 1.5f;
    if (left_cms > 21.0f)  left_cms  = 21.0f;
    if (right_cms > 21.0f) right_cms = 21.0f;
    Motion_SetTargetSpeed(left_cms, right_cms);
}
#endif

/* 阶段 1：1 号识别 + 45° 空白穿越 + 2/3 号水平段与 R30 圆弧汇回主路 */
static void Mission_RunTask1_GapAndArc(uint32_t now,
                                       uint32_t elapsed,
                                       float dist,
                                       uint8_t track_tick,
                                       uint8_t track_updated)
{
    switch (s_state)
    {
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
                if (mark1_hit == 0U && track_tick != 0U)
                {
                    mark1_hit = Mission_CheckThinMark1(dist, now);
                }
            }

            if (mark1_hit != 0U ||
                dist >= (MISSION_DIST_START_TO_MARK1_CM + 20.0f) ||
                elapsed >= (MISSION_CM_TO_MS(65.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Mission_StartRecog(1U, MISSION_T1_RECOG_D1, now);
                break;
            }

#if (MISSION_MAP_GUIDED_T1 != 0U)
            Mission_DriveMapHeading(0.0f, MISSION_SPEED_STRAIGHT_CMS, 1U);
#else
            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
#endif
            break;
        }

        case MISSION_T1_RECOG_D1:
        {
            Track_ClearCrossFlag();
            if (Mission_StepRecog(1U, Mission_FallbackD1(), &s_d1, now) != 0U)
            {
                MPU6050_ResetYaw(0.0f);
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

#if (MISSION_MAP_GUIDED_T1 != 0U)
            Mission_DriveMapHeading(0.0f, MISSION_SPEED_STRAIGHT_CMS, 1U);
#else
            Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_STRAIGHT_CMS);
#endif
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
                /* 刹停时间不占用自转超时窗口。 */
                Motion_ResetTurn(now + MISSION_T1_GAP_BRAKE_MS);
            }
            break;
        }

        case MISSION_T1_TURN_45:
        {
            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                break;
            }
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
                /* 未确认见线，直接扫线，禁止追加盲走。 */
                Motion_StopAll();
                Mission_EnterState(MISSION_T1_ALIGN_0, now);
            }
            break;
        }

        case MISSION_T1_GAP_REJOIN_ADVANCE:
        {
            Track_ClearCrossFlag();
            if (dist >= MISSION_T1_REJOIN_CM || elapsed >= 1000U)
            {
                Motion_StopAll();
                Mission_LedSet(0U);
                Mission_EnterState(MISSION_T1_ALIGN_0, now);
            }
            else
            {
                Motion_DriveHeadingSpeed(s_target_yaw, MISSION_SPEED_ARC_SLOW_CMS);
            }
            break;
        }

        case MISSION_T1_ALIGN_0:
#if (MISSION_MAP_GUIDED_T1 != 0U)
        {
            float   cur_abs_yaw = Mission_Fabs(MPU6050_AngleDiff(0.0f, Motion_GetYawWrapped()));
            uint8_t turn_done;

            Track_ClearCrossFlag();

            /* 不依赖 IMU 角度门槛：转满 180 ms 避开起步瞬间后，中灯 S2 一压到 2/3 号水平线立刻停转归零并切入 */
            if (elapsed >= 180U && Track_IsSensorBlack(2U) != 0U)
            {
                Motion_StopAll();
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
                break;
            }

            if (cur_abs_yaw < s_align0_best_abs_yaw)
            {
                s_align0_best_abs_yaw = cur_abs_yaw;
            }
            else if (cur_abs_yaw > (s_align0_best_abs_yaw + MISSION_T1_ALIGN0_REV_GLITCH_DEG))
            {
                s_align0_imu_glitch = 1U;
            }

            if (elapsed >= MISSION_T1_ALIGN0_TIMEOUT_MS ||
                (s_align0_imu_glitch != 0U && elapsed >= MISSION_T1_ALIGN0_FALLBACK_MS))
            {
                Motion_StopAll();
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
                break;
            }

            turn_done = Motion_TurnToHeadingCore(0.0f, MISSION_TURN_MAX_PWM, now);
            if (turn_done != 0U ||
                (s_align0_imu_glitch == 0U &&
                 cur_abs_yaw <= 5.0f &&
                 Mission_Fabs(Motion_GetGyroZ()) <= 15.0f))
            {
                Motion_StopAll();
                if (s_align0_imu_glitch != 0U)
                {
                    MPU6050_ResetYaw(0.0f);
                }
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T1_ARC_TO_MAIN, now);
            }
            break;
        }
#else
            Mission_SearchHorizontal(now, elapsed, track_tick);
            break;
#endif

        case MISSION_T1_ARC_TO_MAIN:
#if (MISSION_MAP_GUIDED_T1 != 0U)
        {
            int8_t dir = (s_d1 == 2U) ? -1 : 1;

            Track_ClearCrossFlag();

#if (MISSION_STOP_AFTER_TASK1 != 0U)
            if (dist >= 35.0f || elapsed >= MISSION_T1_ARC_TIMEOUT_MS || dist >= 110.0f)
            {
                Motion_StopAll();
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }
#else
            if (elapsed >= MISSION_T1_ARC_TIMEOUT_MS)
            {
                Motion_StopAll();
                Mission_EnterState(MISSION_T1_MERGE_MAIN, now);
                break;
            }
#endif

            if (s_arc_committed == 0U && dist < MISSION_MAP_T1_HORIZ_CM)
            {
                if (dist >= MISSION_MAP_T1_HORIZ_MIN_CM &&
                    Track_BlackCount() != 0U &&
                    Lost_Flag == 0U &&
                    ((int16_t)dir * (int16_t)Track_Error) >= 2)
                {
                    s_arc_committed = 1U;
                }
                else
                {
                    s_bar_hit_cnt = 0U;
                    if (Track_BlackCount() != 0U && Lost_Flag == 0U)
                    {
                        Motion_FollowSolidWithFallbackSpeed(0.0f, track_updated, MISSION_SPEED_ARC_CMS);
                    }
                    else
                    {
                        Motion_DriveHeadingSpeed(0.0f, MISSION_SPEED_ARC_CMS);
                    }
                    break;
                }
            }
            s_arc_committed = 1U;

            /* 航向仅决定末段降速和出弧，弧线仍由灰度控制。 */
            float turn = (float)dir * Motion_GetYawWrapped();
#if (MISSION_STOP_AFTER_TASK1 == 0U)
            if (turn < MISSION_T1_ARC_T_MIN_YAW_DEG)
            {
                s_bar_hit_cnt = 0U;
            }
            else if (track_tick != 0U)
            {
                uint8_t s0 = Track_IsSensorBlackFiltered(0U);
                uint8_t s1 = Track_IsSensorBlackFiltered(1U);
                uint8_t s3 = Track_IsSensorBlackFiltered(3U);
                uint8_t s4 = Track_IsSensorBlackFiltered(4U);
                uint8_t split_hit = (dist >= 16.0f &&
                                     ((s0 != 0U && (s3 != 0U || s4 != 0U)) ||
                                      (s4 != 0U && s1 != 0U))) ? 1U : 0U;
                uint8_t t_hit = (Track_BlackCount() >= MISSION_T1_ARC_T_BLACK_MIN ||
                                 split_hit != 0U) ? 1U : 0U;

                s_bar_hit_cnt = (t_hit != 0U) ? (uint8_t)(s_bar_hit_cnt + 1U) : 0U;
            }

            if (turn >= MISSION_T1_ARC_EXIT_YAW_DEG || s_bar_hit_cnt >= MISSION_T1_ARC_T_HITS)
            {
                Motion_StopAll();
                Mission_EnterState(MISSION_T1_MERGE_MAIN, now);
                break;
            }
#endif
            Mission_TrackR30Arc(dir, turn);
            break;
        }
#else
        {
            int8_t dir = (s_d1 == 2U) ? -1 : 1;
            float turn = dir * Motion_GetYawWrapped();
            uint8_t cnt = Track_BlackCount();
            dist += s_rejoin_dist;

            if (track_tick && cnt != 0U && !Lost_Flag)
            {
                s_last_line_tick = now;
            }
            uint32_t white_ms = now - s_last_line_tick;

#if (MISSION_STOP_AFTER_TASK1 != 0U)
            if (dist >= 35.0f || elapsed >= MISSION_T1_ARC_TIMEOUT_MS || dist >= 110.0f)
            {
                Motion_StopAll();
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }
#else
            if (elapsed >= MISSION_T1_ARC_TIMEOUT_MS || dist >= 110.0f)
            {
                Motion_StopAll();
                Mission_EnterState(MISSION_T1_MERGE_MAIN, now);
                break;
            }

            /* 汇入必须同时有实际弧段里程和正确方向的转角，扫线角度不能充当弧长。 */
            if (s_arc_committed && dist >= MISSION_T1_MERGE_MIN_CM &&
                turn >= MISSION_ARC_MERGE_YAW_DEG)
            {
                if (track_tick)
                {
                    s_bar_hit_cnt = cnt >= 3U ? (uint8_t)(s_bar_hit_cnt + 1U) : 0U;
                }
                if (s_bar_hit_cnt >= 2U ||
                    (turn >= MISSION_ARC_FORCE_YAW_DEG && dist >= MISSION_T1_MERGE_FORCE_CM &&
                     ((cnt != 0U && !Lost_Flag) || turn >= 78.0f)))
                {
                    Motion_StopAll();
                    Mission_EnterState(MISSION_T1_MERGE_MAIN, now);
                    break;
                }
            }
            else
            {
                s_bar_hit_cnt = 0U;
            }
#endif
            Track_ClearCrossFlag();

            /* 直线末段先降速，侧灯或偏航佐证后锁定弯向；探头抵达弧起点或已明显入弯也主动给曲率。 */
            uint8_t ready = dist >= MISSION_T1_ARC_PREP_CM;
            if (track_tick)
            {
                if (ready && !Lost_Flag && dir * Track_Error >= 2)
                {
                    if (s_line_hit_cnt < 8U) ++s_line_hit_cnt;
                }
                else
                {
                    s_line_hit_cnt = 0U;
                }
            }
            if ((ready && !Lost_Flag && (s_line_hit_cnt >= 8U || turn >= 6.0f)) ||
                (dist >= 12.0f && !Lost_Flag && dir * Track_Error >= 4 && turn >= 5.0f) ||
                dist >= MISSION_T1_ARC_FEED_CM ||
                (!Lost_Flag && turn >= 20.0f))
            {
                s_arc_committed = 1U;
            }

            if (s_arc_committed)
            {
                float speed = turn >= MISSION_ARC_SLOW_YAW_DEG ?
                              MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS;
                Mission_FollowR30(dir, speed, track_tick);
            }
            else if (ready && Lost_Flag)
            {
                /* 预备段的短白只做轻量探弯，重新见线即可恢复普通循迹。 */
                float probe = 1.6f * dir;
                Motion_SetTargetSpeed(MISSION_SPEED_ARC_SLOW_CMS - probe,
                                      MISSION_SPEED_ARC_SLOW_CMS + probe);
                Motion_SetMode(MOTION_MODE_RECOVER);
            }
            else if (white_ms >= MISSION_T1_RETRY_WHITE_MS && s_rejoin_retry == 0U)
            {
                Motion_StopAll();
                s_rejoin_retry = 1U;
                s_rejoin_dist = dist;
                Mission_EnterState(MISSION_T1_ALIGN_0, now);
            }
            else if (Lost_Flag != 0U)
            {
                /* 尚未进入 R30 圆弧的 2 号水平段丢线：保持 0° 航向慢速直行找线，
                 * 禁止落入 Motion_FollowSolidSpeed 触发无航向保底大差速原地打圈。 */
                Motion_DriveHeadingSpeed(0.0f, MISSION_SPEED_ARC_SLOW_CMS);
            }
            else
            {
                float speed = (elapsed < MISSION_SOFT_TAKEOVER_MS || dist < 6.0f) ?
                              MISSION_SPEED_ARC_SLOW_CMS :
                              (ready ? MISSION_SPEED_ARC_CMS : MISSION_SPEED_STRAIGHT_CMS);
                /* 短白保留角速度阻尼，不强制拉回 0°。 */
                if (dist < 12.0f && cnt == 1U && MiddleSensor == 0 &&
                    Track_ReadMiddleSensor() == 0U && Mission_Fabs(turn) > 6.0f)
                {
                    /* 接线时车身可能仍有夹角，仅在 S2 在线时缓慢消除夹角。
                     * 探头一旦偏离中线，立即把横向控制交还灰度。 */
                    float trim = -0.12f * Motion_GetYawWrapped();
                    if (trim > 3.0f) trim = 3.0f;
                    if (trim < -3.0f) trim = -3.0f;
                    Motion_SetTargetSpeed(MISSION_SPEED_ARC_SLOW_CMS - trim,
                                          MISSION_SPEED_ARC_SLOW_CMS + trim);
                    Motion_SetMode(MOTION_MODE_STRAIGHT);
                }
                else
                {
                    Motion_FollowSolidSpeed(track_updated, speed);
                }
            }
            break;
        }
#endif

        case MISSION_T1_MERGE_MAIN:
        {
            int8_t dir = (s_d1 == 2U) ? -1 : 1;

            Track_ClearCrossFlag();

            if (s_merge_phase == 0U)
            {
                /* Phase 0：见 T 口/出弧后立即刹停停稳，停稳瞬间锁相对朝向并重置前移起点 */
                Motion_StopAll();
                if (elapsed >= MISSION_T1_MERGE_SETTLE_MS)
                {
                    s_merge_hold_yaw     = Motion_GetYawWrapped();
                    s_merge_seek_dist_cm = Encoder_GetDistanceCm();
                    s_merge_phase        = 1U;
                    s_merge_phase_tick   = now;
                }
                break;
            }

            if (s_merge_phase == 1U)
            {
                /* Phase 1：沿停稳相对朝向纯 IMU 低速前移，把后轮轴心压上主线 */
                Motion_DriveHeadingSpeed(s_merge_hold_yaw, MISSION_T1_MERGE_PIVOT_SPEED_CMS);

                /* 84° 兜底提前出弧时探头尚未压到主线：Phase 1 首次见横线时重新锚定前移起点（仅一次） */
                if (s_merge_line_reanchored == 0U && Track_BlackCount() >= 3U)
                {
                    s_merge_seek_dist_cm    = Encoder_GetDistanceCm();
                    s_merge_line_reanchored = 1U;
                }

                if ((Encoder_GetDistanceCm() - s_merge_seek_dist_cm) >= MISSION_T1_MERGE_PIVOT_ADVANCE_CM ||
                    (uint32_t)(now - s_merge_phase_tick) >= 1200U)
                {
                    Motion_StopAll();
                    s_merge_phase      = 2U;
                    s_merge_phase_tick = now;
                }
                break;
            }

            if (s_merge_phase == 2U)
            {
                /* Phase 2：轴心到位后短刹停稳，记录转向起始角并切入低速原地回正 */
                Motion_StopAll();
                if ((uint32_t)(now - s_merge_phase_tick) >= MISSION_T1_MERGE_SHORT_BRAKE_MS)
                {
                    s_merge_turn_start_yaw = Motion_GetYawWrapped();
                    s_merge_phase          = 3U;
                    s_merge_phase_tick     = now;
                    Motion_ResetTurn(now);
                }
                break;
            }

            /* Phase 3：低速原地转 + 38° 安全避让窗 + S2 见黑即停 + 宽兜底角 */
            {
                float    fallback_target_yaw = -(float)dir * MISSION_T1_MERGE_FALLBACK_EXTRA_DEG;
                float    turned_deg          = Mission_Fabs(MPU6050_AngleDiff(Motion_GetYawWrapped(),
                                                                              s_merge_turn_start_yaw));
                uint32_t turn_elapsed        = (uint32_t)(now - s_merge_phase_tick);
                uint8_t  line_stop           = (turned_deg >= MISSION_T1_MERGE_SAFE_AVOID_DEG &&
                                                Track_IsSensorBlackFiltered(2U) != 0U) ? 1U : 0U;

                if (line_stop != 0U ||
                    turn_elapsed >= MISSION_T1_MERGE_ALIGN_TIMEOUT_MS ||
                    Motion_TurnToHeadingCore(fallback_target_yaw, MISSION_MERGE_TURN_PWM, now) != 0U)
                {
                    Motion_StopAll();
                    Track_ResetState();
                    PID_Reset();
                    Mission_EnterState(MISSION_T2_TO_MARK2, now);
                }
            }
            break;
        }

        default:
            break;
    }
}

/* 只在首边对准后初始化，过弯和找线都不重置本圈的航向与里程。 */
typedef struct
{
    float    prev_yaw_deg;
    float    cum_yaw_deg;
    float    last_line_cum_deg;
    uint32_t last_line_tick;
    float    advance_start_cm;
    float    last_corner_dist_cm;
    uint8_t  spinning;
    uint8_t  corners_done;
} PentLoop_t;

static PentLoop_t s_pent;

static void Mission_PentFault(uint32_t now)
{
    Motion_StopAll();
    Mission_EnterState(MISSION_T2_PENT_FAULT, now);
}

/* 每个灰度新帧运行一次，左右两侧同时压黑时直穿分叉，避免沿用横带上的旧误差。 */
static void Mission_FollowPentagon(uint32_t now, uint32_t elapsed, float dist)
{
    const float dir = (s_d2 == 4U) ? 1.0f : -1.0f;
    const float speed = MISSION_PENT_SPEED_CMS;
    float cur_yaw = Motion_GetYawWrapped();
    uint8_t left = Track_IsSensorBlackFiltered(0U) || Track_IsSensorBlackFiltered(1U);
    uint8_t right = Track_IsSensorBlackFiltered(3U) || Track_IsSensorBlackFiltered(4U);
    uint8_t line_seen = !Lost_Flag && (left || Track_IsSensorBlackFiltered(2U) || right);

    Track_ClearCrossFlag();
    s_pent.cum_yaw_deg += MPU6050_AngleDiff(cur_yaw, s_pent.prev_yaw_deg);
    s_pent.prev_yaw_deg = cur_yaw;
    float loop_turn_deg = dir * s_pent.cum_yaw_deg;
    float lost_turn_deg = Mission_Fabs(s_pent.cum_yaw_deg - s_pent.last_line_cum_deg);
    uint32_t white_ms = now - s_pent.last_line_tick;

    if (!Motion_IsImuOnline() || !MPU6050_IsOnline(MISSION_PENT_IMU_STALE_MS) ||
        elapsed >= MISSION_PENT_LOOP_TIMEOUT_MS || dist >= MISSION_PENT_LOOP_MAX_CM ||
        (!line_seen && (white_ms >= MISSION_PENT_RECOVER_TIMEOUT_MS ||
                        lost_turn_deg >= MISSION_PENT_RECOVER_MAX_DEG)))
    {
        Mission_PentFault(now);
        return;
    }

    /* 末边回到接入点时只转过约 288°，最后一次定向找线也计入本圈。 */
    if (loop_turn_deg >= MISSION_PENT_LOOP_DONE_DEG && dist >= MISSION_PENT_LOOP_MIN_CM)
    {
        Motion_StopAll();
        s_target_yaw = Mission_Wrap180(cur_yaw - MISSION_PENT_EXIT_REL_TURN_DEG * dir);
        Mission_EnterState(MISSION_T2_TURN_BACK_BRANCH, now);
        return;
    }

    if (line_seen)
    {
        if (s_pent.spinning)
        {
            if (lost_turn_deg >= MISSION_PENT_CORNER_MIN_TURN_DEG &&
                s_pent.corners_done < 0xFFU)
            {
                s_pent.corners_done++;
                s_pent.last_corner_dist_cm = dist;
            }
            Motion_ResetSpeedPid();
            s_pent.spinning = 0U;
        }
        s_pent.last_line_tick = now;
        s_pent.last_line_cum_deg = s_pent.cum_yaw_deg;
        s_pent.advance_start_cm = dist;
        if (!(left && right))
        {
            Motion_FollowSolidSpeed(1U, speed);
            if (Track_Error != 0)
            {
                Motion_SetMode(MOTION_MODE_CURVE);
            }
            return;
        }
    }
    else if (white_ms < MISSION_PENT_WHITE_CONFIRM_MS)
    {
        s_pent.advance_start_cm = dist;
    }
    else
    {
        /* 走完末边并短前移对齐后，满足“拐角计数+里程+净转角”或“陀螺仪累计转角+末边航向”任一判据，
         * 且距最近一次拐角见线已走满末边最短里程，才退出五边形，
         * 按相对转角转向返程支线，避免陀螺仪漂移导致漏出圈或沿末边冲过顶点。 */
        float exit_edge_yaw = -MISSION_PENT_ENTRY_YAW_DEG * dir;
        uint8_t at_exit_edge =
            ((dist - s_pent.last_corner_dist_cm) >= MISSION_PENT_EXIT_EDGE_MIN_CM &&
             ((s_pent.corners_done >= MISSION_PENT_EXIT_CORNER_COUNT &&
               dist >= MISSION_PENT_EXIT_CORNER_MIN_CM &&
               loop_turn_deg >= MISSION_PENT_EXIT_CORNER_MIN_TURN_DEG) ||
              (dist >= MISSION_PENT_LOOP_MIN_CM &&
               loop_turn_deg >= MISSION_PENT_EXIT_MIN_TURN_DEG &&
               Mission_Fabs(MPU6050_AngleDiff(exit_edge_yaw, cur_yaw)) <= MISSION_PENT_EXIT_YAW_TOL_DEG)))
            ? 1U : 0U;
        if (!s_pent.spinning &&
            at_exit_edge != 0U &&
            (dist - s_pent.advance_start_cm) >= MISSION_PENT_EXIT_ALIGN_CM)
        {
            Motion_StopAll();
            s_target_yaw = Mission_Wrap180(cur_yaw - MISSION_PENT_EXIT_REL_TURN_DEG * dir);
            Mission_EnterState(MISSION_T2_TURN_BACK_BRANCH, now);
            return;
        }

        if (s_pent.spinning || dist - s_pent.advance_start_cm >= MISSION_PENT_CORNER_ALIGN_CM)
        {
            /* 方向只取决于 d2。开始自转后锁存，避免编码器轻微回摆再次触发前移。 */
            if (!s_pent.spinning)
            {
                Motion_ResetSpeedPid();
                s_pent.spinning = 1U;
            }
            float v = dir * MISSION_PENT_RECOVER_CMS;
            Motion_SetTargetSpeed(-v, v);
            Motion_SetMode(MOTION_MODE_RECOVER);
            return;
        }
    }

    /* 全白确认和前移期间不使用上次的偏差或 LastDirection。 */
    Motion_ResetCurveLost();
    Motion_SetTargetSpeed(speed, speed);
    Motion_SetMode(MOTION_MODE_STRAIGHT);
}

/* 阶段 2：2 号识别 + 正五边形绕圈 + 回主路 */
static void Mission_RunTask2_Pentagon(uint32_t now,
                                      uint32_t elapsed,
                                      float dist,
                                      uint8_t track_tick,
                                      uint8_t track_updated)
{
    switch (s_state)
    {
        case MISSION_T2_TO_MARK2:
        {
            float   yaw_err   = Mission_Fabs(MPU6050_AngleDiff(0.0f, Motion_GetYawWrapped()));
            uint8_t mark2_hit = 0U;
            float   spd       = (elapsed < MISSION_T2_SOFT_TAKEOVER_MS)
                                ? MISSION_T2_SOFT_TAKEOVER_SPEED_CMS : MISSION_SPEED_STRAIGHT_CMS;

            if (dist < MISSION_DIST_REJOIN_TO_MARK2_MIN_CM ||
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
            if (Mission_StepRecog(2U, Mission_FallbackD2(), &s_d2, now) != 0U)
            {
                MPU6050_ResetYaw(0.0f);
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

#if (MISSION_START_AT_T2_CROSS != 0U)
            if (dist < 5.0f || s_cross_rearmed == 0U)
#else
            if (dist < 10.0f || s_cross_rearmed == 0U)
#endif
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                cross_hit = Mission_CheckCrossBar(track_tick);
            }

            if (cross_hit != 0U ||
                dist >= 70.0f ||
                elapsed >= (MISSION_CM_TO_MS(75.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Motion_StopAll();
                Mission_EnterState(MISSION_T2_CROSS_ALIGN, now);
                break;
            }

            Mission_DriveMapHeading(0.0f, MISSION_SPEED_STRAIGHT_CMS, 1U);
            break;
        }

        case MISSION_T2_CROSS_ALIGN:
        {
            Track_ClearCrossFlag();

            if (elapsed < MISSION_T2_CROSS_PAUSE_MS)
            {
                Motion_StopAll();
                s_state_start_dist_cm = Encoder_GetDistanceCm();
                break;
            }

            Mission_DriveMapHeading(0.0f, MISSION_SPEED_ARC_SLOW_CMS, 1U);

            if (dist >= MISSION_T2_CROSS_ALIGN_CM || elapsed >= 1500U)
            {
                Motion_StopAll();
                s_target_yaw = (s_d2 == 4U) ? 90.0f : -90.0f;
                Mission_EnterState(MISSION_T2_TURN_BRANCH, now);
            }
            break;
        }

        case MISSION_T2_TURN_BRANCH:
        {
            uint8_t line_stop;

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                break;
            }
            line_stop = (elapsed >= MISSION_T2_TURN_BRANCH_MIN_MS &&
                         Mission_Fabs(MPU6050_AngleDiff(s_target_yaw, Motion_GetYawWrapped())) <= MISSION_T2_TURN_BRANCH_LINE_WIN_DEG &&
                         Track_IsSensorBlackFiltered(2U) != 0U) ? 1U : 0U;
            if (line_stop != 0U || Motion_TurnToHeading(s_target_yaw, now) != 0U)
            {
                Motion_StopAll();
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T2_BRANCH_OUT, now);
            }
            break;
        }

        case MISSION_T2_BRANCH_OUT:
        {
            float dir = (s_d2 == 4U) ? 1.0f : -1.0f;

            Track_ClearCrossFlag();
            if (dist >= MISSION_MAP_T2_BRANCH_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_BRANCH_CM + 10.0f) * 2U))
            {
                Motion_StopAll();
                s_target_yaw = MISSION_PENT_ENTRY_YAW_DEG * dir;
                Mission_EnterState(MISSION_T2_PENT_TURN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(90.0f * dir, track_updated, MISSION_SPEED_ARC_CMS);
            break;
        }

        case MISSION_T2_PENT_TURN:
        case MISSION_T2_TURN_BACK_BRANCH:
        {
            uint8_t line_stop = 0U;

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                break;
            }
            /* 通用转向原语超时也会返回完成，入圈和回支线必须先排除超时。 */
            if (elapsed - MISSION_T1_GAP_BRAKE_MS >= MISSION_TURN_TIMEOUT_MS ||
                !Motion_IsImuOnline() || !MPU6050_IsOnline(MISSION_PENT_IMU_STALE_MS))
            {
                Mission_PentFault(now);
                break;
            }
            if (s_state == MISSION_T2_PENT_TURN &&
                elapsed >= MISSION_PENT_ENTRY_LINE_MIN_MS &&
                Mission_Fabs(MPU6050_AngleDiff(s_target_yaw, Motion_GetYawWrapped())) <= MISSION_PENT_ENTRY_LINE_WIN_DEG &&
                (Track_IsSensorBlackFiltered(1U) != 0U ||
                 Track_IsSensorBlackFiltered(2U) != 0U ||
                 Track_IsSensorBlackFiltered(3U) != 0U))
            {
                line_stop = 1U;
            }
            else if (s_state == MISSION_T2_TURN_BACK_BRANCH &&
                     elapsed >= MISSION_T2_TURN_BACK_LINE_MIN_MS &&
                     Mission_Fabs(MPU6050_AngleDiff(s_target_yaw, Motion_GetYawWrapped())) <= MISSION_T2_TURN_BACK_LINE_WIN_DEG &&
                     Track_IsSensorBlackFiltered(2U) != 0U)
            {
                line_stop = 1U;
            }
            if (line_stop != 0U || Motion_TurnToHeading(s_target_yaw, now) != 0U)
            {
                Motion_StopAll();
                Track_ResetState();
                PID_Reset();
                if (s_state == MISSION_T2_PENT_TURN)
                {
                    s_pent = (PentLoop_t){
                        .prev_yaw_deg        = Motion_GetYawWrapped(),
                        .last_line_tick      = now,
                        .last_corner_dist_cm = 0.0f
                    };
                    Mission_EnterState(MISSION_T2_PENT_LOOP, now);
                }
                else
                {
                    s_t2_branch_back_yaw = Motion_GetYawWrapped();
                    Mission_EnterState(MISSION_T2_BRANCH_BACK, now);
                }
            }
            break;
        }

        case MISSION_T2_PENT_LOOP:
        {
            if (track_updated != 0U)
            {
                Mission_FollowPentagon(now, elapsed, dist);
            }
            break;
        }

        case MISSION_T2_BRANCH_BACK:
        {
            uint8_t cross_hit = 0U;

            Mission_UpdateCrossRearm(track_tick);

            if (dist < MISSION_T2_BRANCH_BACK_MIN_CM || s_cross_rearmed == 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                cross_hit = Mission_CheckCrossBar(track_tick);
            }

            if (cross_hit != 0U ||
                dist >= MISSION_MAP_T2_BRANCH_BACK_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_BRANCH_CM + 12.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Motion_StopAll();
                Mission_EnterState(MISSION_T2_BACK_ALIGN, now);
                break;
            }

            Motion_FollowSolidWithFallbackSpeed(s_t2_branch_back_yaw, track_updated, MISSION_SPEED_ARC_CMS);
            break;
        }

        case MISSION_T2_BACK_ALIGN:
        {
            Track_ClearCrossFlag();
            if (elapsed < MISSION_T2_CROSS_PAUSE_MS)
            {
                Motion_StopAll();
                s_state_start_dist_cm = Encoder_GetDistanceCm();
                break;
            }

            Motion_DriveHeadingSpeed(s_t2_branch_back_yaw, MISSION_SPEED_ARC_SLOW_CMS);

            if (dist >= MISSION_T2_CROSS_ALIGN_CM || elapsed >= 1500U)
            {
                float dir = (s_d2 == 4U) ? 1.0f : -1.0f;

                Motion_StopAll();
                s_target_yaw = Mission_Wrap180(Motion_GetYawWrapped() + 90.0f * dir);
                Mission_EnterState(MISSION_T2_TURN_MAIN, now);
            }
            break;
        }

        case MISSION_T2_TURN_MAIN:
        {
            uint8_t line_stop;

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                break;
            }
            line_stop = (elapsed >= MISSION_T2_TURN_MAIN_LINE_MIN_MS &&
                         Mission_Fabs(MPU6050_AngleDiff(s_target_yaw, Motion_GetYawWrapped())) <= MISSION_T2_TURN_MAIN_LINE_WIN_DEG &&
                         Track_IsSensorBlackFiltered(2U) != 0U) ? 1U : 0U;
            if (line_stop != 0U || Motion_TurnToHeading(s_target_yaw, now) != 0U)
            {
                Motion_StopAll();
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T3_TO_MARK3, now);
            }
            break;
        }

        default:
            break;
    }
}

/* 阶段 3：3 号识别 + 圆环入口（停稳微前移对齐后原地转 ±90°）+ 地图主导圆环弧线 */
static void Mission_RunTask3_RingSelect(uint32_t now,
                                        uint32_t elapsed,
                                        float dist,
                                        uint8_t track_tick,
                                        uint8_t track_updated)
{
    (void)track_updated;

    switch (s_state)
    {
        case MISSION_T3_TO_MARK3:
        {
            float spd = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                        ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;
#if (MISSION_STOP_AFTER_TASK2 != 0U)
            (void)track_tick;
            Track_ClearCrossFlag();
            if (dist >= 25.0f || elapsed >= (MISSION_CM_TO_MS(25.0f) * 3U))
            {
                Motion_StopAll();
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }

            Mission_DriveTask3Map(0.0f, spd, 1U, 0, MOTION_MODE_STRAIGHT);
            break;
#else
            uint8_t mark3_hit = 0U;

            Mission_UpdateCrossRearm(track_tick);

            if (dist < MISSION_DIST_CROSS_TO_MARK3_MIN_CM ||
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

            Mission_DriveTask3Map(0.0f, spd, 1U, 0, MOTION_MODE_STRAIGHT);
            break;
#endif
        }

        case MISSION_T3_RECOG_D3:
        {
            Track_ClearCrossFlag();
            if (Mission_StepRecog(3U, Mission_FallbackD3(), &s_d3, now) != 0U)
            {
                s_exit_node = Mission_GetRingForwardPlan(s_d3)->exit_node;
                MPU6050_ResetYaw(0.0f);
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T3_TO_RING_ENTRY, now);
            }
            break;
        }

        case MISSION_T3_TO_RING_ENTRY:
        {
            uint8_t entry_hit = 0U;
            float   spd       = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                                ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;

#if (MISSION_START_AT_TASK3 != 0U)
            /* 单测从 M3 短横线后直接起步：放宽最小门控，避免距入口较近时漏检 */
            if (dist < 3.0f)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                entry_hit = Mission_CheckCrossBar(track_tick);
            }
#else
            Mission_UpdateCrossRearm(track_tick);

            if (dist < MISSION_DIST_MARK3_TO_RING_MIN_CM ||
                s_cross_rearmed == 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else
            {
                entry_hit = Mission_CheckCrossBar(track_tick);
            }
#endif

            if (entry_hit != 0U ||
                dist >= (MISSION_DIST_MARK3_TO_RING_CM + 12.0f) ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_DIST_MARK3_TO_RING_CM + 12.0f) * 2U))
            {
                Track_ClearCrossFlag();
                Motion_StopAll();
                Mission_EnterState(MISSION_T3_RING_ENTRY_ALIGN, now);
                break;
            }

            Mission_DriveTask3Map(0.0f, spd, 1U, 0, MOTION_MODE_STRAIGHT);
            break;
        }

        case MISSION_T3_RING_ENTRY_ALIGN:
        {
            Track_ClearCrossFlag();

            if (elapsed < MISSION_T3_ENTRY_PAUSE_MS)
            {
                Motion_StopAll();
                s_target_yaw          = Motion_GetYawWrapped();
                s_state_start_dist_cm = Encoder_GetDistanceCm();
                break;
            }

            Mission_DriveTask3Map(s_target_yaw, MISSION_SPEED_ARC_SLOW_CMS, 0U, 0, MOTION_MODE_HEADING);

            if (dist >= MISSION_T3_ENTRY_ALIGN_CM || elapsed >= 1500U)
            {
                Motion_StopAll();
                Mission_EnterState(MISSION_T3_RING_ENTRY_TURN, now);
            }
            break;
        }

        case MISSION_T3_RING_ENTRY_TURN:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);
            float entry_target = (plan->entry_yaw > 0.0f)
                                 ? MISSION_T3_ENTRY_TURN_DEG
                                 : -MISSION_T3_ENTRY_TURN_DEG;

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                break;
            }
            if (track_tick != 0U)
            {
                float   cur_yaw      = Motion_GetYawWrapped();
                uint8_t catch_sensor = (plan->arc_delta_deg < 0.0f) ? 1U : 3U;
                uint8_t in_catch_win = (plan->entry_yaw > 0.0f)
                                       ? ((cur_yaw >= MISSION_T3_ENTRY_CATCH_MIN_YAW_DEG) ? 1U : 0U)
                                       : ((cur_yaw <= -MISSION_T3_ENTRY_CATCH_MIN_YAW_DEG) ? 1U : 0U);

                if (in_catch_win != 0U && Track_IsSensorBlack(catch_sensor) != 0U)
                {
                    if (s_line_hit_cnt < 0xFFU)
                    {
                        s_line_hit_cnt++;
                    }
                    if (s_line_hit_cnt >= MISSION_T3_ENTRY_CATCH_HITS)
                    {
                        Motion_StopAll();
                        s_arc_start_yaw = Motion_GetYaw();
                        Track_ResetState();
                        PID_Reset();
                        MISSION_SET_T3_EXIT_REASON(NULL);
                        Mission_EnterState(MISSION_T3_RING_ARC, now);
                        break;
                    }
                }
                else
                {
                    s_line_hit_cnt = 0U;
                }
            }
            if (Motion_TurnToHeadingCore(entry_target, MISSION_MERGE_TURN_PWM, now) != 0U)
            {
                s_arc_start_yaw = Motion_GetYaw();
                Track_ResetState();
                PID_Reset();
                MISSION_SET_T3_EXIT_REASON(NULL);
                Mission_EnterState(MISSION_T3_RING_ARC, now);
            }
            break;
        }

        case MISSION_T3_RING_ARC:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);
            float    min_cm       = plan->arc_len_cm * 0.35f;
            float    max_cm       = plan->arc_len_cm * 1.18f;
            uint32_t max_ms       = MISSION_CM_TO_MS(plan->arc_len_cm * 1.45f) * 2U;
            float    end_yaw      = plan->entry_yaw + plan->arc_delta_deg;
            float    cur_yaw      = Motion_GetYaw();
            float    node_gate_cm = (Mission_Fabs(plan->arc_delta_deg) <= 60.0f)
                                    ? MISSION_T3_ARC_NODE_MIN_CM
                                    : (plan->arc_len_cm * 0.65f);
            int8_t   arc_dir      = (plan->arc_delta_deg < 0.0f) ? -1 : 1;
            float    target_err   = (arc_dir < 0) ? 4.0f : -4.0f;
            uint8_t  yaw_fallback = (arc_dir < 0)
                                    ? ((cur_yaw <= (end_yaw - 10.0f)) ? 1U : 0U)
                                    : ((cur_yaw >= (end_yaw + 10.0f)) ? 1U : 0U);
            uint8_t  node_hit     = 0U;

            if (s_t3_align_active != 0U)
            {
                float align_dist = Encoder_GetDistanceCm() - s_t3_align_dist_cm;

                Track_ClearCrossFlag();
                if (align_dist >= MISSION_T3_NODE_ALIGN_CM ||
                    dist >= max_cm ||
                    (uint32_t)(now - s_t3_align_tick) >= 1500U)
                {
                    Motion_StopAll();
                    s_t3_align_active = 0U;
                    MISSION_SET_T3_EXIT_REASON("BR");
                    Mission_EnterState(MISSION_T4_TURN_DIAG, now);
                }
                else
                {
                    Mission_TrackTask3Arc(arc_dir, MISSION_SPEED_ARC_SLOW_CMS, target_err);
                }
                break;
            }

            if (dist < node_gate_cm)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else if (track_tick != 0U)
            {
                uint8_t split_now = ((Track_IsSensorBlack(0U) != 0U || Track_IsSensorBlack(1U) != 0U) &&
                                     (Track_IsSensorBlack(3U) != 0U || Track_IsSensorBlack(4U) != 0U)) ? 1U : 0U;
                uint8_t branch_now = (arc_dir < 0)
                                     ? ((split_now != 0U || Track_IsRightBranch() != 0U || Track_BlackCount() >= MISSION_CROSS_BLACK_MIN_CNT) ? 1U : 0U)
                                     : ((split_now != 0U || Track_IsLeftBranch() != 0U || Track_BlackCount() >= MISSION_CROSS_BLACK_MIN_CNT) ? 1U : 0U);

                if (branch_now != 0U || Track_CrossFlag != 0U)
                {
                    if (s_bar_hit_cnt < 0xFFU)
                    {
                        s_bar_hit_cnt++;
                    }
                    if (s_bar_hit_cnt >= 2U)
                    {
                        node_hit = 1U;
                    }
                }
                else
                {
                    s_bar_hit_cnt = 0U;
                }
            }

            if (node_hit != 0U)
            {
                Track_ClearCrossFlag();
                s_t3_align_active  = 1U;
                s_t3_align_tick    = now;
                s_t3_align_dist_cm = Encoder_GetDistanceCm();
                Mission_TrackTask3Arc(arc_dir, MISSION_SPEED_ARC_SLOW_CMS, target_err);
                break;
            }

            if ((dist >= min_cm && yaw_fallback != 0U) ||
                dist >= max_cm ||
                elapsed >= max_ms)
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                MISSION_SET_T3_EXIT_REASON((dist >= min_cm && yaw_fallback != 0U) ? "IMU" : "DIST");
                Mission_EnterState(MISSION_T4_TURN_DIAG, now);
                break;
            }

            Mission_TrackTask3Arc(arc_dir, MISSION_T3_ARC_SPEED_CMS, target_err);
            break;
        }

        default:
            break;
    }
}

/* 阶段 4：转向对准过 O 斜线 + 地图主导直穿中心区 O 至对侧出口 */
static void Mission_RunTask4_CrossO(uint32_t now,
                                    uint32_t elapsed,
                                    float dist,
                                    uint8_t track_tick,
                                    uint8_t track_updated)
{
    (void)track_updated;

    switch (s_state)
    {
        case MISSION_T4_TURN_DIAG:
        {
            const RingForwardPlan_t *plan = Mission_GetRingForwardPlan(s_d3);
            float turn_sign = (plan->arc_delta_deg < 0.0f) ? -1.0f : 1.0f;

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                s_target_yaw = Motion_GetYawWrapped();
                break;
            }
            if (track_tick != 0U)
            {
                float   turned_deg = turn_sign * MPU6050_AngleDiff(Motion_GetYawWrapped(), s_target_yaw);
                float   diag_err   = Mission_Fabs(MPU6050_AngleDiff(plan->diag_yaw, Motion_GetYawWrapped()));
                uint8_t catch_hit  = (Track_IsSensorBlack(1U) != 0U ||
                                      Track_IsSensorBlack(2U) != 0U ||
                                      Track_IsSensorBlack(3U) != 0U ||
                                      (diag_err <= 25.0f && Track_BlackCount() >= 1U)) ? 1U : 0U;

                if (turned_deg >= MISSION_T4_DIAG_CATCH_MIN_TURN_DEG && catch_hit != 0U)
                {
                    if (s_line_hit_cnt < 0xFFU)
                    {
                        s_line_hit_cnt++;
                    }
                    if (s_line_hit_cnt >= MISSION_T3_ENTRY_CATCH_HITS)
                    {
                        Motion_StopAll();
                        Track_ResetState();
                        PID_Reset();
                        Mission_EnterState(MISSION_T4_CROSS_O_DASHED, now);
                        break;
                    }
                }
                else
                {
                    s_line_hit_cnt = 0U;
                }
            }
            if (Motion_TurnToHeadingCore(plan->diag_yaw, MISSION_MERGE_TURN_PWM, now) != 0U)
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
            float spd = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                        ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;

            if (s_t3_align_active != 0U)
            {
                uint32_t align_elapsed = (uint32_t)(now - s_t3_align_tick);

                Track_ClearCrossFlag();
                if (align_elapsed < MISSION_T3_ENTRY_PAUSE_MS)
                {
                    Motion_StopAll();
                    s_target_yaw       = Motion_GetYawWrapped();
                    s_t3_align_dist_cm = Encoder_GetDistanceCm();
                    break;
                }

                {
                    float align_dist = Encoder_GetDistanceCm() - s_t3_align_dist_cm;

                    Mission_DriveTask3Map(s_target_yaw, MISSION_SPEED_ARC_SLOW_CMS, 0U, 0, MOTION_MODE_HEADING);
                    if (align_dist >= MISSION_T3_ENTRY_ALIGN_CM || align_elapsed >= 1500U)
                    {
                        Motion_StopAll();
                        s_t3_align_active = 0U;
                        s_exit_node = plan->exit_node;
                        Mission_EnterState(MISSION_T5_TURN_RETURN_ARC, now);
                    }
                }
                break;
            }

            Mission_UpdateCrossRearm(track_tick);

            if (dist < 5.0f || s_cross_rearmed == 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else if (Mission_CheckCrossBar(track_tick) != 0U)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt   = 0U;
                s_narrow_cnt    = 0U;
                s_cross_rearmed = 0U;
                s_line_hit_cnt++;

                if (s_line_hit_cnt >= 2U)
                {
                    Motion_StopAll();
                    s_t3_align_active  = 1U;
                    s_t3_align_tick    = now;
                    s_target_yaw       = Motion_GetYawWrapped();
                    s_t3_align_dist_cm = Encoder_GetDistanceCm();
                    break;
                }
            }

            if (elapsed >= 12000U)
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                s_exit_node = plan->exit_node;
                Mission_EnterState(MISSION_T5_TURN_RETURN_ARC, now);
                break;
            }

            Mission_TrackReturnStraight(plan->diag_yaw, spd, 0U);
            break;
        }

        default:
            break;
    }
}

/* 阶段 5：自主最短返程至中轴线（单测出中轴一段即停，完整模式回 1 号起点） */
static void Mission_RunTask5_Return(uint32_t now,
                                    uint32_t elapsed,
                                    float dist,
                                    uint8_t track_tick,
                                    uint8_t track_updated)
{
    switch (s_state)
    {
        case MISSION_T5_TURN_RETURN_ARC:
        {
            const RingForwardPlan_t *fwd_plan = Mission_GetRingForwardPlan(s_d3);
            const RingReturnPlan_t  *ret_plan = Mission_GetRingReturnPlan(s_exit_node);
            float turn_sign  = (ret_plan->arc_delta_deg < 0.0f) ? -1.0f : 1.0f;
            float ret_target = MPU6050_AngleDiff(fwd_plan->diag_yaw + (turn_sign * MISSION_T3_RETURN_TURN_DEG), 0.0f);

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                break;
            }
            if (track_tick != 0U)
            {
                float turned_deg = turn_sign * MPU6050_AngleDiff(Motion_GetYawWrapped(), fwd_plan->diag_yaw);

                if (turned_deg >= MISSION_T3_ENTRY_CATCH_MIN_YAW_DEG && Track_IsSensorBlack(2U) != 0U)
                {
                    if (s_line_hit_cnt < 0xFFU)
                    {
                        s_line_hit_cnt++;
                    }
                    if (s_line_hit_cnt >= MISSION_T3_ENTRY_CATCH_HITS)
                    {
                        Motion_StopAll();
                        s_arc_start_yaw = Motion_GetYaw();
                        Track_ResetState();
                        PID_Reset();
                        MISSION_SET_T3_EXIT_REASON(NULL);
                        Mission_EnterState(MISSION_T5_RETURN_ARC, now);
                        break;
                    }
                }
                else
                {
                    s_line_hit_cnt = 0U;
                }
            }
            if (Motion_TurnToHeadingCore(ret_target, MISSION_MERGE_TURN_PWM, now) != 0U)
            {
                s_arc_start_yaw = Motion_GetYaw();
                Track_ResetState();
                PID_Reset();
                MISSION_SET_T3_EXIT_REASON(NULL);
                Mission_EnterState(MISSION_T5_RETURN_ARC, now);
            }
            break;
        }

        case MISSION_T5_RETURN_ARC:
        {
            const RingReturnPlan_t *ret_plan = Mission_GetRingReturnPlan(s_exit_node);
            int8_t  arc_dir        = (ret_plan->arc_delta_deg < 0.0f) ? -1 : 1;
            float   delta_yaw      = Motion_GetYaw() - s_arc_start_yaw;
            float   swept_deg      = (arc_dir < 0) ? (-delta_yaw) : delta_yaw;
            float   gate_deg       = (Mission_Fabs(ret_plan->arc_delta_deg) > 60.0f) ? 90.0f : 15.0f;
            float   past_entry_deg = (arc_dir < 0)
                                     ? MPU6050_AngleDiff(90.0f, Motion_GetYawWrapped())
                                     : MPU6050_AngleDiff(Motion_GetYawWrapped(), -90.0f);
            uint8_t exit_hit       = 0U;

            if (s_t3_align_active != 0U)
            {
                float align_dist = Encoder_GetDistanceCm() - s_t3_align_dist_cm;

                Track_ClearCrossFlag();
                if (align_dist >= MISSION_T5_EXIT_ALIGN_CM ||
                    dist >= 130.0f ||
                    (uint32_t)(now - s_t3_align_tick) >= 1500U)
                {
                    Motion_StopAll();
                    s_t3_align_active = 0U;
                    MISSION_SET_T3_EXIT_REASON("BR");
                    Mission_EnterState(MISSION_T5_TURN_MAIN_180, now);
                }
                else
                {
                    Mission_TrackTask3Arc(arc_dir, MISSION_SPEED_ARC_SLOW_CMS, 0.0f);
                }
                break;
            }

            if (swept_deg < gate_deg || dist < 6.0f)
            {
                Track_ClearCrossFlag();
                s_bar_hit_cnt = 0U;
            }
            else if (track_tick != 0U)
            {
                uint8_t branch_now = (arc_dir < 0)
                                     ? ((Track_IsLeftBranch() != 0U ||
                                         (Track_IsSensorBlack(0U) != 0U && Track_IsSensorBlack(1U) != 0U &&
                                          (Track_IsSensorBlack(2U) != 0U || Track_IsSensorBlack(3U) != 0U))) ? 1U : 0U)
                                     : ((Track_IsRightBranch() != 0U ||
                                         (Track_IsSensorBlack(4U) != 0U && Track_IsSensorBlack(3U) != 0U &&
                                          (Track_IsSensorBlack(2U) != 0U || Track_IsSensorBlack(1U) != 0U))) ? 1U : 0U);

                if (branch_now != 0U || Track_CrossFlag != 0U)
                {
                    if (s_bar_hit_cnt < 0xFFU)
                    {
                        s_bar_hit_cnt++;
                    }
                    if (s_bar_hit_cnt >= 2U)
                    {
                        exit_hit = 1U;
                    }
                }
                else
                {
                    s_bar_hit_cnt = 0U;
                }
            }

            if (exit_hit != 0U)
            {
                Track_ClearCrossFlag();
                s_t3_align_active  = 1U;
                s_t3_align_tick    = now;
                s_t3_align_dist_cm = Encoder_GetDistanceCm();
                MISSION_SET_T3_EXIT_REASON("BR");
                Mission_TrackTask3Arc(arc_dir, MISSION_SPEED_ARC_SLOW_CMS, 0.0f);
                break;
            }

            if (swept_deg >= gate_deg && past_entry_deg >= 15.0f)
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                MISSION_SET_T3_EXIT_REASON("IMU");
                Mission_EnterState(MISSION_T5_TURN_MAIN_180, now);
                break;
            }

            if (dist >= 130.0f || elapsed >= 15000U)
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                MISSION_SET_T3_EXIT_REASON("DIST");
                Mission_EnterState(MISSION_T5_TURN_MAIN_180, now);
                break;
            }

            Mission_TrackTask3Arc(arc_dir, MISSION_T3_ARC_SPEED_CMS, 0.0f);
            break;
        }

        case MISSION_T5_TURN_MAIN_180:
        {
            const RingReturnPlan_t *ret_plan = Mission_GetRingReturnPlan(s_exit_node);
            float turn_sign   = (ret_plan->arc_delta_deg < 0.0f) ? 1.0f : -1.0f;
            float exit_target = MPU6050_AngleDiff(180.0f + (turn_sign * MISSION_T5_EXIT_TURN_EXTRA_DEG), 0.0f);

            Track_ClearCrossFlag();
            if (elapsed < MISSION_T1_GAP_BRAKE_MS)
            {
                Motion_StopAll();
                s_target_yaw = Motion_GetYawWrapped();
                break;
            }
            if (track_tick != 0U)
            {
                float turned_deg = turn_sign * MPU6050_AngleDiff(Motion_GetYawWrapped(), s_target_yaw);

                if (turned_deg >= MISSION_T4_DIAG_CATCH_MIN_TURN_DEG && Track_IsSensorBlack(2U) != 0U)
                {
                    if (s_line_hit_cnt < 0xFFU)
                    {
                        s_line_hit_cnt++;
                    }
                    if (s_line_hit_cnt >= MISSION_T3_ENTRY_CATCH_HITS)
                    {
                        Motion_StopAll();
                        if (Mission_Fabs(MPU6050_AngleDiff(180.0f, Motion_GetYawWrapped())) <= 30.0f)
                        {
                            MPU6050_ResetYaw(180.0f);
                        }
                        s_ret_axis_yaw = Motion_GetYawWrapped();
                        Track_ResetState();
                        PID_Reset();
                        Mission_EnterState(MISSION_T5_MAIN_TO_CROSS, now);
                        break;
                    }
                }
                else
                {
                    s_line_hit_cnt = 0U;
                }
            }
            if (Motion_TurnToHeadingCore(exit_target, MISSION_MERGE_TURN_PWM, now) != 0U)
            {
                if (Mission_Fabs(MPU6050_AngleDiff(180.0f, Motion_GetYawWrapped())) <= 30.0f)
                {
                    MPU6050_ResetYaw(180.0f);
                }
                s_ret_axis_yaw = Motion_GetYawWrapped();
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T5_MAIN_TO_CROSS, now);
            }
            break;
        }

        case MISSION_T5_MAIN_TO_CROSS:
        {
            float spd = (elapsed < MISSION_SOFT_TAKEOVER_MS)
                        ? MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;
#if (MISSION_STOP_AFTER_TASK3 != 0U)
            Track_ClearCrossFlag();
            if (dist >= MISSION_T3_EXIT_MAIN_CM ||
                elapsed >= (MISSION_CM_TO_MS(MISSION_T3_EXIT_MAIN_CM) * 3U))
            {
                Motion_StopAll();
                s_led_tick = now;
                Mission_LedSet(1U);
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }

            Mission_DriveTask3Map(180.0f, spd, 1U, 0, MOTION_MODE_STRAIGHT);
            break;
#else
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

            if (s_gap_white_cnt >= MISSION_T5_RET_GAP_WHITE_MS ||
                elapsed >= 25000U)
            {
                MISSION_SET_T3_EXIT_REASON((s_gap_white_cnt >= MISSION_T5_RET_GAP_WHITE_MS)
                                           ? "WHITE" : "TIME");
                Track_ClearCrossFlag();
                Mission_EnterState(MISSION_T5_CROSS_GAP_BACK, now);
                break;
            }

            Mission_TrackReturnStraight(s_ret_axis_yaw, spd, 1U);
            break;
#endif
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
                if (Motion_TurnToHeadingWithLineCatch(arc_entry_yaw,
                                                      MISSION_ALIGN0_EARLY_YAW_DEG,
                                                      track_tick,
                                                      now,
                                                      &s_line_hit_cnt) != 0U)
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
                float    rem_180      = Mission_Fabs(MPU6050_AngleDiff(180.0f, Motion_GetYawWrapped()));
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
            Motion_DriveHeadingSpeed(s_ret_axis_yaw, MISSION_SPEED_ALIGN_CMS);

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

            if (s_line_hit_cnt >= MISSION_GAP_LINE_HIT_FRAMES ||
                elapsed >= 12000U)
            {
                MISSION_SET_T3_EXIT_REASON((s_line_hit_cnt >= MISSION_GAP_LINE_HIT_FRAMES)
                                           ? "LINE" : "TIME");
                Track_ResetState();
                PID_Reset();
                Mission_EnterState(MISSION_T5_TO_START, now);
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
            if (elapsed >= 12000U)
            {
                Motion_StopAll();
                Track_ClearCrossFlag();
                Mission_BuzzerSet(1U);
                s_led_tick = now;
                Mission_LedSet(1U);
                MISSION_SET_T3_EXIT_REASON("TIME");
                Mission_EnterState(MISSION_FINISH, now);
                break;
            }

            if (s_ret_subphase == 0U)
            {
                uint8_t m1_hit = 0U;

                Mission_UpdateCrossRearm(track_tick);
                if (s_cross_rearmed == 0U)
                {
                    Track_ClearCrossFlag();
                    s_bar_hit_cnt = 0U;
                }
                else
                {
                    m1_hit = Mission_CheckCrossBar(track_tick);
                }

                if (m1_hit != 0U)
                {
                    Track_ClearCrossFlag();
                    s_ret_subphase  = 1U;
                    s_cross_rearmed = 0U;
                    s_narrow_cnt    = 0U;
                    s_gap_white_cnt = 0U;
#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_LOG_ENABLE != 0U)
                    if (huart3.gState == HAL_UART_STATE_READY)
                    {
                        Mission_Fix1_t dist_f = Mission_SplitFloat1(dist);
                        Mission_Fix1_t yaw_f  = Mission_SplitFloat1(Motion_GetYaw());
                        int len = snprintf(s_log_buf, sizeof(s_log_buf),
                                           "[MIS] T5_M1_SEEN d=%s%ld.%ld yaw=%s%ld.%ld by=BAR\r\n",
                                           dist_f.sign, dist_f.whole, dist_f.frac,
                                           yaw_f.sign, yaw_f.whole, yaw_f.frac);
                        if (len > 0)
                        {
                            uint16_t tx_len = (len < (int)sizeof(s_log_buf))
                                              ? (uint16_t)len
                                              : (uint16_t)(sizeof(s_log_buf) - 1U);
                            if (HAL_UART_Transmit_IT(&huart3, (uint8_t *)s_log_buf, tx_len) == HAL_OK)
                            {
                                s_last_log_tick = now;
                            }
                        }
                    }
#endif
                }
            }
            else if (s_ret_subphase == 1U)
            {
                Track_ClearCrossFlag();
                Mission_UpdateCrossRearm(track_tick);
                if (s_cross_rearmed != 0U)
                {
                    s_ret_subphase  = 2U;
                    s_gap_white_cnt = 0U;
                }
            }
            else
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

                if (s_gap_white_cnt >= MISSION_T5_RET_END_WHITE_MS)
                {
                    Motion_StopAll();
                    Track_ClearCrossFlag();
                    Mission_BuzzerSet(1U);
                    s_led_tick = now;
                    Mission_LedSet(1U);
                    MISSION_SET_T3_EXIT_REASON("WHITE");
                    Mission_EnterState(MISSION_FINISH, now);
                    break;
                }
            }

            Mission_TrackReturnStraight(s_ret_axis_yaw, MISSION_SPEED_STRAIGHT_CMS, 1U);
            break;
        }

        default:
            break;
    }
}

/* 阶段 6：完成停稳与声光提示 */
static void Mission_RunFinish(uint32_t now)
{
    Motion_StopAll();
    Mission_LedBlink(now, MISSION_LED_FINISH_PERIOD_MS);
}

/* ======================== 对外接口实现 ======================== */

void Mission_Init(void)
{
    uint32_t now;
    uint8_t  imu_online = 0U;

    Motion_Init(0U);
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
        imu_online = 1U;
        /* 上电静止阶段完成 Z 轴陀螺仪零偏校准（不在运行期 Mission_Step 中阻塞） */
        (void)MPU6050_CalibrateGyroZ(MISSION_CALIB_SAMPLES, MISSION_CALIB_INTERVAL_MS);
    }
    Motion_SetImuOnline(imu_online);

    MPU6050_ResetYaw(0.0f);
    Track_ResetState();
    PID_Reset();

#if (CHAOX_ROUTE_MIRROR == 2U)
    {
        static uint8_t s_alt_run_cnt = 0U;
        s_run_mirror = (s_alt_run_cnt & 1U);
        s_alt_run_cnt++;
    }
#elif (CHAOX_ROUTE_MIRROR == 1U)
    s_run_mirror = 1U;
#else
    s_run_mirror = 0U;
#endif

    s_d1        = Mission_FallbackD1();
    s_d2        = Mission_FallbackD2();
    s_d3        = Mission_FallbackD3();
    s_exit_node = Mission_GetRingForwardPlan(s_d3)->exit_node;

    now = HAL_GetTick();
    s_last_imu_tick = now;
    s_last_trk_tick = now - MISSION_TRACK_PERIOD_MS;
    s_led_tick      = now;
    s_ret_axis_yaw  = 180.0f;
    s_ret_ref_tick  = now;
#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_LOG_ENABLE != 0U)
    s_last_log_tick     = now - MISSION_LOG_PERIOD_MS;
    s_log_state_changed = 1U;
#endif
#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_IMU_SMOKE_PRINT_UART != 0U)
    {
        char buf[48];
        int len = snprintf(buf, sizeof(buf),
                           "[MIS] INIT imu=%u route=%u%u%u\r\n",
                           (unsigned int)Motion_IsImuOnline(),
                           (unsigned int)s_d1,
                           (unsigned int)s_d2,
                           (unsigned int)s_d3);
        Mission_UartSend(buf, len, sizeof(buf));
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
        Encoder_Update();
        if (Motion_IsImuOnline() != 0U)
        {
            /* 两侧分别判静止，保留刹车滑行和等速反向自转时的真实转角。 */
            uint8_t hold_yaw = (Motion_GetMode() == MOTION_MODE_STOP &&
                                Mission_Fabs(Encoder_GetLeftSpeedCms()) <= MISSION_YAW_HOLD_STOP_CMS &&
                                Mission_Fabs(Encoder_GetRightSpeedCms()) <= MISSION_YAW_HOLD_STOP_CMS);
            (void)MPU6050_UpdateWithYawHold(hold_yaw);
        }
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

    /* 按阶段范围分发调用 7 个阶段执行函数 */
    if (s_state == MISSION_INIT_CALIB)
    {
        Mission_RunInitCalib(now, elapsed);
    }
    else if (s_state >= MISSION_T1_TO_MARK1 && s_state <= MISSION_T1_MERGE_MAIN)
    {
        Mission_RunTask1_GapAndArc(now, elapsed, dist, track_tick, track_updated);
    }
    else if (s_state >= MISSION_T2_TO_MARK2 && s_state <= MISSION_T2_TURN_MAIN)
    {
        Mission_RunTask2_Pentagon(now, elapsed, dist, track_tick, track_updated);
    }
    else if (s_state >= MISSION_T3_TO_MARK3 && s_state <= MISSION_T3_RING_ARC)
    {
        Mission_RunTask3_RingSelect(now, elapsed, dist, track_tick, track_updated);
    }
    else if (s_state >= MISSION_T4_TURN_DIAG && s_state <= MISSION_T4_CROSS_O_DASHED)
    {
        Mission_RunTask4_CrossO(now, elapsed, dist, track_tick, track_updated);
    }
    else if (s_state >= MISSION_T5_TURN_RETURN_ARC && s_state <= MISSION_T5_TO_START)
    {
        Mission_RunTask5_Return(now, elapsed, dist, track_tick, track_updated);
    }
    else if (s_state == MISSION_T1_LINE_FAULT || s_state == MISSION_T2_PENT_FAULT)
    {
        Motion_StopAll();
    }
    else
    {
        Mission_RunFinish(now);
    }

    /* 状态机更新完目标速度或停机标志后，在同一 10 ms 节拍立即执行双轮速度闭环输出 */
    if (ctrl_10ms != 0U)
    {
        Motion_RunSpeedLoop10ms();
    }

#if (MISSION_NO_VISION_MODE != 0U) && (MISSION_LOG_ENABLE != 0U)
    Mission_LogStep(now);
#endif
}

Mission_State_t Mission_GetState(void)
{
    return s_state;
}

const char *Mission_StateName(Mission_State_t state)
{
    switch (state)
    {
        case MISSION_INIT_CALIB:            return "INIT_CALIB";
        case MISSION_T1_TO_MARK1:           return "T1_TO_MARK1";
        case MISSION_T1_RECOG_D1:           return "T1_RECOG_D1";
        case MISSION_T1_TO_GAP_END:         return "T1_TO_GAP_END";
        case MISSION_T1_GAP_ALIGN:          return "T1_GAP_ALIGN";
        case MISSION_T1_TURN_45:            return "T1_TURN_45";
        case MISSION_T1_CROSS_GAP:          return "T1_CROSS_GAP";
        case MISSION_T1_GAP_REJOIN_ADVANCE: return "T1_GAP_REJOIN";
        case MISSION_T1_ALIGN_0:            return "T1_ALIGN_0";
        case MISSION_T1_ARC_TO_MAIN:        return "T1_ARC_TO_MAIN";
        case MISSION_T1_MERGE_MAIN:         return "T1_MERGE_MAIN";
        case MISSION_T2_TO_MARK2:           return "T2_TO_MARK2";
        case MISSION_T2_RECOG_D2:           return "T2_RECOG_D2";
        case MISSION_T2_TO_CROSS:           return "T2_TO_CROSS";
        case MISSION_T2_CROSS_ALIGN:        return "T2_CROSS_ALIGN";
        case MISSION_T2_TURN_BRANCH:        return "T2_TURN_BRANCH";
        case MISSION_T2_BRANCH_OUT:         return "T2_BRANCH_OUT";
        case MISSION_T2_PENT_TURN:          return "T2_PENT_TURN";
        case MISSION_T2_PENT_LOOP:          return "T2_PENT_LOOP";
        case MISSION_T2_PENT_FAULT:         return "T2_PENT_FAULT";
        case MISSION_T2_TURN_BACK_BRANCH:   return "T2_TURN_BACK";
        case MISSION_T2_BRANCH_BACK:        return "T2_BRANCH_BACK";
        case MISSION_T2_BACK_ALIGN:         return "T2_BACK_ALIGN";
        case MISSION_T2_TURN_MAIN:          return "T2_TURN_MAIN";
        case MISSION_T3_TO_MARK3:           return "T3_TO_MARK3";
        case MISSION_T3_RECOG_D3:           return "T3_RECOG_D3";
        case MISSION_T3_TO_RING_ENTRY:      return "T3_TO_RING";
        case MISSION_T3_RING_ENTRY_ALIGN:   return "T3_RING_ALIGN";
        case MISSION_T3_RING_ENTRY_TURN:    return "T3_RING_TURN";
        case MISSION_T3_RING_ARC:           return "T3_RING_ARC";
        case MISSION_T4_TURN_DIAG:          return "T4_TURN_DIAG";
        case MISSION_T4_CROSS_O_DASHED:     return "T4_CROSS_O";
        case MISSION_T5_TURN_RETURN_ARC:    return "T5_TURN_RET";
        case MISSION_T5_RETURN_ARC:         return "T5_RETURN_ARC";
        case MISSION_T5_TURN_MAIN_180:      return "T5_TURN_180";
        case MISSION_T5_MAIN_TO_CROSS:      return "T5_TO_CROSS";
        case MISSION_T5_PASS_CROSS:         return "T5_PASS_CROSS";
        case MISSION_T5_TO_RETURN_GAP:      return "T5_TO_RET_GAP";
        case MISSION_T5_TURN_GAP_135:       return "T5_TURN_135";
        case MISSION_T5_CROSS_GAP_BACK:     return "T5_CROSS_BACK";
        case MISSION_T5_ALIGN_180:          return "T5_ALIGN_180";
        case MISSION_T5_TO_START:           return "T5_TO_START";
        case MISSION_FINISH:                return "FINISH";
        case MISSION_T1_LINE_FAULT:         return "T1_LINE_FAULT";
        default:                            return "UNKNOWN";
    }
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
