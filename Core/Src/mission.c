#include "mission.h"
#include "mission_config.h"
#include "motion.h"
#include "encoder.h"
#include "track.h"
#include "mpu6050.h"
#include "vision_uart.h"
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

/* 位置均以驱动轮旋转中心计。仅停车识别的相邻两点按探头到探头计。 */
static Mission_State_t state, fault_state, after_align;
static Mission_Fault_t fault;
static uint8_t d1, d2, d3, edge;
static uint32_t entered, last_track, last_imu, progress_tick, still_tick;
static float origin, high_water, arc_yaw, align_yaw, align_cm;
static uint16_t white, narrow, wide, black, branch;
static uint8_t armed, black_count;
#if !MISSION_NO_VISION_MODE
static uint32_t retry_tick;
#endif

static float magnitude(float x)
{
    return x < 0.0f ? -x : x;
}

static float error_to(float heading)
{
    return magnitude(MPU6050_AngleDiff(heading, Motion_GetYawWrapped()));
}

static void led(uint8_t on)
{
    HAL_GPIO_WritePin(MISSION_LED_PORT, MISSION_LED_PIN, on ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void enter(Mission_State_t next, uint32_t now)
{
    state = next;
    entered = progress_tick = still_tick = now;
    origin = high_water = Encoder_GetDistanceCm();
    arc_yaw = Motion_GetYaw();
    white = narrow = wide = black = branch = armed = 0U;
    Track_ClearCrossFlag();
    Motion_ResetCurveLost();
    Motion_ResetTurn(now);
#if MISSION_NO_VISION_MODE && MISSION_IMU_SMOKE_PRINT_UART
    char buf[80];
    int len = snprintf(buf, sizeof buf, "[MIS] st=%u yaw=%ld mm=%ld edge=%u err=%u\r\n",
                       (unsigned)state, (long)arc_yaw, (long)(origin * 10.0f),
                       (unsigned)edge, (unsigned)fault);
    Mission_UartSend(buf, len, sizeof buf);
#endif
}

static void fail(Mission_Fault_t reason, uint32_t now)
{
    Motion_StopAll();
    fault_state = state;
    fault = reason;
    enter(MISSION_FAULT, now);
    led(1U);
}

static uint16_t consecutive(uint16_t count, uint8_t hit)
{
    if (!hit) return 0U;
    return count == UINT16_MAX ? count : (uint16_t)(count + 1U);
}

/* 只在新的 1 ms 采样更新计数，禁止把同一帧或上一状态的路口反复计入。 */
static void sample_line(void)
{
    (void)Track_Read();
    black_count = Track_BlackCount();
    white = consecutive(white, black_count == 0U);
    black = consecutive(black, black_count != 0U);
    narrow = consecutive(narrow, black_count == 1U || black_count == 2U);
    wide = consecutive(wide, black_count >= MISSION_CROSS_BLACK_MIN_CNT);
    branch = consecutive(branch, black_count >= 3U);
    if (narrow >= MISSION_CROSS_REARM_MS) armed = 1U;
}

static uint8_t on_bar(void)
{
    return armed && wide >= 3U;
}

static uint8_t advancing(uint32_t now)
{
    float pos = Encoder_GetDistanceCm();
    if (pos >= high_water + 1.0f)
    {
        high_water = pos;
        progress_tick = now;
    }
    if (now - progress_tick >= MISSION_NO_PROGRESS_MS)
    {
        fail(MISSION_ERR_STALL, now);
        return 0U;
    }
    if (now - entered >= MISSION_DRIVE_TIMEOUT_MS)
    {
        fail(MISSION_ERR_TIMEOUT, now);
        return 0U;
    }
    return 1U;
}

static void follow(float yaw, uint32_t now)
{
    if (white >= MISSION_LINE_LOST_MS || wide >= MISSION_LINE_LOST_MS)
    {
        fail(MISSION_ERR_LINE, now);
        return;
    }
    float speed = now - entered < MISSION_SOFT_TAKEOVER_MS ?
                  MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_STRAIGHT_CMS;
    if (black_count >= 3U)
        Motion_DriveHeadingSpeed(yaw, speed);
    else
        Motion_FollowSolidWithFallbackSpeed(yaw, 1U, speed);
}

static void pivot(Mission_State_t next, uint32_t now)
{
    Motion_StopAll();
    enter(next, now);
}

static void align(float yaw, float cm, Mission_State_t next, uint32_t now)
{
    after_align = next;
    align_yaw = yaw;
    align_cm = cm;
    Motion_DriveHeadingSpeed(yaw, MISSION_SPEED_ALIGN_CMS);
    enter(MISSION_ALIGN_NODE, now);
}

static void turn(float yaw, Mission_State_t next, uint32_t now)
{
    if (now - entered >= MISSION_TURN_TIMEOUT_MS)
    {
        fail(MISSION_ERR_TURN, now);
        return;
    }
    if (Motion_TurnToHeading(yaw, now))
    {
        Track_ResetState();
        enter(next, now);
    }
}

static void find_bar(float dist, float expected, float heading,
                     Mission_State_t next, uint32_t now)
{
    if (dist > expected + MISSION_MARK_WINDOW_CM)
    {
        fail(MISSION_ERR_NODE, now);
        return;
    }
    if (dist >= expected - MISSION_MARK_WINDOW_CM && on_bar() &&
        error_to(heading) <= MISSION_MARK_YAW_GATE_DEG)
    {
        if (next == MISSION_T1_RECOG_D1 || next == MISSION_T2_RECOG_D2 ||
            next == MISSION_T3_RECOG_D3)
        {
            pivot(next, now);
            led(1U);
#if !MISSION_NO_VISION_MODE
            Vision_ClearResult();
            retry_tick = now - MISSION_RECOG_RETRY_MS;
#endif
        }
        else
        {
            enter(next, now);
        }
        return;
    }
    follow(heading, now);
}

static void read_digit(uint8_t stage, uint8_t preset, uint8_t *value,
                       Mission_State_t next, uint32_t now)
{
    Motion_StopAll();
#if MISSION_NO_VISION_MODE
    (void)stage;
    if (now - entered < MISSION_NO_VISION_PAUSE_MS) return;
    *value = preset;
#else
    (void)preset;
    if (now - entered >= MISSION_RECOG_TIMEOUT_MS)
    {
        fail(MISSION_ERR_VISION, now);
        return;
    }
    if (!Vision_GetStageDigit(stage, value))
    {
        if (now - retry_tick >= MISSION_RECOG_RETRY_MS)
        {
            (void)Vision_SendRequest(stage);
            retry_tick = now;
        }
        return;
    }
#endif
    led(0U);
    Track_ResetState();
    enter(next, now);
}

/* 去程和返程均须实际接上线，达到距离上限仍为白底则停机。 */
static void cross_gap(float dist, float yaw, Mission_State_t next, uint32_t now)
{
    if (dist > MISSION_DIST_GAP_MAX_CM)
        fail(MISSION_ERR_LINE, now);
    else if (dist >= MISSION_DIST_GAP_MIN_CM && black >= MISSION_GAP_LINE_HIT_FRAMES)
    {
        if (next == MISSION_T1_ALIGN_0)
            enter(MISSION_T1_GAP_REJOIN_ADVANCE, now);
        else
            align(yaw, MISSION_GAP_REJOIN_ADVANCE_CM, next, now);
    }
    else
        Motion_DriveHeadingSpeed(yaw, MISSION_SPEED_ALIGN_CMS);
}

static void approach_gap(float dist, float expected, float yaw,
                         Mission_State_t next, uint32_t now)
{
    if (dist > expected + MISSION_CORNER_WINDOW_CM)
        fail(MISSION_ERR_NODE, now);
    else if (dist >= expected - MISSION_CORNER_WINDOW_CM && armed &&
             error_to(yaw) <= 15.0f && white >= MISSION_GAP_WHITE_CONFIRM_MS)
    {
        if (next == MISSION_T1_TURN_45)
            enter(MISSION_T1_GAP_ALIGN, now);
        else
            align(yaw, MISSION_GAP_PIVOT_ALIGN_CM, next, now);
    }
    else if (dist >= expected - MISSION_CORNER_WINDOW_CM && white)
        Motion_DriveHeadingSpeed(yaw, MISSION_SPEED_ALIGN_CMS);
    else
        follow(yaw, now);
}

/* 以未折返的累计航向检查转弯方向，弧长同时满足才允许换段。
 * R50 长弧途经的另一条直径不触发转向，宽黑处沿切线短暂直行。 */
static void curve(float dist, float length, float angle, Mission_State_t next, uint32_t now)
{
    int8_t dir = angle < 0.0f ? -1 : 1;
    float turned = (Motion_GetYaw() - arc_yaw) * dir;
    float remaining = magnitude(angle) - turned;
    if (white >= MISSION_LINE_LOST_MS || wide >= MISSION_LINE_LOST_MS)
        fail(MISSION_ERR_LINE, now);
    else if (dist > length + MISSION_ARC_TOL_CM || turned < -25.0f || remaining < -25.0f)
        fail(MISSION_ERR_NODE, now);
    else if (dist >= length && magnitude(remaining) <= MISSION_ARC_YAW_TOL_DEG &&
             armed && white < 100U)
    {
        if (next == MISSION_RETURN_STRAIGHT)
            enter(next, now);
        else
            pivot(next, now);
    }
    else if (black_count >= 3U)
        Motion_SetTargetSpeed(MISSION_SPEED_ARC_SLOW_CMS, MISSION_SPEED_ARC_SLOW_CMS);
    else
        Motion_FollowCurve(1U, dir, now - entered, remaining <= MISSION_RING_SLOW_REMAIN_DEG ?
                           MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS);
}

static void task_one(float dist, uint32_t now)
{
    float gap = d1 == 2U ? MISSION_T1_GAP_TURN_DEG : -MISSION_T1_GAP_TURN_DEG;
    switch (state)
    {
    case MISSION_T1_TO_MARK1:
        find_bar(dist, MISSION_DIST_START_TO_MARK1_CM, 0, MISSION_T1_RECOG_D1, now);
        break;
    case MISSION_T1_TO_GAP_END:
        approach_gap(dist, MISSION_DIST_MARK1_TO_GAP_CM, 0, MISSION_T1_TURN_45, now);
        break;
    case MISSION_T1_GAP_ALIGN:
        if (dist >= MISSION_GAP_PIVOT_ALIGN_CM) pivot(MISSION_T1_TURN_45, now);
        else Motion_DriveHeadingSpeed(0, MISSION_SPEED_ALIGN_CMS);
        break;
    case MISSION_T1_CROSS_GAP:
        cross_gap(dist, gap, MISSION_T1_ALIGN_0, now);
        break;
    case MISSION_T1_GAP_REJOIN_ADVANCE:
        if (dist >= MISSION_GAP_REJOIN_ADVANCE_CM) pivot(MISSION_T1_ALIGN_0, now);
        else Motion_DriveHeadingSpeed(gap, MISSION_SPEED_ALIGN_CMS);
        break;
    case MISSION_T1_ARC_TO_MAIN:
    {
        int8_t dir = d1 == 2U ? -1 : 1;
        float arc_dist = dist - MISSION_DIST_BRANCH_HORIZ_CM;
        float turned = dir * Motion_GetYaw();
        float junction = MISSION_R30_ARC_CM - MISSION_PIVOT_ALIGN_CM;
#if MISSION_STOP_AFTER_TASK1
        if (dist >= 35.0f) { pivot(MISSION_STOPPING, now); break; }
#endif
        if (arc_dist > junction + MISSION_ARC_TOL_CM)
            fail(MISSION_ERR_NODE, now);
        else if (white >= MISSION_LINE_LOST_MS || wide >= MISSION_LINE_LOST_MS)
            fail(MISSION_ERR_LINE, now);
        else if (arc_dist >= junction - MISSION_ARC_TOL_CM && armed &&
                 turned >= MISSION_ARC_MERGE_YAW_DEG && turned <= 105.0f &&
                 (branch >= 3U || (arc_dist >= junction && turned >= MISSION_ARC_FORCE_YAW_DEG)))
            align(90.0f * dir, MISSION_PIVOT_ALIGN_CM, MISSION_T1_MERGE_MAIN, now);
        else if (arc_dist < -MISSION_PIVOT_ALIGN_CM)
            follow(0, now);
        else
            Motion_FollowCurve(1U, dir, now - entered, turned >= MISSION_ARC_SLOW_YAW_DEG ?
                               MISSION_SPEED_ARC_SLOW_CMS : MISSION_SPEED_ARC_CMS);
        break;
    }
    default: fail(MISSION_ERR_NODE, now); break;
    }
}

static float edge_yaw(void)
{
    return d2 == 4U ? kPentYawCCW[edge] : kPentYawCW[edge];
}

static void pentagon(float dist, float heading, uint32_t now)
{
    float expected = MISSION_DIST_BRANCH_CM - MISSION_PIVOT_ALIGN_CM;
    switch (state)
    {
    case MISSION_T2_TO_MARK2:
#if MISSION_START_AT_TASK2
        if (on_bar() && dist >= MISSION_DIST_REJOIN_TO_MARK2_MIN_CM)
            find_bar(dist, dist, 0, MISSION_T2_RECOG_D2, now);
        else if (dist > MISSION_DIST_REJOIN_TO_MARK2_MAX_CM) fail(MISSION_ERR_NODE, now);
        else follow(0, now);
#else
        find_bar(dist, MISSION_DIST_MERGE_TO_MARK2_CM - MISSION_PIVOT_ALIGN_CM,
                 0, MISSION_T2_RECOG_D2, now);
#endif
        break;
    case MISSION_T2_TO_CROSS:
        find_bar(dist, MISSION_DIST_MARK2_TO_CROSS_CM, 0, MISSION_T2_CROSS_ALIGN, now);
        break;
    case MISSION_T2_CROSS_ALIGN:
        if (dist >= MISSION_PIVOT_ALIGN_CM) pivot(MISSION_T2_TURN_BRANCH, now);
        else Motion_DriveHeadingSpeed(0, MISSION_SPEED_ALIGN_CMS);
        break;
    case MISSION_T2_BRANCH_OUT:
        if (dist > expected + MISSION_CORNER_WINDOW_CM)
            fail(MISSION_ERR_NODE, now);
        else if (dist >= expected - MISSION_CORNER_WINDOW_CM && armed &&
                 (branch >= 3U || white >= MISSION_PENT_WHITE_CONFIRM_MS || dist >= expected))
            align(heading, MISSION_PIVOT_ALIGN_CM, MISSION_T2_PENT_TURN, now);
        else follow(heading, now);
        break;
    case MISSION_T2_PENT_EDGE:
    {
        float yaw = edge_yaw();
        float corner = MISSION_DIST_PENT_EDGE_CM - MISSION_PIVOT_ALIGN_CM;
        if (dist > corner + MISSION_CORNER_WINDOW_CM)
            fail(MISSION_ERR_NODE, now);
        else if (dist >= corner - MISSION_CORNER_WINDOW_CM && armed &&
                 (white >= MISSION_PENT_WHITE_CONFIRM_MS || branch >= 3U || dist >= corner))
        {
            ++edge;
            align(yaw, MISSION_PIVOT_ALIGN_CM, edge == MISSION_PENT_EDGE_COUNT ?
                  MISSION_T2_TURN_BACK_BRANCH : MISSION_T2_PENT_TURN, now);
        }
        else follow(yaw, now);
        break;
    }
    case MISSION_T2_BRANCH_BACK:
        if (dist > expected + MISSION_CORNER_WINDOW_CM)
            fail(MISSION_ERR_NODE, now);
        else if (dist >= expected - MISSION_CORNER_WINDOW_CM && on_bar())
            enter(MISSION_T2_BACK_ALIGN, now);
        else follow(-heading, now);
        break;
    case MISSION_T2_BACK_ALIGN:
        if (dist >= MISSION_PIVOT_ALIGN_CM) pivot(MISSION_T2_TURN_MAIN, now);
        else Motion_DriveHeadingSpeed(-heading, MISSION_SPEED_ALIGN_CMS);
        break;
    default: fail(MISSION_ERR_NODE, now); break;
    }
}

static void ring(float dist, const RingForwardPlan_t *plan, uint32_t now)
{
    switch (state)
    {
    case MISSION_T3_TO_MARK3:
#if MISSION_STOP_AFTER_TASK2
        if (dist >= 25.0f) { pivot(MISSION_STOPPING, now); break; }
#endif
        find_bar(dist, MISSION_DIST_CROSS_TO_MARK3_CM - MISSION_PIVOT_ALIGN_CM,
                 0, MISSION_T3_RECOG_D3, now);
        break;
    case MISSION_T3_TO_RING_ENTRY:
        if (dist > MISSION_DIST_MARK3_TO_RING_CM + MISSION_CORNER_WINDOW_CM)
            fail(MISSION_ERR_NODE, now);
        else if (dist >= MISSION_DIST_MARK3_TO_RING_CM - MISSION_CORNER_WINDOW_CM && on_bar())
            align(0, MISSION_PIVOT_ALIGN_CM, MISSION_T3_RING_ENTRY_TURN, now);
        else follow(0, now);
        break;
    case MISSION_T3_RING_ARC:
        curve(dist, plan->arc_len_cm, plan->arc_delta_deg, MISSION_T4_TURN_DIAG, now);
        break;
    case MISSION_T4_CROSS_O_DASHED:
    {
        float exit_at = MISSION_DIST_RING_DIAG_CM - MISSION_PIVOT_ALIGN_CM;
        if (dist > exit_at + MISSION_CORNER_WINDOW_CM)
            fail(MISSION_ERR_NODE, now);
        else if (dist >= exit_at - MISSION_CORNER_WINDOW_CM && wide >= 3U &&
                 error_to(plan->diag_yaw) <= 15.0f)
            align(plan->diag_yaw, MISSION_PIVOT_ALIGN_CM, MISSION_T5_TURN_RETURN_ARC, now);
        else if (black_count >= 3U || error_to(plan->diag_yaw) > 10.0f)
            Motion_DriveHeadingSpeed(plan->diag_yaw, MISSION_SPEED_ARC_SLOW_CMS);
        else
            Motion_FollowDashed(plan->diag_yaw, 1U);
        break;
    }
    default: fail(MISSION_ERR_NODE, now); break;
    }
}

static void home(float dist, const RingReturnPlan_t *plan, float gap, uint32_t now)
{
    switch (state)
    {
    case MISSION_T5_RETURN_ARC:
        curve(dist, plan->arc_len_cm, plan->arc_delta_deg, MISSION_T5_TURN_MAIN_180, now);
        break;
    case MISSION_T5_MAIN_TO_CROSS:
        find_bar(dist, MISSION_DIST_RETURN_MAIN_CM - MISSION_PIVOT_ALIGN_CM,
                 180, MISSION_T5_PASS_CROSS, now);
        break;
    case MISSION_T5_PASS_CROSS:
        if (dist >= MISSION_DIST_PASS_CROSS_CM) enter(MISSION_T5_TO_RETURN_GAP, now);
        else Motion_DriveHeadingSpeed(180, MISSION_SPEED_STRAIGHT_CMS);
        break;
    case MISSION_T5_TO_RETURN_GAP:
    {
        /* 已经从探头检测十字的位置前移 16 cm。跳过二号识别横线。 */
        float expected = MISSION_DIST_MARK2_TO_CROSS_CM +
                         MISSION_DIST_MERGE_TO_MARK2_CM - MISSION_DIST_PASS_CROSS_CM;
        if (dist > expected + MISSION_MARK_WINDOW_CM)
            fail(MISSION_ERR_NODE, now);
        else if (dist >= expected - MISSION_MARK_WINDOW_CM && on_bar())
            align(180, MISSION_PIVOT_ALIGN_CM, MISSION_RETURN_T_TURN, now);
        else follow(180, now);
        break;
    }
    case MISSION_RETURN_R30:
        curve(dist, MISSION_R30_ARC_CM, MISSION_RETURN_SIDE == 2U ? 90 : -90,
              MISSION_RETURN_STRAIGHT, now);
        break;
    case MISSION_RETURN_STRAIGHT:
        approach_gap(dist, MISSION_DIST_BRANCH_HORIZ_CM - MISSION_PIVOT_ALIGN_CM,
                     180, MISSION_T5_TURN_GAP_135, now);
        break;
    case MISSION_T5_CROSS_GAP_BACK:
        cross_gap(dist, gap, MISSION_T5_ALIGN_180, now);
        break;
    case MISSION_T5_TO_START:
    {
        float end = MISSION_DIST_START_SEG_CM - MISSION_PIVOT_ALIGN_CM;
        if (dist >= end - MISSION_CORNER_WINDOW_CM && armed && error_to(180) <= 15.0f &&
            (on_bar() || white >= MISSION_GAP_WHITE_CONFIRM_MS))
            align(180, MISSION_PIVOT_ALIGN_CM, MISSION_STOPPING, now);
        else if (dist >= MISSION_DIST_START_SEG_CM)
        {
            if (armed && error_to(180) <= 15.0f && black_count)
                pivot(MISSION_STOPPING, now);
            else fail(MISSION_ERR_NODE, now);
        }
        else if (dist >= end - MISSION_CORNER_WINDOW_CM && white && armed)
            Motion_DriveHeadingSpeed(180, MISSION_SPEED_ALIGN_CMS);
        else follow(180, now);
        break;
    }
    default: fail(MISSION_ERR_NODE, now); break;
    }
}

static void dispatch(float dist, uint32_t now)
{
    const RingForwardPlan_t *out = &kRingForwardTable[d3 - 6U];
    const RingReturnPlan_t *back = &kRingReturnTable[out->exit_node - 6U];
    float side = d2 == 4U ? 90.0f : -90.0f;
    float gap = MISSION_RETURN_SIDE == 2U ? -135.0f : 135.0f;
    switch (state)
    {
    case MISSION_INIT_CALIB:
        led(((now - entered) / MISSION_CALIB_LED_PERIOD_MS) & 1U);
        if (now - entered >= MISSION_START_DELAY_MS)
        {
            led(0U);
            MPU6050_ResetYaw(0.0f);
            Track_ResetState();
            enter(MISSION_START_AT_TASK2 ? MISSION_T2_TO_MARK2 : MISSION_T1_TO_MARK1, now);
        }
        break;
    case MISSION_T1_RECOG_D1:
        read_digit(1U, MISSION_FALLBACK_D1, &d1, MISSION_T1_TO_GAP_END, now);
        break;
    case MISSION_T2_RECOG_D2:
        read_digit(2U, MISSION_FALLBACK_D2, &d2, MISSION_T2_TO_CROSS, now);
        break;
    case MISSION_T3_RECOG_D3:
        read_digit(3U, MISSION_FALLBACK_D3, &d3, MISSION_T3_TO_RING_ENTRY, now);
        break;
    case MISSION_T1_TURN_45:
        turn(d1 == 2U ? MISSION_T1_GAP_TURN_DEG : -MISSION_T1_GAP_TURN_DEG,
             MISSION_T1_CROSS_GAP, now);
        break;
    case MISSION_T1_ALIGN_0: turn(0, MISSION_T1_ARC_TO_MAIN, now); break;
    case MISSION_T1_MERGE_MAIN: turn(0, MISSION_T2_TO_MARK2, now); break;
    case MISSION_T2_TURN_BRANCH: turn(side, MISSION_T2_BRANCH_OUT, now); break;
    case MISSION_T2_PENT_TURN: turn(edge_yaw(), MISSION_T2_PENT_EDGE, now); break;
    case MISSION_T2_TURN_BACK_BRANCH: turn(-side, MISSION_T2_BRANCH_BACK, now); break;
    case MISSION_T2_TURN_MAIN: turn(0, MISSION_T3_TO_MARK3, now); break;
    case MISSION_T3_RING_ENTRY_TURN: turn(out->entry_yaw, MISSION_T3_RING_ARC, now); break;
    case MISSION_T4_TURN_DIAG: turn(out->diag_yaw, MISSION_T4_CROSS_O_DASHED, now); break;
    case MISSION_T5_TURN_RETURN_ARC: turn(back->start_yaw, MISSION_T5_RETURN_ARC, now); break;
    case MISSION_T5_TURN_MAIN_180: turn(180, MISSION_T5_MAIN_TO_CROSS, now); break;
    case MISSION_RETURN_T_TURN:
        turn(MISSION_RETURN_SIDE == 2U ? 90 : -90, MISSION_RETURN_R30, now);
        break;
    case MISSION_T5_TURN_GAP_135: turn(gap, MISSION_T5_CROSS_GAP_BACK, now); break;
    case MISSION_T5_ALIGN_180: turn(180, MISSION_T5_TO_START, now); break;
    case MISSION_STOPPING:
        Motion_StopAll();
        if (magnitude(Encoder_GetLeftSpeedCms()) > MISSION_FINISH_SPEED_CMS ||
            magnitude(Encoder_GetRightSpeedCms()) > MISSION_FINISH_SPEED_CMS ||
            magnitude(Motion_GetGyroZ()) > MISSION_TURN_STOP_GZ_DPS)
            still_tick = now;
        if (now - still_tick >= MISSION_SETTLE_MS)
        {
            enter(MISSION_FINISH, now);
            led(1U);
#if MISSION_BUZZER_ENABLE
            HAL_GPIO_WritePin(MISSION_BUZZER_PORT, MISSION_BUZZER_PIN, GPIO_PIN_SET);
#endif
        }
        else if (now - entered >= MISSION_TURN_TIMEOUT_MS)
            fail(MISSION_ERR_TIMEOUT, now);
        break;
    default:
        if (!advancing(now)) return;
        if (state == MISSION_ALIGN_NODE)
        {
            if (dist >= align_cm) pivot(after_align, now);
            else Motion_DriveHeadingSpeed(align_yaw, MISSION_SPEED_ALIGN_CMS);
        }
        else if (state <= MISSION_T1_MERGE_MAIN) task_one(dist, now);
        else if (state <= MISSION_T2_TURN_MAIN) pentagon(dist, side, now);
        else if (state <= MISSION_T4_CROSS_O_DASHED) ring(dist, out, now);
        else home(dist, back, gap, now);
        break;
    }
}

void Mission_Init(void)
{
    Motion_Init(0U);
    led(1U);
    fault = MISSION_OK;
    fault_state = state = MISSION_INIT_CALIB;
    d1 = MISSION_FALLBACK_D1;
    d2 = MISSION_FALLBACK_D2;
    d3 = MISSION_FALLBACK_D3;
    edge = 0U;
#if !MISSION_NO_VISION_MODE
    Vision_Init();
#endif
    Encoder_Init();
    Track_ResetState();
    if (MPU6050_Init() != HAL_OK ||
        MPU6050_CalibrateGyroZ(MISSION_CALIB_SAMPLES, MISSION_CALIB_INTERVAL_MS) != HAL_OK ||
        MPU6050_Update() != HAL_OK)
    {
        fail(MISSION_ERR_IMU, HAL_GetTick());
        return;
    }
    Motion_SetImuOnline(1U);
    last_imu = last_track = HAL_GetTick();
    enter(MISSION_INIT_CALIB, last_imu);
}

void Mission_Step(void)
{
    uint32_t now = HAL_GetTick();
    if (state == MISSION_FINISH || state == MISSION_FAULT)
    {
        /* 完成均匀闪烁，故障按故障编号分组短闪，均锁存至复位。 */
        uint32_t elapsed = now - entered;
        if (state == MISSION_FINISH)
            led((elapsed / MISSION_LED_FINISH_PERIOD_MS) % 2U == 0U);
        else
            led(elapsed % 2500U < (uint32_t)fault * 200U && elapsed % 2500U % 200U < 100U);
        return;
    }
    if (now - last_track < MISSION_TRACK_PERIOD_MS) return;
    last_track = now;
    uint8_t control = now - last_imu >= MISSION_IMU_PERIOD_MS;
    if (control)
    {
        if (now - last_imu > MISSION_IMU_STALE_MS)
        {
            fail(MISSION_ERR_TIMEOUT, now);
            return;
        }
        last_imu = now;
        (void)MPU6050_Update();
        if (!MPU6050_IsOnline(MISSION_IMU_STALE_MS))
        {
            Motion_SetImuOnline(0U);
            fail(MISSION_ERR_IMU, now);
            return;
        }
        Encoder_Update();
    }
    sample_line();
    dispatch(Encoder_GetDistanceCm() - origin, now);
    if (control)
    {
        if (Motion_WheelStalled(HAL_GetTick())) fail(MISSION_ERR_STALL, now);
        else Motion_RunSpeedLoop10ms();
    }
}

Mission_State_t Mission_GetState(void) { return state; }
Mission_Fault_t Mission_GetFault(void) { return fault; }
Mission_State_t Mission_GetFaultState(void) { return fault_state; }

void Mission_GetDigits(uint8_t *first, uint8_t *second, uint8_t *third)
{
    if (first) *first = d1;
    if (second) *second = d2;
    if (third) *third = d3;
}

uint8_t Mission_GetExitNode(void)
{
    return kRingForwardTable[d3 - 6U].exit_node;
}
