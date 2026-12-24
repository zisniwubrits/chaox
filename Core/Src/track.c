#include "track.h"

/*
 * 五路灰度循迹。
 *
 * 实测接线（2026-12-13 经 SWD 逐路遮挡确认，切勿按引脚号排序）：
 *   位置:  S0左1   S1左2   S2中间  S3右2   S4右1
 *   引脚:  PD3     PD0     PD1     PD2     PD4
 *   权重:  +2      +1       0      -1      -2
 *
 * 电平：检测到黑线时探头输出高电平 1，白底输出低电平 0（模块指示灯"亮"=检测到白）。
 * 因此 Track_ReadRaw() 内部做了取反，返回值 0 仍表示"该路检测到黑"。
 */

#define TRACK_NUM 5

/* 中间那一路在数组中的下标 */
#define TRACK_MIDDLE_IDX 2

int8_t Track_Error = 0;
uint8_t Lost_Flag = 0;

static const int8_t Track_Weight[TRACK_NUM] = {2, 1, 0, -1, -2};

/* 每路一份 5 位历史与滞回稳定输出（1=白底，0=黑线），防止压边抖动导致丢帧死锁 */
static uint8_t Track_History[TRACK_NUM] = {0x1F, 0x1F, 0x1F, 0x1F, 0x1F};
static uint8_t Track_Stable[TRACK_NUM]  = {1, 1, 1, 1, 1};

int8_t LastDirection = 0;   /* +1 线在左（左弯）, -1 线在右（右弯） */
int8_t MiddleSensor = 1;    /* 1 中间见到白底, 0 中间压在黑线上 */

static uint8_t LostCnt = 0;


/* 路口识别标志：1 = 检测到 ≥4 路稳定黑（十字/短横线），只能由 Track_ClearCrossFlag() 清除 */
uint8_t Track_CrossFlag = 0;

/* 连续路口帧计数：仅在 ≥4 路稳定黑帧累加，正常帧/全白帧清零 */
static uint8_t Track_CrossCnt = 0;

/* 连续多少帧 ≥4 路稳定黑判为路口：必须是**连续**帧，中间只要夹了一帧全白或正常帧就重新计数。
   与 MISSION_CROSS_BLACK_MIN_CNT=4U 对齐，3 路连续压黑不再误冻结误差，正常计算重心。
   实测取 2 时，相隔很远的两次孤立黑帧会凑满计数并锁存，故提到 3。 */
#define TRACK_CROSS_CNT 3

/* 五路中至少 4 路稳定黑即视为横向黑带（十字/短横线） */
#define TRACK_CROSS_MIN 4

/* 读第 idx 路探头的原始电平：1 白底，0 黑线 */
static uint8_t Track_ReadRaw(uint8_t idx)
{
    switch(idx)
    {
        case 0:  return (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_3) == GPIO_PIN_RESET) ? 1 : 0;
        case 1:  return (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_0) == GPIO_PIN_RESET) ? 1 : 0;
        case 2:  return (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_1) == GPIO_PIN_RESET) ? 1 : 0;
        case 3:  return (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_2) == GPIO_PIN_RESET) ? 1 : 0;
        default: return (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_4) == GPIO_PIN_RESET) ? 1 : 0;
    }
}


/* 瞬时判断：五路当前是否同时压黑。保留但不再用于起步免疫（改用 Track_IsJunctionPattern），不走 Track_Filter。
   返回 1 = 五路全黑，0 = 至少一路是白。取反逻辑沿用 Track_ReadRaw 的约定（0 = 检测到黑）。 */
uint8_t Track_IsAllBlack(void)
{
    uint8_t i;
    for(i = 0; i < TRACK_NUM; i++)
    {
        if(Track_ReadRaw(i) != 0)
            return 0;   /* 有一路是白 */
    }
    return 1;
}


/* 瞬时读取 5 路原始灰度，返回当前压黑的路数（0..5）。
   不走 Track_Filter，极性与 Track_IsAllBlack() 一致（引脚高电平=黑线，Track_ReadRaw()==0）。 */
uint8_t Track_BlackCount(void)
{
    uint8_t i;
    uint8_t black = 0;

    for(i = 0; i < TRACK_NUM; i++)
    {
        if(Track_ReadRaw(i) == 0)
            black++;
    }

    return black;
}


/* 瞬时读取第 idx 路灰度（不走滤波）：idx = 0..4 对应左->右 S0(PD3)..S4(PD4)。
   该路识别到黑线返回 1U，白底或越界返回 0U（与 Track_BlackCount 同极性）。 */
uint8_t Track_IsSensorBlack(uint8_t idx)
{
    if(idx >= TRACK_NUM)
        return 0U;

    return (Track_ReadRaw(idx) == 0U) ? 1U : 0U;
}


/* 滤波后读取第 idx 路灰度：idx = 0..4 对应左->右 S0(PD3)..S4(PD4)。
   该路稳定识别到黑线返回 1U，白底或越界返回 0U。 */
uint8_t Track_IsSensorBlackFiltered(uint8_t idx)
{
    if(idx >= TRACK_NUM)
        return 0U;

    return (Track_Stable[idx] == 0U) ? 1U : 0U;
}


/* 瞬时判断（不走滤波）：左侧三路 S0、S1、S2 同时压黑返回 1，否则 0（与 Track_BlackCount 同极性） */
uint8_t Track_IsLeftBranch(void)
{
    return (Track_ReadRaw(0) == 0U && Track_ReadRaw(1) == 0U && Track_ReadRaw(2) == 0U) ? 1U : 0U;
}


/* 瞬时判断（不走滤波）：右侧三路 S2、S3、S4 同时压黑返回 1，否则 0（与 Track_BlackCount 同极性） */
uint8_t Track_IsRightBranch(void)
{
    return (Track_ReadRaw(2) == 0U && Track_ReadRaw(3) == 0U && Track_ReadRaw(4) == 0U) ? 1U : 0U;
}


/* 瞬时路口判据（不走滤波）：五路中黑的路数 ≥ TRACK_CROSS_MIN 返回 1，否则 0。
   用于起步免疫：压在横带/十字/单侧 T 上上电时先不武装路口判定。约定沿用 Track_ReadRaw（0 = 检测到黑）。 */
uint8_t Track_IsJunctionPattern(void)
{
    uint8_t i;
    uint8_t black = 0;

    for(i = 0; i < TRACK_NUM; i++)
    {
        if(Track_ReadRaw(i) == 0)
            black++;
    }

    return (black >= TRACK_CROSS_MIN) ? 1 : 0;
}


/* 瞬时判断：五路当前是否全部为白（用于"抬起车"解锁路口锁存），不走 Track_Filter。
   返回 1 = 五路全白，0 = 至少一路压黑。约定沿用 Track_ReadRaw（0 = 检测到黑）。 */
uint8_t Track_IsAllWhite(void)
{
    uint8_t i;
    for(i = 0; i < TRACK_NUM; i++)
    {
        if(Track_ReadRaw(i) == 0)
            return 0;   /* 有一路压黑 */
    }
    return 1;
}


/* 5 位多数表决滞回滤波：返回 0 稳定黑线，1 稳定白底（不丢帧，防止静止压边抖动卡死） */
static uint8_t Track_Filter(uint8_t level, uint8_t *history, uint8_t *stable)
{
    uint8_t h = (uint8_t)(((*history << 1) | (level ? 1U : 0U)) & 0x1FU);
    uint8_t ones = 0U;
    uint8_t tmp = h;

    *history = h;

    while(tmp != 0U)
    {
        ones = (uint8_t)(ones + (tmp & 1U));
        tmp >>= 1;
    }

    if(ones >= 4U)
        *stable = 1U;
    else if(ones <= 1U)
        *stable = 0U;

    return *stable;
}


uint8_t Track_Read(void)
{
    uint8_t f[TRACK_NUM];
    uint8_t i;
    uint8_t BlackCnt = 0;
    int16_t WeightSum = 0;
    int16_t err;

    for(i = 0; i < TRACK_NUM; i++)
    {
        f[i] = Track_Filter(Track_ReadRaw(i), &Track_History[i], &Track_Stable[i]);
    }

    for(i = 0; i < TRACK_NUM; i++)
    {
        if(f[i] == 0)
        {
            BlackCnt++;
            WeightSum += Track_Weight[i];
        }
    }

    if(BlackCnt == 0)
    {
        /* 全白：丢线，误差沿用上一次的结果 */
        if(LostCnt < 0xFFU)
            LostCnt++;

        if(LostCnt >= 3)
            Lost_Flag = 1;
        else
            Lost_Flag = 0;

        /* 全白帧同样打断"连续全黑"：否则相隔很远的两次孤立全黑也能凑满计数并锁存停车 */
        Track_CrossCnt = 0;

        MiddleSensor = 1;
        return 1;
    }

    if(BlackCnt >= TRACK_CROSS_MIN)
    {
        /* 任意至少 4 路压黑：十字/短横线横向黑带，误差沿用上一次的结果 */
        LostCnt = 0;
        Lost_Flag = 0;
        MiddleSensor = 1;

        /* 路口判定：连续 TRACK_CROSS_CNT 帧 ≥4 路稳定黑即置位，之后锁存 */
        if(Track_CrossCnt < 0xFF)
            Track_CrossCnt++;

        if(Track_CrossCnt >= TRACK_CROSS_CNT)
            Track_CrossFlag = 1;

        return 1;
    }

    /* 正常帧（1–3 路压黑，非全白）：连续路口计数清零 */
    Track_CrossCnt = 0;

    /* 意外孤立杂点过滤：2–3 路压黑时若出现不连续黑块，仅保留最可信的一段连续黑块 */
    if(BlackCnt >= 2 && BlackCnt <= 3)
    {
        uint8_t seg_start[3];
        uint8_t seg_len[3];
        uint8_t seg_cnt = 0;

        i = 0;
        while(i < TRACK_NUM)
        {
            if(f[i] == 0)
            {
                uint8_t start = i;
                while(i < TRACK_NUM && f[i] == 0)
                    i++;
                seg_start[seg_cnt] = start;
                seg_len[seg_cnt] = (uint8_t)(i - start);
                seg_cnt++;
            }
            else
            {
                i++;
            }
        }

        if(seg_cnt > 1)
        {
            uint8_t best = 0;
            uint8_t found_mid = 0;
            uint8_t s;

            /* 优先保留包含中间传感器 S2 的连续黑块 */
            for(s = 0; s < seg_cnt; s++)
            {
                if(seg_start[s] <= TRACK_MIDDLE_IDX &&
                   (uint8_t)(seg_start[s] + seg_len[s]) > TRACK_MIDDLE_IDX)
                {
                    best = s;
                    found_mid = 1;
                    break;
                }
            }

            /* 若均不含 S2，保留离上一次有效误差/方向最近的一段（同距离优先长段、再优先近中） */
            if(!found_mid)
            {
                int16_t ref_err = (Track_Error != 0)
                                ? (int16_t)Track_Error
                                : (int16_t)((int16_t)LastDirection * 4);
                int16_t best_dist = 0x7FFF;
                uint8_t best_len = 0;
                int16_t best_abs = 0x7FFF;

                for(s = 0; s < seg_cnt; s++)
                {
                    int16_t wsum = 0;
                    int16_t seg_err;
                    int16_t dist;
                    int16_t abs_seg;
                    uint8_t k;

                    for(k = seg_start[s]; k < (uint8_t)(seg_start[s] + seg_len[s]); k++)
                        wsum += Track_Weight[k];

                    if(wsum >= 0)
                        seg_err = (int16_t)((wsum * 8 + seg_len[s]) / (int16_t)(seg_len[s] * 2));
                    else
                        seg_err = (int16_t)((wsum * 8 - seg_len[s]) / (int16_t)(seg_len[s] * 2));

                    dist = seg_err - ref_err;
                    if(dist < 0)
                        dist = (int16_t)(-dist);

                    abs_seg = (seg_err < 0) ? (int16_t)(-seg_err) : seg_err;

                    if(dist < best_dist ||
                       (dist == best_dist && seg_len[s] > best_len) ||
                       (dist == best_dist && seg_len[s] == best_len && abs_seg < best_abs))
                    {
                        best = s;
                        best_dist = dist;
                        best_len = seg_len[s];
                        best_abs = abs_seg;
                    }
                }
            }

            /* 滤除其余杂点段，重算 BlackCnt 与 WeightSum，保证与 f[] 一致 */
            BlackCnt = 0;
            WeightSum = 0;
            for(i = 0; i < TRACK_NUM; i++)
            {
                if(i >= seg_start[best] && i < (uint8_t)(seg_start[best] + seg_len[best]))
                {
                    f[i] = 0;
                    BlackCnt++;
                    WeightSum += Track_Weight[i];
                }
                else
                {
                    f[i] = 1;
                }
            }
        }
    }

    LostCnt = 0;
    Lost_Flag = 0;
    MiddleSensor = (f[TRACK_MIDDLE_IDX] == 0) ? 0 : 1;

    if(BlackCnt == 1 && f[0] == 0)
    {
        /* 只剩最左一路压线：正表示线在左，该向左转 */
        err = 12;
    }
    else if(BlackCnt == 1 && f[4] == 0)
    {
        /* 只剩最右一路压线 */
        err = -12;
    }
    else
    {
        /* 权重中心 * 4，四舍五入到整数：err = round(WeightSum * 4 / BlackCnt) */
        if(WeightSum >= 0)
            err = (int16_t)((WeightSum * 8 + BlackCnt) / (int16_t)(BlackCnt * 2));
        else
            err = (int16_t)((WeightSum * 8 - BlackCnt) / (int16_t)(BlackCnt * 2));
    }

    if(err < -12)
        err = -12;

    if(err > 12)
        err = 12;

    Track_Error = (int8_t)err;

    if(err < 0)
        LastDirection = -1;
    else if(err > 0)
        LastDirection = 1;

    return 1;
}


uint8_t Track_ReadMiddleSensor(void)
{
    /* 中间那一路是 PD1 */
    if(HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_1) == GPIO_PIN_SET)
        return 0;   /* 黑线（检测到黑=高电平） */

    return 1;       /* 白底 */
}


/* 清除十字路口标志：锁存只能由外部显式调用本函数解除 */
void Track_ClearCrossFlag(void)
{
    Track_CrossFlag = 0;
    Track_CrossCnt = 0;
}


/* 复位循迹动态状态：切回循迹模式时调用，清零误差、丢线与路口锁存计数，并按当前瞬时电平对齐滤波状态 */
void Track_ResetState(void)
{
    uint8_t i;

    for(i = 0; i < TRACK_NUM; i++)
    {
        uint8_t raw = Track_ReadRaw(i);
        Track_Stable[i]  = raw;
        Track_History[i] = (raw != 0U) ? 0x1FU : 0x00U;
    }

    Track_Error = 0;
    Lost_Flag = 0;
    LostCnt = 0;
    Track_CrossFlag = 0;
    Track_CrossCnt = 0;
}
