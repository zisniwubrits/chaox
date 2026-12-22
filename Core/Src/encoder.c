#include "encoder.h"
#include "tim.h"
#include <stddef.h>

/*
 * 双轮正交编码器驱动：
 *   - 左轮：TIM3 (PB4 / PB5)，16 位定时器 TI12 编码器模式
 *   - 右轮：TIM4 (PD12 / PD13)，16 位定时器 TI12 编码器模式
 */

static Encoder_Data_t s_enc_data;
static uint32_t       s_enc_last_tick = 0U;

void Encoder_Init(void)
{
    (void)HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    (void)HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    Encoder_Reset();
}

void Encoder_Reset(void)
{
    __HAL_TIM_SET_COUNTER(&htim3, 0U);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);

    s_enc_data.left_total  = 0;
    s_enc_data.right_total = 0;
    s_enc_data.left_delta  = 0;
    s_enc_data.right_delta = 0;
    s_enc_data.left_cps    = 0.0f;
    s_enc_data.right_cps   = 0.0f;
    s_enc_data.left_cms    = 0.0f;
    s_enc_data.right_cms   = 0.0f;
    s_enc_data.dist_cm     = 0.0f;

    s_enc_last_tick = HAL_GetTick();
}

void Encoder_Update(void)
{
    int16_t  raw_left;
    int16_t  raw_right;
    int32_t  delta_left;
    int32_t  delta_right;
    uint32_t now;
    uint32_t dt_ms;

    raw_left = (int16_t)__HAL_TIM_GET_COUNTER(&htim3);
    __HAL_TIM_SET_COUNTER(&htim3, 0U);

    raw_right = (int16_t)__HAL_TIM_GET_COUNTER(&htim4);
    __HAL_TIM_SET_COUNTER(&htim4, 0U);

    delta_left  = (int32_t)raw_left * (int32_t)(ENCODER_LEFT_SIGN);
    delta_right = (int32_t)raw_right * (int32_t)(ENCODER_RIGHT_SIGN);

    s_enc_data.left_delta  = (int16_t)delta_left;
    s_enc_data.right_delta = (int16_t)delta_right;
    s_enc_data.left_total  += delta_left;
    s_enc_data.right_total += delta_right;

    now   = HAL_GetTick();
    dt_ms = (uint32_t)(now - s_enc_last_tick);
    if (dt_ms > 0U)
    {
        float inv_dt_s = 1000.0f / (float)dt_ms;

        s_enc_last_tick      = now;
        s_enc_data.left_cps  = (float)delta_left * inv_dt_s;
        s_enc_data.right_cps = (float)delta_right * inv_dt_s;
        s_enc_data.left_cms  = s_enc_data.left_cps / ENCODER_COUNTS_PER_CM;
        s_enc_data.right_cms = s_enc_data.right_cps / ENCODER_COUNTS_PER_CM;
    }

    s_enc_data.dist_cm = 0.5f * ((float)s_enc_data.left_total + (float)s_enc_data.right_total)
                         / ENCODER_COUNTS_PER_CM;
}

void Encoder_GetData(Encoder_Data_t *out)
{
    if (out != NULL)
    {
        *out = s_enc_data;
    }
}

float Encoder_GetDistanceCm(void)
{
    return s_enc_data.dist_cm;
}

float Encoder_GetLeftSpeedCms(void)
{
    return s_enc_data.left_cms;
}

float Encoder_GetRightSpeedCms(void)
{
    return s_enc_data.right_cms;
}
