#include "PID.h"

/* 线性平滑比例带 + 一阶低通滤波：
   err = ±2 / ±4 / ±8 / ±12 对应比例输出 ±44 / ±88 / ±176 / ±260（限幅 ±260），
   避免小误差直接打满饱和导致开关式猛摆；低通滤波平滑离散跳变并抑制 D 项尖峰。 */
#define PID_OUT_LIMIT 260.0f

float Kp = 22.0f;
float Ki = 0.0f;
float Kd = 8.0f;

static float last_error = 0.0f;
static float integral = 0.0f;
static float filtered_err = 0.0f;

void PID_Reset(void)
{
    integral = 0.0f;
    last_error = 0.0f;
    filtered_err = 0.0f;
}

float PID_Calc(float error)
{
    filtered_err = 0.65f * filtered_err + 0.35f * error;

    integral += filtered_err;

    if(integral > 50.0f)
        integral = 50.0f;

    if(integral < -50.0f)
        integral = -50.0f;

    float output =
            Kp * filtered_err
          + Ki * integral
          + Kd * (filtered_err - last_error);

    last_error = filtered_err;

    if(output > PID_OUT_LIMIT)
        output = PID_OUT_LIMIT;

    if(output < -PID_OUT_LIMIT)
        output = -PID_OUT_LIMIT;

    return output;
}
