#include "PID.h"

/* 细线（0.75–0.9 cm）防摆：增益与输出限幅都比原来小。
   BaseSpeed=400 是电机起转门槛、直行速度不变；输出夹 ±200 后
   左/右 = 400 ∓ pid，外侧最高 600、内侧最低 200，差速幅值减半。
   主循环没有固定采样周期，D 项按"每轮"差分，Kd 取小值防噪声放大。 */
#define PID_OUT_LIMIT 200.0f

float Kp = 60.0f;
float Ki = 0.0f;
float Kd = 10.0f;

static float last_error = 0.0f;
static float integral = 0.0f;

void PID_Reset(void)
{
    integral = 0.0f;
    last_error = 0.0f;
}

float PID_Calc(float error)
{
    integral += error;

    if(integral > 50)
        integral = 50;

    if(integral < -50)
        integral = -50;

    float output =
            Kp * error
          + Ki * integral
          + Kd * (error - last_error);

    last_error = error;

    if(output > PID_OUT_LIMIT)
        output = PID_OUT_LIMIT;

    if(output < -PID_OUT_LIMIT)
        output = -PID_OUT_LIMIT;

    return output;
}
