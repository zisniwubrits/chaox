#include "PID.h"

float Kp = 150.0f;
float Ki = 0.0f;
float Kd = 45.0f;
float PID_Calc(float error)
{
    static float last_error = 0;
    static float integral = 0;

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
if(output > 400)
    output = 400;

if(output < -400)
    output = -400;
    return output;
}
