#include "motor.h"
#include "tim.h"

#define PWM_MAX 999

/* 编译期电机总开关（临时测试用）：1 = 忽略所有 pwm 入参，四个电机函数一律输出安全停转
 * （四个方向脚全高 + 四路 CCR = PWM_MAX，与 Motor_Stop() 完全一致）；0 = 原行为。
 * 要恢复电机输出，把这里改回 0 重编即可。 */
#define CHAOX_MOTOR_DISABLE 1

/* 全车速度等比缩放百分比：100=原速度，60=慢 40%。改这一个数就能整体调速 */
#define SPEED_SCALE_PCT 100

static uint16_t Motor_ScaleToCCR(int16_t pwm)
{
    int32_t scaled;

    if(pwm < 0)
        pwm = 0;

    scaled = ((int32_t)pwm * SPEED_SCALE_PCT) / 100;

    if(scaled < 0)
        scaled = 0;

    if(scaled > PWM_MAX)
        scaled = PWM_MAX;

    return (uint16_t)(PWM_MAX - scaled);
}

void LeftMotor(int16_t pwm)
{
    uint16_t ccr = Motor_ScaleToCCR(pwm);

    if(CHAOX_MOTOR_DISABLE)
    {
        Motor_Stop();
        return;
    }

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_11,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,ccr);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,ccr);
}

void RightMotor(int16_t pwm)
{
    uint16_t ccr = Motor_ScaleToCCR(pwm);

    if(CHAOX_MOTOR_DISABLE)
    {
        Motor_Stop();
        return;
    }

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,ccr);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,ccr);
}
void LeftMotor_Back(int16_t pwm)
{
    uint16_t ccr = Motor_ScaleToCCR(pwm);

    if(CHAOX_MOTOR_DISABLE)
    {
        Motor_Stop();
        return;
    }

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_11,GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,ccr);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,ccr);
}
/* 右轮后退未单独实测，按左轮结论对称修改 */
void RightMotor_Back(int16_t pwm)
{
    uint16_t ccr = Motor_ScaleToCCR(pwm);

    if(CHAOX_MOTOR_DISABLE)
    {
        Motor_Stop();
        return;
    }

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,ccr);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,ccr);
}
void Motor_Stop(void)
{
    // 方向脚必须先复位成前进电平（全高）再拉满 CCR：四路 H:H 才是刹车；否则后退后方向脚仍为低，本函数会变成反向满速恒通
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_11,GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET);

    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,PWM_MAX);
}
