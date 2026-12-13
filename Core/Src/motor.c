#include "motor.h"
#include "tim.h"

#define PWM_MAX 999

/* 全车速度等比缩放百分比：100=原速度，60=慢 40%。改这一个数就能整体调速 */
#define SPEED_SCALE_PCT 100

void LeftMotor(int16_t pwm)
{
    if(pwm < 0)
        pwm = 0;

    if(pwm > PWM_MAX)
        pwm = PWM_MAX;

    pwm = (int16_t)(((int32_t)pwm * SPEED_SCALE_PCT) / 100);

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_11,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,PWM_MAX - pwm);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,PWM_MAX - pwm);
}

void RightMotor(int16_t pwm)
{
    if(pwm < 0)
        pwm = 0;

    if(pwm > PWM_MAX)
        pwm = PWM_MAX;

    pwm = (int16_t)(((int32_t)pwm * SPEED_SCALE_PCT) / 100);

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,PWM_MAX - pwm);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,PWM_MAX - pwm);
}
void LeftMotor_Back(int16_t pwm)
{
    if(pwm < 0) pwm = 0;
    if(pwm > PWM_MAX) pwm = PWM_MAX;

    pwm = (int16_t)(((int32_t)pwm * SPEED_SCALE_PCT) / 100);

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_11,GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,PWM_MAX - pwm);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3, PWM_MAX - pwm);
}
/* 右轮后退未单独实测，按左轮结论对称修改 */
void RightMotor_Back(int16_t pwm)
{
    if(pwm < 0) pwm = 0;
    if(pwm > PWM_MAX) pwm = PWM_MAX;

    pwm = (int16_t)(((int32_t)pwm * SPEED_SCALE_PCT) / 100);

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2, PWM_MAX - pwm);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3, PWM_MAX - pwm);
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
