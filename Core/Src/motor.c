#include "motor.h"
#include "tim.h"

#define PWM_MAX 999

void LeftMotor(int16_t pwm)
{
    if(pwm < 0)
        pwm = 0;

    if(pwm > PWM_MAX)
        pwm = PWM_MAX;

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

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_SET);
    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_SET);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,PWM_MAX - pwm);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,PWM_MAX - pwm);
}
void LeftMotor_Back(int16_t pwm)
{
    if(pwm < 0) pwm = 0;
    if(pwm > PWM_MAX) pwm = PWM_MAX;

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_11,GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOE,GPIO_PIN_14,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,pwm);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3, pwm);
}
void RightMotor_Back(int16_t pwm)
{
    if(pwm < 0) pwm = 0;
    if(pwm > PWM_MAX) pwm = PWM_MAX;

    HAL_GPIO_WritePin(GPIOA,GPIO_PIN_5,GPIO_PIN_RESET);

    HAL_GPIO_WritePin(GPIOB,GPIO_PIN_11,GPIO_PIN_RESET);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2, pwm);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3, pwm);
}
void Motor_Stop(void)
{
    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_1,PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim1,TIM_CHANNEL_3,PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_2,PWM_MAX);

    __HAL_TIM_SET_COMPARE(&htim2,TIM_CHANNEL_3,PWM_MAX);
}
