#ifndef __MOTOR_H
#define __MOTOR_H

#include "main.h"

void LeftMotor(int16_t pwm);
void RightMotor(int16_t pwm);
void LeftMotor_Back(int16_t pwm);
void RightMotor_Back(int16_t pwm);

void Motor_Stop(void);
#endif
