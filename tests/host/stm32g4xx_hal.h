#pragma once
#include <stdint.h>
#include <stddef.h>

typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
#define GPIO_PIN_RESET 0
#define GPIO_PIN_SET 1
#define GPIOA 0
#define GPIOD 3
#define GPIO_PIN_0 1
#define GPIO_PIN_1 2
#define GPIO_PIN_2 4
#define GPIO_PIN_3 8
#define GPIO_PIN_4 16
#define GPIO_PIN_12 4096
uint32_t HAL_GetTick(void);
int HAL_GPIO_ReadPin(int port, int pin);
void HAL_GPIO_WritePin(int port, int pin, int value);
