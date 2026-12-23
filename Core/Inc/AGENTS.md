# Core/Inc — 接口层

头文件放声明，extern 变量定义在 .c；改签名同步实现/调用。仅 PID.h 不含 main.h。

- `motor.h`：LeftMotor、RightMotor、LeftMotor_Back、RightMotor_Back、Motor_Stop，int16_t pwm。
- `track.h`：Track_Read（0=未稳定；1=稳定帧含全白/多路黑）、Track_ResetState、Track_ReadMiddleSensor、Track_IsAllBlack、Track_IsJunctionPattern、Track_IsAllWhite 未用、Track_ClearCrossFlag；Track_Error/Lost_Flag/LastDirection/MiddleSensor/Track_CrossFlag。
- `PID.h`：PID_Calc(float)、PID_Reset；Kp/Ki/Kd 为 PID.c 非 static 全局量，无 extern/setter。
- `i2c.h`、`usart.h`：hi2c1/MX_I2C1_Init；huart3/MX_USART3_UART_Init。
- `vision_uart.h`：视觉 API；二进制+ASCII、投票3、帧50ms、TX20ms；未调用。
- `mpu6050.h`：MPU6050 API；0x68、±2g、±500°/s、100Hz、DLPF≈44Hz；未调用。
- `stm32g4xx_hal_conf.h`：HAL 开关 I2C/TIM/UART/GPIO/DMA/FLASH/PWR；加模块同步 conf、cmake/stm32cubemx/CMakeLists.txt。
- 另含 CubeMX main/tim/gpio 头。
- guard `#ifndef __XXX_H`；TRIG_PIN/LED_PIN 在 main.c；ResetState 清锁存，不清历史/LastDirection/MiddleSensor。