# Core/Inc — 接口约定

只放声明/类型；新模块 Inc/<m>.h→Src/<m>.c→根 CMakeLists.txt。

- main.h / tim.h / gpio.h：HAL、Error_Handler、htim1/2/15、MX_*_Init。
- motor.h：四电机函数、Motor_Stop。
- track.h：Track_Read、Track_ResetState、Track_ClearCrossFlag、Track_ReadMiddleSensor；Track_Error、Lost_Flag、LastDirection、MiddleSensor、Track_CrossFlag；瞬时：Track_IsSensorBlack、Track_BlackCount、Track_IsAllBlack、Track_IsAllWhite、Track_IsLeftBranch、Track_IsRightBranch、Track_IsJunctionPattern。
- PID.h：PID_Calc/PID_Reset；Kp/Ki/Kd 非 static、无 extern/setter。
- mission.h：枚举、Mission_Init/Step、Mission_ImuSmokeTest_Init/Step、Mission_TrackSmokeTest_Init/Step。
- mission_config.h：唯一调参入口（速度/航向/几何/超时/NO_VISION/fallback/MISSION_RETURN_SIDE）。
- vision_uart.h / mpu6050.h：视觉协议/统计；I2C4、WHO_AM_I。
- usart.h / i2c.h：huart3/hi2c4、MX_USART3_UART_Init/MX_I2C4_Init。
- stm32g4xx_hal_conf.h：HAL 开关；开模块同步 cmake/stm32cubemx/CMakeLists.txt。
- stm32g4xx_it.h：中断声明。