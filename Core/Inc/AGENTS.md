# Core/Inc — 接口约定

头文件只放声明/类型；新模块 `Inc/<m>.h` → `Src/<m>.c` → 根 `CMakeLists.txt` `target_sources`。

- `track.h`：`Track_ResetState()` 复位滤波/丢线/路口/锁存；`Track_CrossFlag` 用 `Track_ClearCrossFlag()` 清（也清计数）。
- `motor.h`：四个电机函数与 `Motor_Stop()`，`pwm` 0..999。
- `PID.h`：仅 `PID_Calc/PID_Reset`；`Kp/Ki/Kd` 是 `PID.c` 非 static 全局、无 extern/setter，改初值重编；切换循迹需 `PID_Reset()`。
- `mission.h`/`mission_config.h`：任务枚举、`Mission_Init/Step`、getter、IMU 冒烟观测；标定见 `mission_config.h`。
- `vision_uart.h`/`mpu6050.h`：协议/统计；I2C4、WHO_AM_I、校准/航向。
- `usart.h`/`i2c.h`：`huart3`/`hi2c4` 与 `MX_*_Init()`。
- `stm32g4xx_hal_conf.h`：HAL 模块开关；增删模块同步 `cmake/stm32cubemx/CMakeLists.txt`。
- `main.h`/`tim.h`/`gpio.h`：HAL 入口、`Error_Handler()`、句柄与 `MX_*_Init()`；业务别进 `main.h`。
- 共享变量在 Inc `extern`、定义留 `.c`；头文件不定义变量；引脚/配置宏复用才提升。
