# Core — 应用层总览

`Core/` 放 CubeMX 外设骨架与手写控制；构建与硬约束见根 `AGENTS.md`。

## 模块分工

- `Src/main.c`：初始化与调度入口；默认 `CHAOX_MISSION_ENABLE=1u` 每轮 `Mission_Step()`；`CHAOX_IMU_SMOKE_TEST=1` 只跑 IMU 冒烟测试；两者都 0 才编译旧 `CarMode` 循迹/路口状态机（回退）。
- `Src/mission.c` + `Inc/mission.h` / `mission_config.h`：5 项任务状态机与非阻塞运动原语（实线/虚线/定航向/原地转向）；速度/航向/几何/超时标定全在 `mission_config.h`。
- `Src/vision_uart.c`：USART3 视觉协议（二进制帧/ASCII、阶段过滤、投票）；`Src/mpu6050.c`：I2C4 驱动、零偏校准、航向积分。
- `Src/motor.c` / `track.c` / `PID.c`：手写执行器、灰度与 PID，mission 与旧回退共用。
- CubeMX 生成：`gpio.c`、`tim.c`、`usart.c`、`i2c.c`、`stm32g4xx_it.c`、`stm32g4xx_hal_msp.c`、`system_stm32g4xx.c`、`sysmem.c`、`syscalls.c`；后两者链接需要，勿删。

## 硬件映射（既定事实，改动先问人）

- 时钟：HSI 16MHz → PLL（M=4,N=85,R=2）→ 170MHz。
- 左轮 TIM1_CH1=PE9、CH3=PE13，方向 PE11/PE14；右轮 TIM2_CH2=PA1、CH3=PB10，方向 PA5/PB11；两定时器预分频 169、周期 999（1kHz PWM）。
- 五路灰度：左→右 S0..S4 = PD3/PD0/PD1/PD2/PD4，均输入上拉；黑线输出高、白底低（模块灯亮=白），取反只在 `track.c`。
- HC-SR04：TRIG=PB15、回响=PB14→TIM15 输入捕获；当前未启用（回退宏 `CHAOX_ULTRASONIC_ENABLE=0`）。
- 按键：PE1 低电平按下；`CHAOX_KEY_ENABLE=0` 屏蔽，板上无按键（PE1 实测悬空），旧 `MODE_FOLLOW` 不可达。
- LED：PA12；mission 状态/完成提示，旧路口流程停车/转向/失败指示。
- 视觉：USART3 PD8/PD9，115200 8N1，中断接收（PD8 TX、PD9 RX），接 AIoTDK UART0。
- IMU：I2C4 SCL=PC6、SDA=PC7；`MPU6050_Init()` 会重配为 100kHz + 数字滤波。
- 蜂鸣器：PC4 预留，`MISSION_BUZZER_ENABLE=0` 未启用。

## 默认任务与旧回退

- 默认 mission：`Mission_Init()` 后每轮 `Mission_Step()`，无 RTOS；当前 `MISSION_NO_VISION_MODE=1U`，不调用 `Vision_Init`，识别点停车后用 `mission_config.h` 预设数字；USART3 仍可能输出调试行（`MISSION_IMU_SMOKE_PRINT_UART`）。置 0 才走视觉请求/超时回退。
- mission 含实线/虚线、定航向、原地转向与五边形/圆环/返程；IMU 失联时原地转向立即停机等待恢复。
- 旧回退只在两个宏都为 0 时编译，保留五路循迹、丢线后退、路口停车→对齐→转向→确认/失败锁存；宏与时序以 `main.c` 为准。

## 生成边界

- CubeMX 文件只改 `USER CODE` 区；新模块 `Inc/<m>.h` + `Src/<m>.c` 并加入根 `CMakeLists.txt` 的 `target_sources`；编码与临时文件规则见根 `AGENTS.md`。
