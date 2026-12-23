# Core — 应用层总览

构建与硬约束见根 `AGENTS.md`。

## 模块分工

- `Src/main.c`：初始化与入口调度；顶部宏按 `TRACK_SMOKE > IMU_SMOKE > MISSION > 旧 CarMode` 选择：当前 `CHAOX_TRACK_SMOKE_TEST=1u` → `Mission_TrackSmokeTest_Init/Step()`；`CHAOX_IMU_SMOKE_TEST=1` → `Mission_ImuSmokeTest_Init/Step()`；`CHAOX_MISSION_ENABLE=1u` → `Mission_Init()/Mission_Step()`；三者都不成立才编译旧五路循迹/路口状态机（回退）。
- `Src/mission.c` + `Inc/mission.h` / `mission_config.h`：赛题任务状态机、非阻塞运动原语及 IMU/循迹冒烟测试；速度、航向、几何、超时等可调参数集中在 `mission_config.h`。
- `Src/vision_uart.c`：USART3 视觉协议；`Src/mpu6050.c`：I2C4 驱动、零偏校准、航向积分。
- `Src/motor.c` / `track.c` / `PID.c`：手写执行器、灰度与 PID；mission 用灰度与电机但调参走 `mission_config.h`，`PID.c` 只服务旧回退。
- CubeMX 生成：`gpio.c`、`tim.c`、`usart.c`、`i2c.c`、`stm32g4xx_it.c`、`stm32g4xx_hal_msp.c`、`system_stm32g4xx.c`、`sysmem.c`、`syscalls.c`；后两者链接需要，勿删。

## 硬件映射（既定事实，改动先问人）

- 时钟：HSI 16MHz → PLL（M=4,N=85,R=2）→ 170MHz。
- 左轮 TIM1_CH1=PE9、CH3=PE13，方向 PE11/PE14；右轮 TIM2_CH2=PA1、CH3=PB10，方向 PA5/PB11；两定时器预分频 169、周期 999。
- 五路灰度：左→右 S0..S4 = PD3/PD0/PD1/PD2/PD4，五路均为输入上拉；黑线输出高、白底低（模块灯亮=白），取反只在 `track.c`。
- HC-SR04：TRIG=PB15、回响=PB14→TIM15 输入捕获；宏 `CHAOX_ULTRASONIC_ENABLE=0`，均不启用，仅保留硬件映射。
- 按键：PE1 低电平按下；`CHAOX_KEY_ENABLE=0` 屏蔽，无按键，旧 `MODE_FOLLOW` 不可达。
- LED：PA12；mission 上电校准快闪、识别停车常亮、任务完成规律闪；旧路口流程停车/转向/失败指示；诊断模式实时反映瞬时压黑。
- 视觉：USART3 PD8(TX)/PD9(RX)，AF7，115200 8N1，中断接收（优先级 2）；诊断日志也用 `huart3`。
- IMU：I2C4 SCL=PC6、SDA=PC7，AF8 开漏上拉；`MPU6050_Init()` 把 `hi2c4` 重配为 100kHz Standard Mode 并启用数字滤波。
- 蜂鸣器：PC4 预留，`MISSION_BUZZER_ENABLE=0` 未启用。

## 编译层级与参数归属

- 优先级 `TRACK_SMOKE > IMU_SMOKE > MISSION > 旧回退`；旧回退仅在三个宏都为 0 时编译，保留五路循迹、丢线后退、路口停车→对齐→转向→确认/失败锁存，宏与时序以 `main.c` 为准。
- 改任务/调试行为先改宏：赛题速度、几何、超时、`MISSION_NO_VISION_MODE`、`MISSION_IMU_SMOKE_PRINT_UART`、`MISSION_RETURN_SIDE` 都在 `mission_config.h`；诊断/冒烟开关在 `main.c` 顶部；灰度/PID/电机数值在各自 `.c`。

## 生成边界

- CubeMX 文件只改 `USER CODE` 区；新模块 `Inc/<m>.h` + `Src/<m>.c` 并加入根 `CMakeLists.txt` 的 `target_sources`；编码与临时文件规则见根 `AGENTS.md`。