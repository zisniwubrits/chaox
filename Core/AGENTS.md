# Core — 应用层总览

`Core/` = CubeMX 生成的外设初始化 + 手写控制；构建、编码与硬约束见根 `AGENTS.md`。

## 模块归属

- CubeMX 生成：`main.c`、`gpio.c`、`i2c.c`、`tim.c`、`usart.c`、`stm32g4xx_it.c`、`stm32g4xx_hal_msp.c`、`system_stm32g4xx.c`、`sysmem.c`、`syscalls.c`（后两者链接需要，勿删）。
- 手写：`motor.c`、`track.c`、`PID.c`、`vision_uart.c`、`mpu6050.c`。
- `main.c` 负责外设初始化（含 `MX_USART3_UART_Init()`、`MX_I2C1_Init()`）、主循环与 `CarMode_t` 状态机。`vision_uart.c`、`mpu6050.c` 已编进固件，但 `Vision_Init()`、`MPU6050_Init()` 从未调用，主流程不读写视觉/MPU。

## 硬件映射（既定事实，改动先问人）

- 时钟：HSI 16 MHz → PLL（M=4, N=85, R=2）→ 170 MHz。
- 左轮 TIM1_CH1=PE9、CH3=PE13，方向 PE11/PE14；右轮 TIM2_CH2=PA1、CH3=PB10，方向 PA5/PB11；两定时器预分频 169、周期 999 → 1 kHz PWM。
- 五路灰度：左→右 `S0..S4 = PD3/PD0/PD1/PD2/PD4`，**五路均输入上拉**；黑线=高、白底=低（模块灯亮=白），取反只在 `track.c`。
- HC-SR04：TRIG=PB15，回响 PB14→TIM15 CH1 上升沿/CH2 下降沿捕获；默认 `CHAOX_ULTRASONIC_ENABLE=0`，触发与避障函数整段不编译、主循环不调用（捕获中断仍在，但默认无触发源）。
- 按键 PE1：输入上拉；`CHAOX_KEY_ENABLE=0` 屏蔽按键处理，无路径进 `MODE_FOLLOW`。
- LED PA12：默认流程中路口停车/直行对齐/转向期间常亮，失败时保持常亮；`Car_Control_NonBlocking()` 的 10–15 cm 点亮逻辑随超声关闭不编译且无人调用。
- I2C1：PA15=SCL、PB7=SDA，AF4 开漏上拉，FastMode，Timing `0x40621236`；`MX_I2C1_Init()` 已在 `main()` 调用。
- USART3：PD8=TX、PD9=RX，AF7，115200 8N1，NVIC 优先级 2；`MX_USART3_UART_Init()` 与 `USART3_IRQHandler` 存在。视觉驱动已编译，但 `Vision_Init()` 未调用，未接入主循环/未实车联调。

## 默认模式

上电 `CarMode = MODE_TRACK_FORWARD`，五路循迹 + 路口处理直接运行；没有 Mission 状态机，也没有启动闸门。`CarMode_t` 枚举值：TRACK_FORWARD 0、TURN_AROUND 1、LOST_BACK 2、STOP 3、FOLLOW 4、JUNCTION_STOP 5、JUNCTION_TURN 6、JUNCTION_FAILED 7、JUNCTION_ADVANCE 8。`MODE_FOLLOW` 不可达（按键屏蔽），且自身带 `DistanceTick` 300 ms 新鲜度保护。

顶层流向：循迹 ⇒ 丢线保持前进→后退找线→回循迹；路口 ⇒ 停车（LED 亮）→直行对齐→原地转向→出口确认回循迹，超时则 `MODE_JUNCTION_FAILED` 停车锁存。精确时序、阈值、开关默认值与输出语义只在 `Core/Src/AGENTS.md` 维护；Keil/CMake 登记见根与 `MDK-ARM/AGENTS.md`。