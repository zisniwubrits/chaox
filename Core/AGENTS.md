# Core — 应用层总览

`Core/` 是本项目唯一会手写代码的地方：CubeMX 生成的外设初始化 + 你自己写的运动控制。构建命令见根 `AGENTS.md`。

## 模块划分

| 文件 | 职责 | 是否 CubeMX 生成 |
|---|---|---|
| `Src/main.c` | 主循环、模式状态机、HC-SR04 回响解析 | 是（含大量用户代码） |
| `Src/gpio.c` / `Src/tim.c` | GPIO 与 TIM1/TIM2/TIM15 初始化 | 是，只改 USER CODE 区 |
| `Src/stm32g4xx_it.c` | 中断入口 | 是，只改 USER CODE 区 |
| `Src/stm32g4xx_hal_msp.c` | 外设底层引脚/时钟 | 是，只改 USER CODE 区 |
| `Src/system_stm32g4xx.c` | 系统时钟变量 | 是，只改 USER CODE 区 |
| `Src/motor.c` | 左右轮 PWM 与方向控制 | 否，手写 |
| `Src/track.c` | 三路灰度采样、滤波、误差计算 | 否，手写 |
| `Src/PID.c` | 循迹 PID | 否，手写 |
| `Src/sysmem.c` / `Src/syscalls.c` | GCC/newlib 的 `_sbrk` 与系统调用桩 | 是，勿删（链接需要） |
| `Inc/*` | 头文件 | 见 `Inc/AGENTS.md` |

## 硬件映射（既定事实，改动先问人）

- **左轮**：TIM1_CH1 = PE9，TIM1_CH3 = PE13；方向脚 PE11、PE14。TIM1 预分频 169、周期 999 → PWM 1 kHz。
- **右轮**：TIM2_CH2 = PA1，TIM2_CH3 = PB10；方向脚 PA5、PB11。TIM2 参数同上。
- **三路灰度**：GPIOD 的 PIN0（左）/ PIN1（中）/ PIN2（右），**高电平 = 黑线**。
- **HC-SR04**：TRIG = PB15（主循环每 20 ms 拉高约 15 µs），回响 = PB14 → TIM15_CH1 上升沿 / CH2 下降沿输入捕获。
- **按键**：PE1，低电平按下，下降沿切换循迹/跟随。
- **LED**：PA12，距离落在 10–15 cm 时点亮。
- **时钟**：HSI 16 MHz → PLL（M=4, N=85, R=2）→ 170 MHz。

## 模式状态机

`CarMode_t`：`MODE_TRACK_FORWARD`(0) → `MODE_TURN_AROUND`(1) / `MODE_LOST_BACK`(2) / `MODE_STOP`(3)，按键切到 `MODE_FOLLOW`(4)。切换条件与计时常量写在 `Src/main.c`，改之前先看 `Src/AGENTS.md` 里的时序表。

## 编码与生成边界

- 所有 `.c`/`.h` 是 **GBK**，新文件也用 GBK 保存。
- CubeMX 生成的 `.c` 只改 `USER CODE` 区；手写模块（motor/track/PID）随意改。
- 新增模块的 `.c` 要同时加进根 `CMakeLists.txt` 的 `target_sources`；头文件放 `Inc/`，已在 include 路径里。