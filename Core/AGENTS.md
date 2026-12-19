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
| `Src/track.c` | 五路灰度采样、滤波、误差计算 | 否，手写 |
| `Src/PID.c` | 循迹 PID | 否，手写 |
| `Src/sysmem.c` / `Src/syscalls.c` | GCC/newlib 的 `_sbrk` 与系统调用桩 | 是，勿删（链接需要） |
| `Inc/*` | 头文件 | 见 `Inc/AGENTS.md` |

## 硬件映射（既定事实，改动先问人）

- **左轮**：TIM1_CH1 = PE9，TIM1_CH3 = PE13；方向脚 PE11、PE14。TIM1 预分频 169、周期 999 → PWM 1 kHz。
- **右轮**：TIM2_CH2 = PA1，TIM2_CH3 = PB10；方向脚 PA5、PB11。TIM2 参数同上。
- **五路灰度**：左→右 `S0..S4 = PD3 / PD0 / PD1 / PD2 / PD4`（S1–S3 不按引脚号顺序，`PD3`/`PD4` 为 `GPIO_Input` + `GPIO_PULLUP`）；极性 = 检测到黑线为**高电平**（模块指示灯亮 = 白底），取反收在 `track.c` 内部。
- **HC-SR04**：TRIG = PB15（主循环每 20 ms 拉高约 15 µs），回响 = PB14 → TIM15_CH1 上升沿 / CH2 下降沿输入捕获。
- **按键**：PE1，低电平按下，下降沿切换循迹/跟随；但整段被 `#if CHAOX_KEY_ENABLE` 屏蔽（当前 `0`）——PE1 悬空，随机电平会被当成按下并切进 `MODE_FOLLOW`、刹死整车。**当前无任何路径进 `MODE_FOLLOW`**，板上也未装按键（PE1–PE4 均空，PE1 实测悬空低）。
- **LED**：PA12。有效用途是**十字路口停车/直行对齐/转向期间常亮**（转向确认失败时保持常亮）；`Car_Control_NonBlocking()` 里 10–15 cm 点亮属死代码（该函数无人调用）。
- **时钟**：HSI 16 MHz → PLL（M=4, N=85, R=2）→ 170 MHz。

## 模式状态机

`CarMode_t`：`MODE_TRACK_FORWARD`(0) → `MODE_TURN_AROUND`(1) / `MODE_LOST_BACK`(2) / `MODE_STOP`(3)，`MODE_FOLLOW`(4) 因按键屏蔽**已不可达**；路口新增 `MODE_JUNCTION_STOP`(5) / `MODE_JUNCTION_TURN`(6) / `MODE_JUNCTION_FAILED`(7) / `MODE_JUNCTION_ADVANCE`(8)。`MODE_TRACK_FORWARD` 在 `Track_Read()` 后判 `Track_CrossFlag`（≥3 路稳定黑连续 3 帧，十字/单侧 T，且 `CHAOX_CROSS_STOP=1`）⇒ 停车约 450 ms（LED 亮）→ 直行对齐约 300 ms（`CHAOX_JUNCTION_ADVANCE_MS`，先把靠后的旋转轴心送到路口中心）→ 原地旋转（持续转，名义 900 ms 只用于打开确认窗口；方向由 `CHAOX_JUNCTION_TURN_DIR` 选择，默认左）→ 后期窗口内中心线稳定压线且非多路黑连续 3 帧即停并短刹车 → 清锁存、延时相对重新武装后恢复循迹；最大时长内未确认则 `MODE_JUNCTION_FAILED` 停车锁存（LED 亮）。丢线先保持最后方向前进 400 ms，超时才进 `MODE_LOST_BACK` 后退；进入后每轮先采样，见线即回，超时 400 ms。切换条件与计时常量写在 `Src/main.c`，改之前先看 `Src/AGENTS.md` 里的时序表。

## 编码与生成边界

- 所有 `.c`/`.h` 统一 **UTF-8（无 BOM）、CRLF**，新文件也用 UTF-8 保存（2026-12-14 已从 GBK 全量迁移）。
- CubeMX 生成的 `.c` 只改 `USER CODE` 区；手写模块（motor/track/PID）随意改。
- 新增模块的 `.c` 要同时加进根 `CMakeLists.txt` 的 `target_sources`；头文件放 `Inc/`，已在 include 路径里。
