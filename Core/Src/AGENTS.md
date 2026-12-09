# Core/Src — 实现细节

改控制行为都在这一层。构建命令见根 `AGENTS.md`；引脚与定时器映射见 `../AGENTS.md`。

## main.c — 主循环与模式机

一个 `while(1)` 顺序执行，没有 RTOS、没有固定周期：

1. `HC_SR04_NonBlocking()`：每 20 ms 给 PB15 一个约 15 µs 的 TRIG 脉冲。
2. `PID_Calc(Track_Error)`：每轮都算，不判 `Track_Error` 是否更新。
3. 读 PE1 按键下降沿：翻转 `FollowFlag`，在 `MODE_FOLLOW` 与 `MODE_TRACK_FORWARD` 之间切。
4. 60 s 停机保护：`flag==1` 时永久失效（按键按过一次就关掉）。
5. `switch(CarMode)` 执行当前模式。

`HAL_TIM_IC_CaptureCallback`（同文件）只处理 TIM15：CH1 记上升沿，CH2 记下降沿，`distance = pulse_width / 58.0f`（cm）。

### 时序表（改这些先问人）

| 行为 | 常量 / 条件 | 位置 |
|---|---|---|
| 正常循迹 → 掉头 | 运行满 30 s | `ModeTick` |
| 掉头结束判定 | 中间传感器连续 3 次压线，且已过 500 ms | `FindLineCnt` |
| 掉头防卡死 | 5 s 超时后强制回循迹 | `ModeTick` |
| 掉头停车缓冲 | `HAL_Delay(80)`，阻塞 | `MODE_TURN_AROUND` |
| 丢线 → 后退修正 | `Lost_Flag==1`，后退 300 ms 后回循迹 | `Mode_Back_Tick` |
| 整机停机 | 上电 60 s | `StartTick` |
| 跟随档位 | >15 cm 前进 / <10 cm 后退 / 其间停止，速度 180 | `MODE_FOLLOW` |

### 全局量约定

`BaseSpeed`(400)、`back_Speed`(200)、`FindLineCnt`、`UpEdge`/`DownEdge`/`distance`（volatile，中断里写）、`ModeTick`/`Mode_Back_Tick`/`StartTick`、`flag`。新增全局量放 `main.c` 顶部 `USER CODE BEGIN PV` 区，并在 `Core/Inc` 里给外部使用者加 `extern`。

`Car_Control_NonBlocking()` 目前无人调用，改避障逻辑前先确认这一点。

## track.c — 三路灰度与误差

- 采样 `GPIOD` PIN0/PIN1/PIN2，**高电平 = 黑线**，低电平 = 白底。
- `ReadFilter()` 用 3 位历史窗口去抖：全 0 返回 0（白），全 1 返回 1（黑），过渡态返回 2 → 本次不做判断、直接返回。
- `Track_Error` 取值：`-12`（仅左传感器压线）、`-4`（左+中）、`0`（中）、`+4`（中+右）、`+12`（仅右）。负误差 = 线在左。
- 全黑（三个都 1）：沿用上次的 `Track_Error`，不更新 `Last_Error` 以外的东西。
- 全白：`LostCnt` 累加，连续 3 次置 `Lost_Flag = 1`；任何有效组合都会清零。
- `LastDirection`（-1 左 / +1 右）供 `MODE_LOST_BACK` 决定后退时往哪边修正。
- `MiddleSensor` 是"中间传感器是否压线"的镜像（压线 = 0），掉头判定用它。
- `Track_ReadMiddleSensor()` 是另一份直接读 PIN1 的实现，主流程没用它。

## motor.c — 电机输出

- `PWM_MAX 999`，比较值写成 `PWM_MAX - pwm`（驱动是低有效），pwm 入参先夹到 0..999。
- `LeftMotor`：PE11/PE14 置高 + TIM1_CH1/CH3；`LeftMotor_Back`：两脚置低，比较值直接写 `pwm`。
- `RightMotor` / `RightMotor_Back`：PA5/PB11 + TIM2_CH2/CH3，逻辑同上。
- `Motor_Stop()` 把四个通道全写 `PWM_MAX`，即占空比归零；不复位方向脚。
- 加减速、斜率限制目前没有，别在调用方假装它有。

## PID.c — 循迹 PID

- 参数：`Kp=80`、`Ki=0`、`Kd=45`，都是可写全局量，可在运行时改。
- 积分夹在 ±50，输出夹在 ±250（正好对应 `BaseSpeed ± pid` 后仍在线性区）。
- `last_error` / `integral` 是函数静态量，**没有 dt**：D 项按"每轮主循环"差分，采样周期随主循环耗时浮动。改控制效果前先认清这点，加固定周期采样要连调用处一起改。

## sysmem.c / syscalls.c

GCC + newlib 的 `_sbrk` 与系统调用桩，由 CubeMX 生成，链接需要。`_sbrk` 依赖链接脚本里的 `_end` / `_estack` / `_Min_Stack_Size`，改 `STM32G474XX_FLASH.ld` 时这三个符号名不能动。当前固件没有 `printf`，不需要 `-u _printf_float`。