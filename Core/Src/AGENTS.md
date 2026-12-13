# Core/Src — 实现细节

改控制行为都在这一层。构建命令见根 `AGENTS.md`；引脚与定时器映射见 `../AGENTS.md`。

## main.c — 主循环与模式机

一个 `while(1)` 顺序执行，没有 RTOS、没有固定周期：

1. `HC_SR04_NonBlocking()`：每 20 ms 给 PB15 一个约 15 µs 的 TRIG 脉冲。
2. `PID_Calc(Track_Error)`：每轮都算，不判 `Track_Error` 是否更新。
3. 读 PE1 按键下降沿：翻转 `FollowFlag`，在 `MODE_FOLLOW` 与 `MODE_TRACK_FORWARD` 之间切。
4. 停机保护 `CHAOX_RUN_TIMEOUT_MS`：**默认 `0u` = 关闭**；非 0 时才按 `HAL_GetTick()-StartTick` 判超时，且 `flag==1`（按键按过一次）后永久失效。
5. `switch(CarMode)` 执行当前模式。

`HAL_TIM_IC_CaptureCallback`（同文件）只处理 TIM15：CH1 记上升沿，CH2 记下降沿，`distance = pulse_width / 58.0f`（cm）。

### 时序表（改这些先问人）

| 行为 | 常量 / 条件 | 位置 |
|---|---|---|
| 正常循迹 → 掉头 | `CHAOX_TURN_TIMEOUT_MS`（**默认 `0u` = 关**），非 0 时超时强制掉头 | `ModeTick` |
| 掉头结束判定 | 中间传感器连续 3 次压线，且已过 500 ms | `FindLineCnt` |
| 掉头防卡死 | 5 s 超时后强制回循迹 | `ModeTick` |
| 掉头停车缓冲 | `HAL_Delay(80)`，阻塞 | `MODE_TURN_AROUND` |
| 丢线 → 后退修正 | `Lost_Flag==1`，后退 300 ms 后回循迹 | `Mode_Back_Tick` |
| 整机停机 | `CHAOX_RUN_TIMEOUT_MS`（**默认 `0u` = 关**），非 0 时上电后超时 | `StartTick` |
| 跟随档位 | >15 cm 前进 / <10 cm 后退 / 其间停止，速度 180 | `MODE_FOLLOW` |

> ⚠️ **两个超时现在都编译期关闭**：`CHAOX_RUN_TIMEOUT_MS`、`CHAOX_TURN_TIMEOUT_MS` 均为 `0u`（`main.c:86/88`），判据外面都套了 `!= 0u &&`，所以「上电 60 s 停机」「30 s 强制掉头」都不再生效。`StartTick` 已在 `main.c:289` 赋值，不再是恒 0。**别把它们当安全网依赖**：没有任何自动停机兜底；若重新打开 `CHAOX_RUN_TIMEOUT_MS`，`MODE_STOP` 分支不调用 `Track_Read()` 且板上 PE1–PE4 无按键，进得去出不来。细节见 `status/STATE.md`。

### 全局量约定

`BaseSpeed`(400)、`back_Speed`(200)、`FindLineCnt`、`UpEdge`/`DownEdge`/`distance`（volatile，中断里写）、`ModeTick`/`Mode_Back_Tick`/`StartTick`、`flag`。新增全局量放 `main.c` 顶部 `USER CODE BEGIN PV` 区，并在 `Core/Inc` 里给外部使用者加 `extern`。

`Car_Control_NonBlocking()` 目前无人调用，改避障逻辑前先确认这一点。

## track.c — 五路灰度与误差

五路**按物理位置**排列（不是按引脚号），中间 S1–S3 故意乱序接，最容易接错：

| 位置 | 左1 S0 | 左2 S1 | 中间 S2 | 右2 S3 | 右1 S4 |
|---|---|---|---|---|---|
| 引脚 | PD3 | PD0 | PD1 | PD2 | PD4 |
| 权重 | +2 | +1 | 0 | -1 | -2 |

- **极性**：探头检测到**黑线输出高电平 1**，白底输出**低电平 0**；模块指示灯"亮" = 检测到**白**。之前按"黑 = 低电平 0"写的逻辑整条反了，车会往错误方向打轮。
- 取反只做在 `Track_ReadRaw()` 与 `Track_ReadMiddleSensor()` 内部：**`Track_ReadRaw()` 返回值 0 一律表示"该路检测到黑"**。下游（滤波、权重、±12 特例、丢线判据、`MiddleSensor`）全部按 0=黑 写，不要在各处再取反一次。
- `Track_Filter()` 每路维护 8 位历史（初值 `0xFF` = 稳定白）：`0x00` 返回 0（稳定黑）、`0xFF` 返回 1（稳定白）、其余返回 2（未稳定）。任一路未稳定 → 本轮整轮 `return`，不更新任何状态。
- 误差：`err = round(WeightSum / BlackCnt * 4)`（权重用上表），再夹到 ±12。`err > 0` 表示黑线偏**左**、该向**左**转：`main.c` 写 `LeftMotor(BaseSpeed - pid)` / `RightMotor(BaseSpeed + pid)`，左慢右快即左转。
- 特例：只剩 S0 单路黑 ⇒ `err = +12`；只剩 S4 单路黑 ⇒ `err = -12`。
- 全白（`BlackCnt==0`）与五路全黑（横线/宽线）都**沿用上一次 `Track_Error`** 并提前 `return`；全白时 `LostCnt` 累加，连续 3 次置 `Lost_Flag = 1`，任何有效组合清零。
- `MiddleSensor`：中间 S2 压线 = 0、白底 = 1（全白/全黑按 1 处理），掉头判定用它。
- `Track_ReadMiddleSensor()` 是另一份直接读 PD1 的实现（内部已取反），主流程没调用它。
- `LastDirection` 由 err 符号推导（`err<0 → -1`、`err>0 → +1`），`MODE_LOST_BACK` 用它的符号选后退修正方向；这套符号与「`err>0` = 线在左」是否真正对齐**尚未实测**，改丢线回退前先确认。
- 胶带宽 1.5–1.8 cm、五路间距 < 1 cm → **"恰好一路压线"物理上很难做到**，正常工况是 2–3 路同时压黑，`err` 多在 ±4（个别相邻组合 ±6）；配 `Kp=150`，`|err|>=3` 就可能打满 ±400 限幅（`150×4=600` 早已越界）。

## motor.c — 电机输出

- `PWM_MAX 999`，比较值写成 `PWM_MAX - pwm`（驱动是低有效），pwm 入参先夹到 0..999。
- **全局调速**：`SPEED_SCALE_PCT`（当前 `100`，即不缩放）在夹限幅之后统一乘，四个函数（`LeftMotor`/`RightMotor`/`LeftMotor_Back`/`RightMotor_Back`）共用。只改这一个数即整车等比调速：当前 100% ⇒ 直行 `BaseSpeed=400` → `400/999` ≈ **40% 占空比**，满差速 `400±400` → **80% / 0%**。注意内侧 0% 在 1 kHz 下等于停转，满差速时转弯内侧轮不转。
- `LeftMotor`：PE11/PE14 置高 + TIM1_CH1/CH3；`LeftMotor_Back`：两脚置低，比较值直接写 `pwm`。
- `RightMotor` / `RightMotor_Back`：PA5/PB11 + TIM2_CH2/CH3，逻辑同上。
- `Motor_Stop()` **先把四个方向脚置高（`H:H` 刹车）再把四通道写 `PWM_MAX`**，等价于 `LeftMotor(0)+RightMotor(0)`。顺序不能反、方向脚不能省：只压 CCR 而不复位方向脚时，"后退之后调用 `Motor_Stop()`"会变成 `L:H` = **反向满速恒通**，等于没停（这是修过的真实缺陷）。
- 加减速、斜率限制目前没有，别在调用方假装它有。

## PID.c — 循迹 PID

- 参数：`Kp=150`、`Ki=0`、`Kd=45`，都是 `PID.c` 顶部的**非 `static` 全局量**（有外部链接），但 `PID.h` 只声明了 `PID_Calc`，全仓库**没有 `extern` 声明、也没有 setter** ⇒ 实际只能在 `PID.c` 改初值再重编；要在运行时改，先到 `PID.h` 加 `extern` 或 setter。
- 积分夹在 ±50，输出夹在 **±400**（等于 `BaseSpeed`，所以满差速时一侧到 0、另一侧到 800，都在 0..999 内，不再有线性区外的截断）。
- `last_error` / `integral` 是函数静态量，**没有 dt**：D 项按"每轮主循环"差分，采样周期随主循环耗时浮动。改控制效果前先认清这点，加固定周期采样要连调用处一起改。

## sysmem.c / syscalls.c

GCC + newlib 的 `_sbrk` 与系统调用桩，由 CubeMX 生成，链接需要。`_sbrk` 依赖链接脚本里的 `_end` / `_estack` / `_Min_Stack_Size`，改 `STM32G474XX_FLASH.ld` 时这三个符号名不能动。当前固件没有 `printf`，不需要 `-u _printf_float`。
