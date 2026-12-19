# Core/Src — 实现细节

改控制行为都在这一层。构建命令见根 `AGENTS.md`；引脚与定时器映射见 `../AGENTS.md`。

## main.c — 主循环与模式机

一个 `while(1)` 顺序执行，没有 RTOS、没有固定周期：

1. `HC_SR04_NonBlocking()`：每 20 ms 给 PB15 一个约 15 µs 的 TRIG 脉冲。
2. `PID_Calc(Track_Error)`：每轮都算，不判 `Track_Error` 是否更新。
3. 按键处理整段被 `#if CHAOX_KEY_ENABLE` 包住（`main.c:80` 当前 **0**）：板上 PE1 悬空，随机电平会被当成按下、切进 `MODE_FOLLOW` 并 `Motor_Stop()` 刹死整车，故禁用。**现在没有任何代码路径能进 `MODE_FOLLOW`**，`case MODE_FOLLOW` 是死分支，留给将来焊上按键。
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
| 丢线 → 保持前进 → 后退修正 | 全白先保持最后方向前进 `CHAOX_LOST_FORWARD_MS`（400 ms），超时才进 `MODE_LOST_BACK` 后退；进入后每轮先 `Track_Read()`，见线即 `Motor_Stop()`+`HAL_Delay(40)` 回循迹，否则后退到 **400 ms** 超时（同样 40 ms 刹车） | `LostForwardTick` / `Mode_Back_Tick` |
| 十字路口处理 | ≥3 路稳定黑连续 3 帧（十字/单侧 T）置 `Track_CrossFlag` 且 `CHAOX_CROSS_STOP=1` ⇒ `MODE_JUNCTION_STOP` 停车 `CHAOX_JUNCTION_STOP_MS`（450 ms）+LED 常亮 → `MODE_JUNCTION_ADVANCE` 以 `BaseSpeed` 直行 `CHAOX_JUNCTION_ADVANCE_MS`（300 ms；转后中心线在车左→加大、在车右→减小）后先 `Motor_Stop()`+短刹车再进入 `MODE_JUNCTION_TURN`；原地持续旋转（`CHAOX_JUNCTION_TURN_DIR` 0=左/1=右，速度 `CHAOX_JUNCTION_TURN_SPEED`；名义 `CHAOX_JUNCTION_TURN_MS` 只用于打开确认窗口）；`CHAOX_JUNCTION_CONFIRM_WINDOW_MS` 窗口内中心线稳定压线且非多路黑连续 `CHAOX_JUNCTION_CONFIRM_CNT` 帧即 `Motor_Stop()`+短刹车并恢复循迹；到 `CHAOX_JUNCTION_TURN_MAX_MS` 仍未确认则 `MODE_JUNCTION_FAILED` 停车锁存（LED 常亮），没有抬车自动解锁。推进/转向期间不判路口、不进丢线逻辑，每轮 `Track_ClearCrossFlag()` | `MODE_TRACK_FORWARD` / `MODE_JUNCTION_*` |
| 整机停机 | `CHAOX_RUN_TIMEOUT_MS`（**默认 `0u` = 关**），非 0 时上电后超时 | `StartTick` |
| 跟随档位（当前不可达） | >15 cm 前进 / <10 cm 后退 / 其间停止，速度 180 | `MODE_FOLLOW` |

> ⚠️ **两个超时现在都编译期关闭**：`CHAOX_RUN_TIMEOUT_MS`、`CHAOX_TURN_TIMEOUT_MS` 均为 `0u`（`main.c:108/110`），判据外面都套了 `!= 0u &&`，所以「上电 60 s 停机」「30 s 强制掉头」都不再生效。`StartTick` 已在 `main.c:341` 赋值，不再是恒 0。**别把它们当安全网依赖**：没有任何自动停机兜底；若重新打开 `CHAOX_RUN_TIMEOUT_MS`，`MODE_STOP` 分支不调用 `Track_Read()` 且板上 PE1–PE4 无按键，进得去出不来。细节见 `status/STATE.md`。

### 临时测试开关（排查完必须置回 0）

- `CHAOX_BOOT_SPIN_TEST`（`main.c:103`，当前 `0`）：上电后 `LeftMotor_Back(BaseSpeed)` + `RightMotor(BaseSpeed)` 等幅原地左转，无限循环；用来量转弯半径，实测 **17 cm**（轮距约 25 cm，理论下限 12.5 cm，差在圆心偏右后轮、四轮抓地不均，不再优化）。
- `CHAOX_LEFT_TEST`（`main.c:99`，当前 `0`）：右轮全程 `Motor_Stop()` 刹车，左轮按 `kLeftTest[]` 的 7 组 `(PE11, PE14, TIM1 CCR)` 逐条试，LED 闪 N 下 = 第 N 步；用来查左轮转向/抱死。车要架起来。
- `CHAOX_CROSS_STOP`（当前 `1`）：十字路口处理总开关，置 0 只忽略路口、继续循迹。

### 全局量约定

`BaseSpeed`(400)、`back_Speed`(400，即 40% 起转门槛)、`FindLineCnt`、`UpEdge`/`DownEdge`/`distance`（volatile，中断里写）、`ModeTick`/`Mode_Back_Tick`/`StartTick`、`flag`；路口状态新增 `CrossArmTick`/`JunctionStopTick`/`JunctionAdvanceTick`/`JunctionTurnTick`/`JunctionSpinActive`/`JunctionConfirmCnt`（均 `main.c` 内部）。新增全局量放 `main.c` 顶部 `USER CODE BEGIN PV` 区，并在 `Core/Inc` 里给外部使用者加 `extern`。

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
- 全白（`BlackCnt==0`）与 ≥3 路稳定黑（`TRACK_CROSS_MIN=3`，任意至少 3 路的十字/单侧 T 横带）都**沿用上一次 `Track_Error`** 并提前 `return`；全白时 `LostCnt` 累加，连续 3 次置 `Lost_Flag = 1`，任何有效组合清零。正常循迹线宽只压 1–2 路。
- **十字路口**：≥3 路稳定黑帧连续累加 `Track_CrossCnt`，达 `TRACK_CROSS_CNT=3` 置 `Track_CrossFlag=1` 并锁存；**全白帧与正常帧都把计数清零**（否则相隔很远的两次孤立路口帧也能凑满）。唯一清除入口是 `Track_ClearCrossFlag()`，`MODE_LOST_BACK` 与 `MODE_JUNCTION_*` 每轮都调用它（前者丢弃倒车误检，后者防转向时扫过横带再次锁存）。
- `MiddleSensor`：中间 S2 压线 = 0、白底 = 1（全白/路口帧按 1 处理），掉头判定与路口出口确认都用它。
- `Track_ReadMiddleSensor()` 是另一份直接读 PD1 的实现（内部已取反）；主流程只在路口转向出口确认时用它要求"当前中心仍压线"。
- `LastDirection` 由 err 符号推导（`err<0 → -1`、`err>0 → +1`），`MODE_LOST_BACK` 用它的符号选后退修正方向；这套符号与「`err>0` = 线在左」是否真正对齐**尚未实测**，改丢线回退前先确认。
- 胶带宽 **0.75–0.9 cm（约为原 1.5–1.8 cm 的一半）**、五路间距 < 1 cm：线宽已与路距接近，单路/少数路压黑更常见（未按新线宽实测）；配 `Kp=60`、限幅 ±200，`|err|≥4` 才会打满（`60×4=240`）。
- 起步免疫判据用瞬时 `Track_IsJunctionPattern()`（五路中 ≥3 路当前压黑，不走滤波）；`Track_IsAllBlack()` 保留但不再用于起步免疫。

## motor.c — 电机输出

- `PWM_MAX 999`，比较值写成 `PWM_MAX - pwm`（驱动是低有效），pwm 入参先夹到 0..999。
- **全局调速**：`SPEED_SCALE_PCT`（当前 `100`，即不缩放）在夹限幅之后统一乘，四个函数（`LeftMotor`/`RightMotor`/`LeftMotor_Back`/`RightMotor_Back`）共用。只改这一个数即整车等比调速：当前 100% ⇒ 直行 `BaseSpeed=400` → `400/999` ≈ **40% 占空比**；循迹 PID 输出夹 ±200，实际为 `400±200` → **60% / 20%**（不是 80%/0%）。内侧低于 40% 起转门槛时仍停转。
- **起转门槛**：实测占空比 <40%（`pwm < 400`）电机不转，24% 时轮子完全不动；后退修正一律取 400/650，别再往下调。
- `LeftMotor`：PE11/PE14 置高，比较值 `PWM_MAX - pwm`；`RightMotor`：PA5/PB11 置高，比较值同为 `PWM_MAX - pwm`（TIM2_CH2/CH3）。
- `LeftMotor_Back` / `RightMotor_Back`：方向脚置低，比较值同样写 `PWM_MAX - pwm` —— 漏掉这次反相时 40% 会直接抱死，已修。**右轮后退未单独实测**，按左轮结论对称改。
- `Motor_Stop()` **先把四个方向脚置高（`H:H` 刹车）再把四通道写 `PWM_MAX`**，等价于 `LeftMotor(0)+RightMotor(0)`。顺序不能反、方向脚不能省：只压 CCR 而不复位方向脚时，"后退之后调用 `Motor_Stop()`"会变成 `L:H` = **反向满速恒通**，等于没停（这是修过的真实缺陷）。
- 加减速、斜率限制目前没有，别在调用方假装它有。

## PID.c — 循迹 PID

- 参数：`Kp=60`、`Ki=0`、`Kd=10`，都是 `PID.c` 顶部的**非 `static` 全局量**（有外部链接），但 `PID.h` 只声明了 `PID_Calc`，全仓库**没有 `extern` 声明、也没有 setter** ⇒ 实际只能在 `PID.c` 改初值再重编；要在运行时改，先到 `PID.h` 加 `extern` 或 setter。细线防摆下调增益，`BaseSpeed` 未动、直行速度不变。
- 积分夹在 ±50，输出夹在 **±200**（`#define PID_OUT_LIMIT 200.0f`），所以循迹时一侧最高 600、另一侧最低 200，都在 0..999 内；不再是 ±400 的满差速。
- `last_error` / `integral` 是函数静态量，**没有 dt**：D 项按"每轮主循环"差分，采样周期随主循环耗时浮动。改控制效果前先认清这点，加固定周期采样要连调用处一起改。

## sysmem.c / syscalls.c

GCC + newlib 的 `_sbrk` 与系统调用桩，由 CubeMX 生成，链接需要。`_sbrk` 依赖链接脚本里的 `_end` / `_estack` / `_Min_Stack_Size`，改 `STM32G474XX_FLASH.ld` 时这三个符号名不能动。当前固件没有 `printf`，不需要 `-u _printf_float`。
