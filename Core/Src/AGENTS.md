# Core/Src — 实现细节

构建/引脚见根；时序与开关在此维护。

## main.c — 主循环与模式机

无 RTOS、非固定周期；`nowTick != LastTrackTick` 置 `trackSampleDue`，循迹按 1 ms 节拍采样。每轮：超声（`CHAOX_ULTRASONIC_ENABLE` 为 1 时）→取 tick/算节拍标志→按键（`CHAOX_KEY_ENABLE` 为 1 时）→整机超时（非 0 且 `flag==0`）→`switch(CarMode)`。`StartTick` 初始化赋值，`flag` 仅按键回调置 1。

`PID_Calc((float)Track_Error)` 只在 `MODE_TRACK_FORWARD` 且本帧 `Track_Read()` 返回 1 时调用，随后 `LeftMotor(BaseSpeed-pid)` / `RightMotor(BaseSpeed+pid)`；未到节拍或任一路未稳定不刷新。`HC_SR04_NonBlocking()`、`Car_Control_NonBlocking()` 默认不编译、主循环不调用；`HAL_TIM_IC_CaptureCallback` 仍解析 TIM15 CH1 上升/CH2 下降，无触发源。

### 时序与阈值

宏名省略 `CHAOX_` 前缀。

| 行为 | 规则 |
|---|---|
| 超时 | `RUN_TIMEOUT_MS`/`TURN_TIMEOUT_MS` 默认 0u 关，带 `!=0` 门控：无自动停机、无强制掉头。 |
| 掉头 | 中间稳定黑连续 3 次且过 500 ms 停，`HAL_Delay(80)`；5000 ms 防卡死；仅超时可切入。 |
| 丢线前进 | 全白连续 3 次置 `Lost_Flag`，沿用旧 `Track_Error` 做 PID 前进；`LOST_FORWARD_MS=400` 后进 `MODE_LOST_BACK`。 |
| 后退找线 | 每 1 ms 采样清路口；见线即 `Motor_Stop()`+`HAL_Delay(40)` 回循迹；否则按 `LastDirection` 差速（>0 左后400/右后650，<0 相反，=0 双400），400 ms 超时后同样刹车并 `Track_ResetState()`/`PID_Reset()`。 |
| 路口 | `Track_CrossFlag` 且 `CROSS_STOP=1` ⇒ 停 `JUNCTION_STOP_MS=450`→直行 `JUNCTION_ADVANCE_MS=300`→`Motor_Stop()`+`JUNCTION_BRAKE_MS=40`→原地转；各步 1 ms 采样清路口、不判路口。 |
| 转向 | `JUNCTION_TURN_SPEED=450`，`JUNCTION_TURN_DIR` 0=左（默认）/1=右；`JUNCTION_TURN_MS=900` 只开确认窗口：最后 `JUNCTION_CONFIRM_WINDOW_MS=250`（`elapsed>=650`）。确认须 `MiddleSensor==0`、瞬时 `Track_ReadMiddleSensor()==0`、`Track_IsJunctionPattern()==0`，仅 `trackUpdated` 累计；连续 `JUNCTION_CONFIRM_CNT=3` 帧 ⇒ 停+40 ms 刹车、`Track_ResetState()`+`PID_Reset()`、回循迹并重新免疫。超 `JUNCTION_TURN_MAX_MS=1400` 未确认 ⇒ `MODE_JUNCTION_FAILED`：`Motor_Stop()`+LED 常亮锁存，只能复位/断电。重新武装：`CrossArmTick` 起 ≥`CROSS_REARM_DELAY_MS=600` 且瞬时 <3 路压黑，或满 `CROSS_ARM_MS=3000` 兜底；上电同样免疫。 |
| 跟随（不可达） | 需 `distanceReady && distance>0` 且距 `DistanceTick` ≤300 ms：>15 cm 前进 180、<10 cm 后退 180、否则停；按键屏蔽无入口。`MODE_STOP` 仅 `LeftMotor(0)`/`RightMotor(0)`，不读线、无按键软件出口。 |

默认：`ULTRASONIC_ENABLE=0`、`KEY_ENABLE=0`、`SMOKE_TEST=0`、`LEFT_TEST=0`、`BOOT_SPIN_TEST=0`、`RUN_TIMEOUT_MS=0u`、`TURN_TIMEOUT_MS=0u`、`CROSS_STOP=1`（前缀 `CHAOX_`）。`CHAOX_CROSS_STOP` 是功能总开关（0 只忽略路口停车），不要求归零；其余测试开关用完回 0 重编重烧。

- `CHAOX_SMOKE_TEST=1`：六段诊断 左前100%→左前60%→左后60%→右前100%→右前60%→右后60%，末 `MODE_STOP`。
- `CHAOX_BOOT_SPIN_TEST=1`：无限左后退+右前进，绕过状态机。`CHAOX_LEFT_TEST=1`：右轮刹车，左轮按 `kLeftTest[]` 7 组 `(PE11,PE14,CCR)` 循环并闪 LED 步号，须架车。
- **无电机禁用开关**：CMake 与 `motor.c` 均无 `CHAOX_MOTOR_DISABLE`；上电即按循迹输出，调试须架高车轮或断动力电源。

## track.c — 五路灰度与误差

- 权重 `+2,+1,0,-1,-2`；`Track_Filter()` 每路 8 位历史（初值 `0xFF`）：`0x00` 黑，`0xFF` 白，其余未稳定；任一路未稳定 → 整轮 `return 0` 不更新状态。
- `Track_Read()` 0=未稳定，1=稳定帧（含全白、≥3 路黑）；全白/多路黑帧沿用旧 `Track_Error` 且 `MiddleSensor=1`。全白连续 3 次置 `Lost_Flag`；≥3 路稳定黑连续 3 帧锁存 `Track_CrossFlag`；正常帧与全白帧清 `Track_CrossCnt`。
- 误差 `round(WeightSum/BlackCnt*4)` 夹 ±12；单 S0 黑 `+12`、单 S4 黑 `-12`；`err>0` 线在左。取反只在 `Track_ReadRaw()`/`Track_ReadMiddleSensor()`（内部 0=黑）；`MiddleSensor` 中间压线=0；后者只供路口出口确认。
- `LastDirection` 仅在 `err≠0` 时更新（`<0→-1`，`>0→+1`），`err=0` 保留旧值；`MODE_LOST_BACK` 按它差速。右轮后退未单独实测。
- `Track_ClearCrossFlag()` 与 `Track_ResetState()` 都清路口锁存；后者另清 `Track_Error`/`Lost_Flag`/`LostCnt`，但不清 `Track_History`/`LastDirection`/`MiddleSensor`，不是完整复位。
- `Track_IsAllBlack()`/`Track_IsAllWhite()` 无调用；`Track_IsJunctionPattern()` 仅用于起步/转向免疫，无抬车解锁。

## motor.c — 电机输出

- `PWM_MAX=999`、`SPEED_SCALE_PCT=100`；`Motor_ScaleToCCR()`：负值置 0→乘比例→夹 0..999→返回 `999-scaled`；`pwm` 0..999 是调用约定非预夹；CCR 是高电平时间、驱动低有效。
- 前进两方向脚高、后退两脚低；`pwm=400` 对应 CCR=599；起转门槛 `<40%`（pwm<400）；`BaseSpeed`/`back_Speed=400`，后退差速 400/650，转向 450，直行 400；`RightMotor_Back()` 未单独实测；无斜率限制。
- `Motor_Stop()` 必须先四方向脚置高再四路 CCR 写 999；顺序反了或省方向脚会让后退后调用变成反向满速。等同四轮同时零输出（刹车，非滑行）。

## PID.c — 循迹 PID

- `Kp=60.0f`、`Ki=0.0f`、`Kd=10.0f` 非 static 全局量；`integral`/`last_error` 静态；积分夹 ±50、输出夹 ±200；无 dt，D 项按每次 `PID_Calc()` 调用差分；只能改源码重编。`PID_Reset()` 清两状态量，回循迹/掉头完成/路口成功会调用。