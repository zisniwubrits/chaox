# Core/Src — 实现层不变量

构建见根 `AGENTS.md`；引脚/时钟映射见 `../AGENTS.md`。

## 当前默认诊断

- `main.c` 顶部 `CHAOX_TRACK_SMOKE_TEST=1u` 是**编译期**选择、当前默认 1：上电即 `Mission_TrackSmokeTest_Init()`，主循环每轮 `Mission_TrackSmokeTest_Step()`，无运行时退出。`CHAOX_MISSION_ENABLE=1u` 仍在但被覆盖；置 `CHAOX_TRACK_SMOKE_TEST=0u`（且 `CHAOX_IMU_SMOKE_TEST=0u`）才恢复 mission。模式内只调 `Motor_Stop()`，不调用四个输出函数；即使 `CHAOX_MOTOR_DISABLE=0` 也全程停转。
- `Mission_TrackSmokeTest_Init()`：`Motor_Stop()`、`Track_ResetState()`、LED 灭，经 `huart3` 发一次含引脚与图例的 banner。
- `Mission_TrackSmokeTest_Step()`：每轮 `Motor_Stop()`；1ms `Track_Read()`；LED 反映**任意一路瞬时压黑**（`Track_BlackCount()>0`）；每 100ms 阻塞打印：`[TRK] [.....] S0:… S4:… | cnt=… err=… dir=… lost=… cross=…`；`#/.`、S0..S4、`cnt` 取瞬时 `Track_IsSensorBlack`，其余取滤波状态；打印后 `cross!=0` 即 `Track_ClearCrossFlag()`。

## 默认 mission

- `Mission_Init()`：`Motor_Stop()`、LED、条件 `Vision_Init()`、`MPU6050_Init()` + 上电静止零偏校准、`ResetYaw`、`Track_ResetState()`、`PID_Reset()`、预置 fallback。`Mission_Step()` 非阻塞：10ms `MPU6050_Update()`（在线时）、1ms `Track_Read()`。
- `MISSION_NO_VISION_MODE=1U`：不初始化视觉，识别点停车等 `MISSION_NO_VISION_PAUSE_MS` 后用 `MISSION_FALLBACK_D1/D2/D3`；设 0 才发视觉请求并按 `MISSION_RECOG_TIMEOUT_MS` 回退。
- 实线循迹用误差查表 PWM + 起步轻推 + 陀螺仪阻尼，原地转向用 `MISSION_TURN_KP/KD` 的 IMU 闭环；`mission.c` 只调 `PID_Reset()`、**不调 `PID_Calc()`**，别改 `PID.c` 调 mission。
- USART3 日志与视觉互斥：`[MIS]` 仅在 `NO_VISION!=0 && MISSION_IMU_SMOKE_PRINT_UART!=0` 时编译，真实视觉（NO_VISION=0）自动关闭，勿重开；`[IMU]`/`[TRK]` 也走 `huart3`。

## IMU 冒烟

- `Mission_ImuSmokeTest_Init(CHAOX_IMU_SMOKE_MOTOR)` 初始化/校准，失败 FAULT；`CHAOX_IMU_SMOKE_MOTOR=1u` 默认：上电即 +90°/0°/−90°/0° 闭环绕、**带电机**，手转安全测须同时置 0；`Step()` 按 `MISSION_IMU_SMOKE_PRINT_UART` 周期打印。

## 旧回退

- `main.c` 顶部 `CarMode_t` 旧状态机仅此路径编译，旧变量仅此路径使用。超声/`Car_Control_NonBlocking()` 仅在 `CHAOX_ULTRASONIC_ENABLE`（0）下编译；`CHAOX_KEY_ENABLE=0`，`MODE_FOLLOW` 不可达，`MODE_STOP` 不采样灰度。
- 1ms 节拍 `Track_Read()`，仅新帧才 `PID_Calc()` 并输出 `LeftMotor(BaseSpeed-pid)`/`RightMotor(BaseSpeed+pid)`；TIM15 回调 `distance = pulse_width/58.0f`。丢线、掉头、路口锁存行为看 `main.c`；`CHAOX_RUN_TIMEOUT_MS`/`CHAOX_TURN_TIMEOUT_MS` 默认 0，别当安全网。
- 临时开关（用完置 0）：`CHAOX_LEFT_TEST`（左轮按表试，须架车）、`CHAOX_BOOT_SPIN_TEST`（上电原地左转）、`CHAOX_SMOKE_TEST`（6 段上电诊断）；`CHAOX_CROSS_STOP=1` 为旧路口总开关。

## track.c

- S0..S4 权重 +2/+1/0/−1/−2；`err=round(WeightSum*4/BlackCnt)` 夹 ±12；仅 S0 黑=+12、S4 黑=−12；`err>0` 线在左、该左转。
- 取反只在 `Track_ReadRaw()`/`Track_ReadMiddleSensor()`，下游一律 0=黑；`Track_Read()` 恒返回 1。
- 滤波：每路 5 位历史（初值 `0x1F`）+ `Track_Stable` 多数表决滞回：≥4 个 1→白、≤1 个 1→黑、其余保持；逐路更新，不整轮放弃。
- 2–3 路黑且有不连续黑块时只留一段：优先含 S2，否则取离上次误差/`LastDirection` 最近（平局取长段、靠中），然后重算 `BlackCnt`/`WeightSum`。
- 全白或黑路数达 `TRACK_CROSS_MIN`：误差沿用上次；全白连续达阈值置 `Lost_Flag`，有效帧清零。横带连续 `TRACK_CROSS_CNT` 帧（≥4 路稳定黑）才锁存 `Track_CrossFlag`，全白/普通帧清计数。逐帧清用 `Track_ClearCrossFlag()`；`Track_ResetState()` 另清并按当前电平重置历史/稳定值、误差、丢线、路口，切回循迹调 `PID_Reset()`。
- `MiddleSensor` 为滤波后的中间路（黑=0、白=1；全白/横带按 1）；`Track_ReadMiddleSensor()` 直读 PD1（黑=0）；`LastDirection` 由 err 符号得到，与「err>0=线在左」是否对齐**未实测**。
- 瞬时判据不滤波：`Track_IsSensorBlack`（黑=1，越界 0）、`Track_BlackCount`、`Track_IsAllBlack/AllWhite`、`Track_IsLeft/RightBranch`、`Track_IsJunctionPattern`（≥`TRACK_CROSS_MIN` 路）；起步免疫用该判据。

## motor.c

- `PWM_MAX 999`，入参负值归 0，乘 `SPEED_SCALE_PCT` 后夹 0..999，写 `PWM_MAX - scaled`（比较值低有效）；四输出函数共用缩放，无加减速/斜率。
- 方向脚高=前进、低=后退。**两层禁用保险**：① 根 `CMakeLists.txt` cache 注入 `CHAOX_MOTOR_DISABLE`（默认 1），`motor.c` `#ifndef` 兜底 1，四输出函数写脚前 `if(CHAOX_MOTOR_DISABLE){ Motor_Stop(); return; }`；② `Motor_Stop()` 不查宏，始终执行；`flash.py` 默认禁转、`--motor` 改 0。
- `Motor_Stop()` 先四方向脚全高，再四路 CCR=`PWM_MAX`；顺序不能反，否则后退后方向脚仍低会反向满速。旧实测 <40% 起转困难仅作回退参考（mission 基准 PWM 可低于 400）。

## PID.c / 链接

- `PID.c` 只服务旧回退：误差先 0.5/0.5 一阶低通 `filtered_err`，积分累加 `filtered_err` 夹 ±50，D 用 `filtered_err - last_error`，输出夹 `PID_OUT_LIMIT`；`PID_Reset()` 清 `integral/last_error/filtered_err`；无 dt，D 按每次调用差分。
- `sysmem.c/syscalls.c` 是 GCC/newlib 桩，`_sbrk` 依赖链接脚本 `_end`/`_estack`/`_Min_Stack_Size`；改 `STM32G474XX_FLASH.ld` 时这三个符号名不能动。
- 链接只有 `--specs=nano.specs`，无 `-u _printf_float`；`mission.c` 用 `snprintf`，浮点靠 `ImuSmoke_SplitFloat2` 手工拆分；不要用 `%f`。