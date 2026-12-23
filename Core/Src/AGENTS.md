# Core/Src — 实现层不变量

构建见根；引脚/时钟等硬件映射见 `../AGENTS.md`。

## 调度（main.c / mission.c）

- `main.c` 顶部宏决定固件：`CHAOX_IMU_SMOKE_TEST=1` → `Mission_ImuSmokeTest_Init/Step()`；否则 `CHAOX_MISSION_ENABLE=1u` → `Mission_Init()` + 每轮 `Mission_Step()`；两者都 0 才编译旧 `CarMode` 回退（旧变量与状态机仅此时存在）。
- `Mission_Init()` 在 while 前：`Motor_Stop()`、按模式初始化视觉、`MPU6050_Init()` 与上电静止 Z 轴零偏校准（阻塞）、归零航向/循迹/PID。`Mission_Step()` 非阻塞：10ms IMU 积分、1ms 灰度采样；状态与运动原语在 `mission.c`，标定值全在 `mission_config.h`。
- 当前默认 `MISSION_NO_VISION_MODE=1U`：识别点停车后用 fallback 数字；USART3 在 `MISSION_IMU_SMOKE_PRINT_UART` 下仍有调试打印，别当视觉协议已启用。设 0 才 `Vision_Init` 并发请求，超时用 fallback。
- 运动原语：实线循迹用分段速度表 + 陀螺阻尼，不调用 `PID_Calc`；虚线/定航向在 `mission.c` 内；原地转向为 IMU 闭环（误差、角速度、停稳保持、超时，参数在 config）。`MPU6050_IsOnline()` 失败时原地转向立即 `Motor_Stop()`，不要绕过。
- main.c 的 TIM15 捕获回调算 `distance`；`HC_SR04_NonBlocking()` 与 `Car_Control_NonBlocking()` 只在 `CHAOX_ULTRASONIC_ENABLE=1` 编译，当前 0，后者无人调用（死代码）。

## 旧回退（仅两个宏都 0）

- 1ms 固定灰度采样（`LastTrackTick`），仅新帧算 PID；`CHAOX_ULTRASONIC_ENABLE=0`；`MODE_FOLLOW`/按键被 `CHAOX_KEY_ENABLE=0` 屏蔽。行车逻辑是 `CarMode` 状态机，时序与阈值直接看 `main.c`。
- 路口：`Track_CrossFlag` 触发停车（LED 亮）→直行对齐→原地转向→确认后回循迹；最大时长未确认进 `MODE_JUNCTION_FAILED` 停车锁存（LED 亮，只能复位），推进/转向期间清路口标志。丢线先按最后方向前进，超时再倒车找线，后退期间采样见线即回；`CHAOX_RUN_TIMEOUT_MS`/`CHAOX_TURN_TIMEOUT_MS` 默认 0（关闭），别当安全网。
- 临时排查开关（用完必须置 0）：`CHAOX_LEFT_TEST`（仅左轮按表试、右轮刹车，须架车）、`CHAOX_BOOT_SPIN_TEST`（上电原地左转，实测半径约 17cm，勿带开落地）、`CHAOX_SMOKE_TEST`。功能开关：`CHAOX_CROSS_STOP`（路口处理总开关，当前 1）。`CHAOX_MOTOR_DISABLE` 由 CMake 注入（默认 1），motor.c 四个输出函数此时直接 `Motor_Stop()`。

## track.c

- 权重 S0..S4 = +2,+1,0,-1,-2；`err=round(权重和/黑路数*4)` 夹 ±12；单 S0 黑得 +12、单 S4 得 -12。`err>0` 表示线在左、该左转（左慢右快）。
- 极性：探头黑=高、白=低；取反只在 `Track_ReadRaw()` 与 `Track_ReadMiddleSensor()` 内，下游一律 0=黑，不得再取反。`Track_Filter` 是 5 位多数表决滞回；`Track_ResetState()` 用当前原始电平重置历史/稳定值及误差、丢线、路口状态。
- 全白或稳定黑路数达 `TRACK_CROSS_MIN` 的横带：误差沿用上次；全白连续达阈值置 `Lost_Flag`，有效帧清零。横带连续达 `TRACK_CROSS_CNT` 帧才置 `Track_CrossFlag` 并锁存，全白/普通帧清计数；运行期清除入口 `Track_ClearCrossFlag()`（清标志与计数）；`Track_ResetState()` 也清锁存。
- `MiddleSensor` 是滤波后的中间路（黑=0）；路口出口确认同时要求滤波 `MiddleSensor==0` 与瞬时 `Track_ReadMiddleSensor()==0`，防旧值滞留。`Track_IsJunctionPattern()`/`Track_BlackCount()`/`Track_IsAllWhite()` 等瞬时判据不走滤波。
- `LastDirection` 由 err 符号得到；它与「err>0=线在左」是否真正对齐**未实测**，改丢线回退前先确认。

## motor.c

- `PWM_MAX=999`，入参负值归 0 后乘 `SPEED_SCALE_PCT`，结果夹 0..999，输出写 `PWM_MAX - scaled`（比较值低有效）。四个输出函数共用此缩放。无加减速/斜率限制。
- 方向脚高=前进、低=后退；后退函数与前进用同一 CCR 公式（曾漏极性）。**右轮后退未单独实测**。实测占空比 <40% 起转困难（24% 完全不转）；后退修正不要低于起转门槛，别只改低占空比。
- `Motor_Stop()` 必须**先四方向脚全高，再四路 CCR=PWM_MAX**（H:H 刹车，等价 `LeftMotor(0)+RightMotor(0)`）。顺序不能反：后退后只压 CCR 而方向脚仍低会变反向满速。不要改成只写 CCR。

## PID.c

- `Kp/Ki/Kd` 是文件顶部非 static 全局，但 `PID.h` 无 extern/setter，运行时改不了；去 `PID.c` 改初值重编或补接口。参数勿抄到文档。
- 误差先一阶低通，再按滤波误差算 P/I/D；积分有独立限幅，输出也限幅。**没有 dt**：D 项按每次调用差分，周期随主循环；`PID_Reset()` 清积分、上次误差与滤波历史，切回循迹时调用。不要在固定周期假设下改 D。

## 链接

`sysmem.c`/`syscalls.c` 是 GCC/newlib 桩，`_sbrk` 依赖链接脚本的 `_end`/`_estack`/`_Min_Stack_Size`；改 `STM32G474XX_FLASH.ld` 时这三个符号名不能动。
