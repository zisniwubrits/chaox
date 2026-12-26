# status — Core/Src

## 当前状态

- 任务一地图版水平段走满 14 cm 后锁定 R30 灰度循迹。丢线时停内轮、向弯心找线。转角达到 88°，或达到 78° 后连续两帧至少三路压黑，停车进入原地回正。水平段与弧段共用 13 s 超时。
- `motion.c` 使用 `track.c` 的滤波误差，单轮修正上限 6 cm/s。偏差大时降均速，实线丢失时保向减速，弯道仅在前 450 ms 温和追线。循迹不反转，原地转向保留。
- 新增驱动与赛题模块：`vision_uart.c`（`USART3` 中断接收，兼容 6 字节校验帧与单字节 ASCII，含阶段过滤与 3 次连续投票）；`mpu6050.c`（`I2C4` 14 字节突发读 + Z 轴静止校准 + 梯形积分航向角）；`mission.c`（实线/虚线/定航向/定角转向原语与 5 项任务全流程状态机）。
- `main.c`：默认 `CHAOX_MISSION_ENABLE=1u` 走赛题状态机（10 ms IMU + 1 ms 灰度非阻塞调度，置 `0u` 回退旧循迹）；`HAL_TIM_PWM_Start` 前先 `Motor_Stop()`；1 ms 固定采样节拍；修正 `MODE_LOST_BACK` 后退方向；`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声；清理 12 处历史 `U+FFFD` 乱码注释。
- 原有模块修复：`track.c` 修复 `LostCnt` `uint8_t` 溢出回绕、`Track_Read()` 返回有效帧标志、新增 `Track_ResetState()`、修正 `LastDirection` 注释；`PID.c` 消除 `-Wmisleading-indentation` 告警并新增 `PID_Reset()`；`motor.c` 抽取 `Motor_ScaleToCCR()` 二次钳位。

## 已知问题

- 赛题参数（`MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S`）与旧循迹路口参数（对齐 300 / 转向 900 / 窗口 250 / 最大 1400 ms）均未实车标定。
- 右轮后退（`RightMotor_Back()`）与 `LastDirection` 符号对齐未单独上车实测；实测 `<40%` 占空比起转困难。
- 无物理发车键（`CHAOX_KEY_ENABLE=0`），复位初始化完成后自动开始驱动。
- 旧循迹两个超时宏默认 `0u`（关闭），`Car_Control_NonBlocking()` 与 `MODE_FOLLOW` 为不可达死代码。

## 下一步

- 结合串口 CURVE/RECOVER、灰度和航向实测 R30 左右弯纠偏、找线与出弧位置。
- 上车标定 `MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S` 及虚线/定角转向参数，联调视觉串口。
- 实测细线漏检时前进连续性、首横线停车位置与弯道通过率；决定是否清理 `Car_Control_NonBlocking()` 等旧死代码。

## 最近更新

- 2026-12-26 地图版 R30 转向改由灰度控制，陀螺仪只判断出弧。
- 2026-12-24 任务一接线先扫线并核实中路，R30 预判入弧并按曲率差速，失线超限锁停。
- 2026-12-24 实线循迹降差速并取消白底后退，首横线在预期里程内补判分时压黑。
- 2026-12-19 新增 `vision_uart.c`、`mpu6050.c`、`mission.c` 及 `usart.c`/`i2c.c`，`main.c` 通过 `CHAOX_MISSION_ENABLE=1u` 接入无机械臂组赛题全流程；GCC 14.2.1 0 告警，FLASH ~42.2 KB / RAM 2264 B。
- 2026-12-19 修复 `track.c`（`LostCnt` 防回绕、`Track_Read()` 返回值、`Track_ResetState()`）、`PID.c`（去告警、`PID_Reset()`）、`motor.c`（`Motor_ScaleToCCR()` 二次钳位）、`main.c`（上电先停、1 ms 节拍、后退方向、屏蔽超声、清 12 处 `U+FFFD`）。
