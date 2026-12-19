# status — Core/Src

## 当前状态

- 手写模块扩充为 7 个（`main.c` / `motor.c` / `track.c` / `PID.c` / `vision_uart.c` / `mpu6050.c` / `mission.c`），CubeMX 新增 `usart.c` / `i2c.c`；GCC 14.2.1 构建 0 告警，占用 **FLASH ~42.2 KB、RAM 2264 B**。
- 新增驱动与赛题模块：`vision_uart.c`（`USART3` 中断接收，兼容 6 字节校验帧与单字节 ASCII，含阶段过滤与 3 次连续投票）；`mpu6050.c`（`I2C1` 14 字节突发读 + Z 轴静止校准 + 梯形积分航向角）；`mission.c`（实线/虚线/定航向/定角转向原语与 5 项任务全流程状态机）。
- `main.c`：默认 `CHAOX_MISSION_ENABLE=1u` 走赛题状态机（10 ms IMU + 1 ms 灰度非阻塞调度，置 `0u` 回退旧循迹）；`HAL_TIM_PWM_Start` 前先 `Motor_Stop()`；1 ms 固定采样节拍；修正 `MODE_LOST_BACK` 后退方向；`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声；清理 12 处历史 `U+FFFD` 乱码注释。
- 原有模块修复：`track.c` 修复 `LostCnt` `uint8_t` 溢出回绕、`Track_Read()` 返回有效帧标志、新增 `Track_ResetState()`、修正 `LastDirection` 注释；`PID.c` 消除 `-Wmisleading-indentation` 告警并新增 `PID_Reset()`；`motor.c` 抽取 `Motor_ScaleToCCR()` 二次钳位。

## 已知问题

- 赛题参数（`MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S`）与旧循迹路口参数（对齐 300 / 转向 900 / 窗口 250 / 最大 1400 ms）均未实车标定。
- 右轮后退（`RightMotor_Back()`）与 `LastDirection` 符号对齐未单独上车实测；实测 `<40%` 占空比起转困难。
- 无物理发车键（`CHAOX_KEY_ENABLE=0`），复位初始化完成后自动开始驱动。
- 旧循迹两个超时宏默认 `0u`（关闭），`Car_Control_NonBlocking()` 与 `MODE_FOLLOW` 为不可达死代码。

## 下一步

- 上车标定 `MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S` 及虚线/定角转向参数，联调视觉串口。
- 单独验证右轮后退与细线 PID 表现；决定是否清理 `Car_Control_NonBlocking()` 等旧死代码。

## 最近更新

- 2026-12-19 新增 `vision_uart.c`、`mpu6050.c`、`mission.c` 及 `usart.c`/`i2c.c`，`main.c` 通过 `CHAOX_MISSION_ENABLE=1u` 接入无机械臂组赛题全流程；GCC 14.2.1 0 告警，FLASH ~42.2 KB / RAM 2264 B。
- 2026-12-19 修复 `track.c`（`LostCnt` 防回绕、`Track_Read()` 返回值、`Track_ResetState()`）、`PID.c`（去告警、`PID_Reset()`）、`motor.c`（`Motor_ScaleToCCR()` 二次钳位）、`main.c`（上电先停、1 ms 节拍、后退方向、屏蔽超声、清 12 处 `U+FFFD`）。
- 2026-12-16 路口改为停车 450 ms→直行对齐轴心 300 ms→持续原地转向至确认→恢复循迹，失败锁存；修正重武装计时。
- 2026-12-16 路口判据放宽为 ≥3 路稳定黑连续 3 帧；PID 改 `Kp=60`/`Kd=10`、输出夹 ±200 防细线摆动。
- 2026-12-16 丢线改为先保持最后方向前进 400 ms，超时才进 `MODE_LOST_BACK` 后退。
