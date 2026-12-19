# status — Core

## 当前状态

- 应用层与驱动层均已就绪，CMake（GCC 14.2.1）构建 0 告警，占用 **FLASH ~42.2 KB、RAM 2264 B**。
- 新增外设与驱动：`USART3`（`PD8/PD9`，115200 8N1 中断接收）配 `vision_uart`（兼容 6 字节校验帧与单字节 ASCII，含阶段过滤与 3 次连续投票）；`I2C1`（`PA15/PB7`，400 kHz Fast Mode，避开 `PB8/BOOT0`）配 `mpu6050`（14 字节突发读 + Z 轴静止校准 + 梯形积分航向角）。
- 无机械臂组赛题状态机（`mission_config.h` / `mission.h` / `mission.c`）已通过 `CHAOX_MISSION_ENABLE=1u` 接入 `main.c`，采用 10 ms IMU + 1 ms 灰度非阻塞调度，覆盖实线/虚线/定航向/定角转向原语与 5 项任务全流程；置 `0u` 可回退旧循迹。
- 旧循迹链同步修复：上电先 `Motor_Stop()`、1 ms 固定采样节拍、`MODE_LOST_BACK` 后退方向修正、`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声；`MODE_FOLLOW` 与避障代码保留但不可达。

## 已知问题

- 赛题参数（`MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S`、虚线与转向阈值）及旧循迹路口参数均未实车标定。
- 无物理发车键（`CHAOX_KEY_ENABLE=0`），复位初始化完成后自动开始运行。
- `MODE_FOLLOW` 与 `Car_Control_NonBlocking()` 仍为不可达死代码；旧循迹 `MODE_TURN_AROUND` 含 `HAL_Delay(80)` 阻塞。
- 旧循迹全局变量仍分散在 `main.c` 顶部，未集中收敛到头文件。

## 下一步

- 实车标定 `MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S` 与各任务切换判据，联调视觉串口。
- 决定是否清理 `Car_Control_NonBlocking()` 与 `MODE_FOLLOW`，并确认是否接入发车键与 `PC4` 蜂鸣器。

## 最近更新

- 2026-12-19 接入无机械臂组赛题状态机（`mission`）及 `vision_uart`（USART3）、`mpu6050`（I2C1）驱动，10 ms IMU + 1 ms 灰度非阻塞调度。
- 2026-12-19 修复上电 PWM 毛刺、1 ms 采样节拍、`MODE_LOST_BACK` 后退方向与无效超声屏蔽（`CHAOX_ULTRASONIC_ENABLE=0`）。
- 2026-12-16 路口增加停车后直行对齐轴心阶段，再原地转向；转向确认前持续旋转；入口/退出后仍按相对计时重武装。
- 2026-12-16 路口由永久停车改为停车→原地转向（默认左，可右）→出口确认→恢复循迹，失败锁存；修正重新武装计时。
- 2026-12-16 路口判据放宽为 ≥3 路稳定黑连续 3 帧；PID 改 `Kp=60`/`Kd=10`、输出夹 ±200 防细线摆动。
