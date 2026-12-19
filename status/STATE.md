# status — chaox 根目录

## 当前状态

- 构建：`cmake --build build/Debug` 通过（GCC 14.2.1，0 编译告警）；占用 **FLASH ~42.2 KB、RAM 2264 B**（`build/Debug/chaox.elf`）。
- 烧录：OpenOCD + CMSIS-DAP 通路可用；旧 Keil 固件备份 `build/fw-dump/old-firmware.bin`。
- 硬件与外设：编码器不可用（开环），方向脚高 = 前进；五路灰度 `S0..S4 = PD3/PD0/PD1/PD2/PD4`（黑=1、白=0）；新增 `USART3`（`PD8/PD9`，115200 8N1 中断接收，接 AIoTDK 视觉 `UART0`）与 `I2C1`（`PA15/PB7`，400 kHz Fast Mode，避开 `PB8/BOOT0`，接 MPU6050）。
- 赛题固件：无机械臂组赛题固件已落地（`mission_config.h` / `mission.h` / `mission.c` + `vision_uart` + `mpu6050`），`main.c` 通过 `CHAOX_MISSION_ENABLE=1u` 接入（10 ms IMU + 1 ms 灰度非阻塞调度，含实线/虚线/定航向/定角转向原语与 5 项任务全流程状态机；置 `0u` 可回退旧循迹）。
- 基础修复：`HAL_TIM_PWM_Start` 前先 `Motor_Stop()` 消除上电毛刺；1 ms 固定采样节拍；修正 `MODE_LOST_BACK` 后退方向；`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声；`CHAOX_KEY_ENABLE=0` 屏蔽按键；清理 `main.c` 12 处历史 `U+FFFD` 乱码。

## 已知问题

- 赛题与传感器参数未实车标定：`MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S`、虚线/定角转向参数及旧循迹路口参数均为初值。
- 无物理发车键（PE1–PE4 未焊按键，`CHAOX_KEY_ENABLE=0`），复位初始化完成后自动进入任务/循迹，需电源开关控制或确认补焊发车键/启用 `PC4` 蜂鸣器。
- 硬件与驱动遗留：实测 `<40%` 占空比起转困难，右轮后退未单独实测；PT5126A 手册 VIH 存在矛盾，无 STBY/保险/急停；超声引脚与底板不匹配（已宏屏蔽）；`Car_Control_NonBlocking()` 与 `MODE_FOLLOW` 为不可达死代码。
- 探针为 CMSIS-DAP（非 ST-Link），pyOCD 无 G4 target 仅作只读探测；Keil `.uvprojx` 未同步新增源文件。

## 下一步

- 实车标定 `MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S` 及各任务切换阈值，联调 AIoTDK 视觉串口与 5 项任务全流程。
- 确认是否补焊发车键及启用 `PC4` 蜂鸣器；单独实测右轮后退与细线 PID 表现。
- 决定是否清理旧循迹死代码（`Car_Control_NonBlocking()`、`MODE_FOLLOW`）；若保留旧循迹，实车标定路口对齐与转向参数。

## 最近更新

- 2026-12-19 无机械臂组赛题固件落地（`mission`/`vision_uart`/`mpu6050` 接入 `main.c`，`CHAOX_MISSION_ENABLE=1u`），启用 `USART3` 与 `I2C1`；GCC 14.2.1 构建 0 告警，FLASH ~42.2 KB / RAM 2264 B。
- 2026-12-19 修复 `track`/`PID`/`motor`/`main` 缺陷：上电先 `Motor_Stop()`、1 ms 采样节拍、`LostCnt` 防回绕、`Track_Read()` 返回有效帧标志、修正后退方向、屏蔽无效超声、清理 12 处 `U+FFFD` 乱码。
- 2026-12-16 路口由永久停车改为停车→直行对齐轴心→持续原地转向至确认（默认左，可右）→恢复循迹，失败锁存；修正重新武装计时。
- 2026-12-16 路口判据放宽为 ≥3 路稳定黑连续 3 帧；PID 改 `Kp=60`/`Kd=10`、输出夹 ±200 防细线摆动。
- 2026-12-16 丢线改为先保持最后方向前进 400 ms、超时才后退；赛道线宽改为原来一半（约 0.75–0.9 cm）。
