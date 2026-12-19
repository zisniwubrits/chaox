# status — Core/Src

## 当前状态

- 手写模块包含 `motor.c` / `track.c` / `PID.c` 及新增 `vision_uart.c` / `mpu6050.c`，加上 CubeMX 生成文件（新增 `usart.c` / `i2c.c`），GCC 14.2.1 构建通过；占用 **FLASH 32984 B、RAM 2200 B**。
- **新增独立驱动（已过编，暂未在 `main.c` 调用）**：
  - `vision_uart.c`：`USART3`（`PD8/PD9`，115200 8N1 中断接收），兼容 6 字节校验帧与单字节 ASCII，含阶段过滤与 3 次连续投票。
  - `mpu6050.c`：`I2C1`（`PA15/PB7`，400 kHz Fast Mode，避开 `PB8/BOOT0`），14 字节突发读 + Z 轴静止校准 + 梯形积分航向角。
- **运动控制与主循环修复（`ad47d4d`）**：
  - `track.c`：修复 `LostCnt` `uint8_t` 溢出回绕；`Track_Read()` 返回有效帧标志并新增 `Track_ResetState()`；修正 `LastDirection` 注释。五路 `S0..S4 = PD3/PD0/PD1/PD2/PD4`，权重 `{+2,+1,0,-1,-2}`，极性取反收在 `Track_Read*()` 内。
  - `PID.c`：消除 `-Wmisleading-indentation` 告警并新增 `PID_Reset()`；`Kp=60`/`Ki=0`/`Kd=10`，积分夹 ±50、输出夹 ±200。
  - `motor.c`：抽取 `Motor_ScaleToCCR()` 二次钳位；`BaseSpeed=400`/`back_Speed=400`/`PWM_MAX=999`（<40% 占空不起转）。
  - `main.c`：上电 `HAL_TIM_PWM_Start` 前先 `Motor_Stop()` 消除毛刺；主循环 1 ms 固定采样节拍；修正 `MODE_LOST_BACK` 后退方向；`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声；清理 12 处历史 `U+FFFD` 乱码注释。丢线保持最后方向 400 ms 再后退，路口停车 450 ms→对齐 300 ms→持续原地转向→中心线确认→恢复循迹。

## 已知问题

- `vision_uart.c` 与 `mpu6050.c` 暂未接入 `main.c` 主循环，未实车联调。
- **上电即驱动（已知接受）**：`CarMode` 初值 `MODE_TRACK_FORWARD`，无启动闸门（PWM 初始毛刺已消除）。
- `RightMotor_Back()` 右轮后退未单独实测。
- 路口参数（对齐 300 / 转向 900 / 窗口 250 / 最大 1400 ms）未实车标定；超时锁存需断电；L 形急弯压 ≥3 路仍可能误判。
- `CHAOX_RUN_TIMEOUT_MS` / `CHAOX_TURN_TIMEOUT_MS` 默认 `0u` 关闭；`Car_Control_NonBlocking()` 未被调用、`MODE_FOLLOW` 不可达。

## 下一步

- 实车联调 `vision_uart.c` 与 `mpu6050.c`，待无机械臂组赛题状态机（`feat/competition-no-arm`）验证后合入接入。
- 右轮后退单独上车确认；标定路口直行对齐与 90° 转向参数。
- 决定两个超时与 `Car_Control_NonBlocking()` 去留。

## 最近更新

- 2026-12-20 修复 `track.c`/`PID.c`/`motor.c`/`main.c` 缺陷（`LostCnt` 溢出、有效帧返回、二次钳位、上电毛刺、1 ms 采样节拍、后退方向、屏蔽超声、清乱码）；占用 32984 / 2200 B（GCC 14.2.1）。
- 2026-12-20 新增 `i2c.c`（`I2C1 PA15/PB7` 400 kHz）与 `mpu6050.c`（暂未接入 `main.c`）。
- 2026-12-20 新增 `usart.c`（`USART3 PD8/PD9` 115200）与 `vision_uart.c`（暂未接入 `main.c`）。
- 2026-12-16 路口改为停车 450 ms→直行对齐 300 ms→持续原地转向至确认→恢复循迹（失败锁存）；判据 ≥3 路黑连续 3 帧，PID 改 `Kp=60`/`Kd=10`、输出夹 ±200。
- 2026-12-16 丢线改为先保持最后方向前进 400 ms，超时才进 `MODE_LOST_BACK` 后退。
