# status — chaox 根目录

## 当前状态

- 构建：`cmake --build build/Debug` 通过（GCC 14.2.1，`ad47d4d`）；占用 **FLASH 32984 B、RAM 2200 B**。
- 烧录已通（OpenOCD + CMSIS-DAP），旧 Keil 固件备份 `build/fw-dump/old-firmware.bin`。
- 编码器不可用、只能开环；方向极性实测正确（方向脚高 = 前进，左右一致）。
- 五路循迹：`S0..S4 = PD3/PD0/PD1/PD2/PD4`，「黑=高 1、白=低 0」，取反收在 `Track_Read*()` 内；`Track_Read()` 返回有效帧标志并带 `Track_ResetState()`。`PD3/PD4` 已进 `chaox.ioc`。
- 新增外设与独立驱动（已进 `chaox.ioc` 与 `CMakeLists.txt` 过编，**暂未接入 `main.c` 主循环**）：`USART3`（`PD8/PD9`，115200 8N1 中断接收，接 AIoTDK 视觉板卡 `UART0`）配 `vision_uart`（兼容 6 字节校验帧与单字节 ASCII，含阶段过滤与 3 次连续投票）；`I2C1`（`PA15/PB7`，400 kHz Fast Mode，避开 `PB8/BOOT0`，接 MPU6050）配 `mpu6050`（14 字节突发读 + Z 轴静止校准 + 梯形积分航向角）。
- 运动控制：PID `Kp=60`、`Ki=0`、`Kd=10`，输出夹 ±200；`BaseSpeed=400`、`back_Speed=400`、`PWM_MAX=999`（<40% 占空不起转）。上电 `HAL_TIM_PWM_Start` 前先 `Motor_Stop()` 消除毛刺，主循环 1 ms 固定采样节拍；丢线保持最后方向前进 400 ms 超时后退（方向已修正，见线即回，超时 400 ms）；路口（≥3 路稳定黑连续 3 帧）停车 450 ms→直行对齐 300 ms→持续原地转向（默认左，可切右）→中心线确认→恢复循迹，超时锁存。`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声，`CHAOX_KEY_ENABLE=0` 屏蔽按键。
- 无机械臂组完整赛题状态机目前在独立分支 `feat/competition-no-arm` 开发，尚未合入 `main`。

## 已知问题

- **上电即驱动（已知接受）**：`CarMode` 初值 `MODE_TRACK_FORWARD`，复位后即按循迹前进（上电 PWM 毛刺已通过先 `Motor_Stop()` 消除），用实体电源开关控制上电。
- `vision_uart` 与 `mpu6050` 暂未接入 `main.c` 主循环，均待实车联调。
- `CHAOX_RUN_TIMEOUT_MS` / `CHAOX_TURN_TIMEOUT_MS` 均 `0u`（默认关闭）。
- 路口参数（对齐 300 / 转向 900 / 窗口 250 / 最大 1400 ms）未实车标定；超时锁存后需断电；L 形急弯压 ≥3 路可能误判路口；右轮后退未单独实测。
- 线宽 0.75–0.9 cm 细线摆动待实车验证，内侧 200（<40% 门槛）可能停转。
- `Car_Control_NonBlocking()` 无人调用、超声默认屏蔽、`MODE_FOLLOW` 不可达。
- 硬件未解项：① PT5126A 手册 VIH 矛盾；② 超声板 PD6/PD7 与代码 PB15/PB14 不一致；③ 无 STBY/保险/急停，SOP8 1.3 A 上限。探针为 CMSIS-DAP，pyOCD 无 G4 target 仅只读。

## 下一步

- 实车联调 `vision_uart` 与 `mpu6050`，并视进度评估合入 `feat/competition-no-arm` 的无机械臂组赛题状态机。
- 架空上电池判 VIH、复查编码器接线、若需超声则修 `chaox.ioc` 引脚（均先问人）；右轮后退单独实测。
- 路口实车标定（先直行对齐，再 90° 转向时长/窗口/最大）；决定两个超时及 `Car_Control_NonBlocking()` 去留。

## 最近更新

- 2026-12-20 修复循迹/PID/后退/上电毛刺等缺陷并引入 1 ms 采样节拍，屏蔽无效超声、清 `main.c` 历史乱码；占用 32984 / 2200 B（GCC 14.2.1）。
- 2026-12-20 配置 `I2C1`（`PA15/PB7` 400 kHz）并新增 `mpu6050` 姿态航向驱动（暂未接入主循环）。
- 2026-12-20 配置 `USART3`（`PD8/PD9` 115200）并新增 `vision_uart` AIoTDK 视觉串口驱动（暂未接入主循环）。
- 2026-12-16 路口改为停车→直行对齐轴心→持续原地转向至确认→恢复循迹（失败锁存）；判据 ≥3 路黑连续 3 帧，PID 调至 `Kp=60`/`Kd=10`、输出夹 ±200。
- 2026-12-16 丢线改为先保持最后方向前进 400 ms，超时才后退。
