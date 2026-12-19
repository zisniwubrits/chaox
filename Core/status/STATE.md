# status — Core

## 当前状态

- 应用层与新增驱动均可编译（CMake + GCC 14.2.1，FLASH 32984 B / RAM 2200 B）。
- 现役主循环状态机：五路循迹（1 ms 固定采样节拍）、掉头、丢线保持方向 400 ms 后退（方向已修正）、停车、路口（≥3 路稳定黑连续 3 帧→停车 450 ms→直行对齐 300 ms→原地转向默认左/可切右→中心线确认→恢复循迹，超时锁存）。`CHAOX_ULTRASONIC_ENABLE=0` 屏蔽无效超声，`CHAOX_KEY_ENABLE=0` 屏蔽按键，`MODE_FOLLOW` 与避障代码保留但不可达/不工作。
- 新增外设与独立模块（已进 `CMakeLists.txt` 过编，**暂未接入 `main.c` 主循环**）：`USART3`（`PD8/PD9`，115200 8N1）+ `vision_uart`（AIoTDK 视觉串口接收与 3 帧投票）；`I2C1`（`PA15/PB7`，400 kHz）+ `mpu6050`（14 字节突发读、Z 轴校准与航向角积分）。
- 无机械臂组完整赛题状态机目前在独立分支 `feat/competition-no-arm` 开发，尚未合入 `main`。

## 已知问题

- `vision_uart` 与 `mpu6050` 暂未接入 `main.c` 主循环，未实车联调。
- `MODE_FOLLOW` 在 `CHAOX_KEY_ENABLE=0` 下无入口（180 后退亦低于 40% 起转门槛）；`Car_Control_NonBlocking()` 未被调用。
- `MODE_TURN_AROUND` 使用 `HAL_Delay(80)` 阻塞主循环。
- 路口参数（含直行对齐 300 ms）未实车标定；超时进入 `MODE_JUNCTION_FAILED` 后只能断电；L 形急弯贴边可能误判路口。
- 全局变量声明在 `main.c` 顶部且未集中到头文件，外部模块靠 `extern` 取用。

## 下一步

- 在 `feat/competition-no-arm` 验证无机械臂组赛题状态机后，评估合入 `main` 并接入 `vision_uart` / `mpu6050`。
- 决定 `Car_Control_NonBlocking()` 与无效避障/跟随分支的去留。
- 路口先标定直行对齐（转后中心线在车左→加大、在车右→减小），再调 90° 转向时长/窗口/最大。

## 最近更新

- 2026-12-20 修复循迹/PID/后退/上电毛刺等缺陷并引入 1 ms 固定采样节拍，屏蔽无效超声（`CHAOX_ULTRASONIC_ENABLE=0`）。
- 2026-12-20 配置 `I2C1` 并新增 `mpu6050` 姿态航向驱动（暂未接入主循环）。
- 2026-12-20 配置 `USART3` 并新增 `vision_uart` AIoTDK 视觉串口驱动（暂未接入主循环）。
- 2026-12-16 路口改为停车→直行对齐轴心→持续原地转向→出口确认→恢复循迹（失败锁存）；判据 ≥3 路稳定黑连续 3 帧，PID 改 `Kp=60`/`Kd=10`、输出夹 ±200。
- 2026-12-14 标注 `MODE_FOLLOW` 不可达、路口停车为有意锁死。
