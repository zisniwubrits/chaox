# status — Core/Inc

## 当前状态

- 通用转向的 `max_pwm` 仅选速度档。前瞻误差增益为 0.30 (cm/s)/°，单轮目标幅值 6～13 cm/s，慢档最高 10 cm/s。
- `mission_config.h` 为 R30 末段单设降速角度、循迹和找线速度。任务二主直道的回中增益、限幅和入道偏角独立于任务一前段和五边形。
- 接口层与实现一致。
- 手写头文件共 7 个：`motor.h`、`track.h`、`PID.h`、`vision_uart.h`、`mpu6050.h`、`mission_config.h`、`mission.h`；CubeMX 生成头文件新增 `usart.h`、`i2c.h`。
- 接口更新：`track.h` 改为 `uint8_t Track_Read(void)` 返回有效帧标志、新增 `Track_ResetState()` 并清理了重复的 `Lost_Flag` 声明；`PID.h` 新增 `PID_Reset()`。

## 已知问题

- `PID.h` 未暴露 `Kp/Ki/Kd` 的 `extern` 或 setter，调参需改 `PID.c` 重编。
- `mission_config.h` 中的 `MISSION_YAW_SIGN`、`MISSION_SPEED_CM_PER_S` 等赛题标定宏当前为初值，待实车校准。
- `stm32g4xx_hal_conf.h` 模块开关与 `cmake/stm32cubemx/CMakeLists.txt` 源文件列表仍需双向同步。

## 下一步

- 实车标定完成后回写 `mission_config.h` 的默认参数。
- 如需在线调参，在 `PID.h` 补充 `Kp/Ki/Kd` setter 接口。

## 最近更新

- 2026-12-27 增加 R30 末段和主直道回中参数，出弧门限改为 83°。
- 2026-12-26 通用转向改用轮速参数，停稳保持 60 ms，超时 2200 ms，任务一转 45° 前单独刹停 60 ms。
- 2026-12-26 地图版 R30 改用灰度循迹参数，移除里程推算航向的配置。
- 2026-12-19 新增 `vision_uart.h`、`mpu6050.h`、`mission_config.h`、`mission.h` 及 CubeMX 生成的 `usart.h`、`i2c.h`。
- 2026-12-19 更新 `track.h`（`Track_Read()` 返回有效帧标志、新增 `Track_ResetState()`、清理重复 `Lost_Flag` 声明）与 `PID.h`（新增 `PID_Reset()`）。
