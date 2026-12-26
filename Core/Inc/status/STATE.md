# status — Core/Inc

## 当前状态

- 任务一并线独立配置刹停、微后收轮速、航向收速、S2 交接和短距找线参数。
- `mission_config.h` 为任务一地图版 R30 单独配置循迹速度、灰度增益、找线速度及出弧阈值。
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

- 2026-12-26 并线刹停延长到 110 ms，增加 6° 停稳与 8° 中路捕线门槛。
- 2026-12-26 地图版 R30 改用灰度循迹参数，移除里程推算航向的配置。
- 2026-12-19 新增 `vision_uart.h`、`mpu6050.h`、`mission_config.h`、`mission.h` 及 CubeMX 生成的 `usart.h`、`i2c.h`。
- 2026-12-19 更新 `track.h`（`Track_Read()` 返回有效帧标志、新增 `Track_ResetState()`、清理重复 `Lost_Flag` 声明）与 `PID.h`（新增 `PID_Reset()`）。
- 2026-12-09 建立接口清单与"改三处"约定。
