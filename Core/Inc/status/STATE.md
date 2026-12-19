# status — Core/Inc

## 当前状态

- 接口层与实现一致，CMake 构建通过。
- 手写头文件：`motor.h`、`track.h`、`PID.h` 及新增 `vision_uart.h`、`mpu6050.h`（后两者已过编，**暂未在 `main.c` 调用**）；CubeMX 生成头文件新增 `usart.h`、`i2c.h`。
- `track.h` 已去重 `Lost_Flag` 声明并更新 `Track_Read()` 返回值与 `Track_ResetState()` 声明；`PID.h` 新增 `PID_Reset()` 声明。
- 本分支不含 `mission_config.h` / `mission.h`（在 `feat/competition-no-arm` 开发，尚未合入 `main`）。

## 已知问题

- `PID.h` 尚未暴露 `Kp/Ki/Kd` 的 `extern` 声明或 setter，外部无法在线调参。
- `stm32g4xx_hal_conf.h` 的模块开关与 `cmake/stm32cubemx/CMakeLists.txt` 的源文件列表仍是两处真相，开新模块时易只改一边。
- `main.c` 顶部的模式枚举与全局状态变量尚未收敛到统一头文件。

## 下一步

- 需要在线调参时，把 `Kp/Ki/Kd` 提到 `PID.h` 并加 setter。
- 待 `feat/competition-no-arm` 验证后，按需引入赛题头文件并在 `main.c` 接入 `vision_uart.h` / `mpu6050.h`。

## 最近更新

- 2026-12-20 `track.h` 去重 `Lost_Flag` 并新增 `Track_ResetState()` 与有效帧返回签名；`PID.h` 新增 `PID_Reset()`。
- 2026-12-20 新增 `i2c.h` 与 `mpu6050.h`（MPU6050 姿态航向接口，暂未接入 `main.c`）。
- 2026-12-20 新增 `usart.h` 与 `vision_uart.h`（AIoTDK 视觉串口接口，暂未接入 `main.c`）。
- 2026-12-09 建立接口清单与"改三处"约定。
