# status — Core/Inc

## 当前状态

接口层与实现一致，构建通过。`motor.h` / `track.h` / `PID.h` 为手写；其余为 CubeMX 生成。

## 已知问题

- `track.h` 里 `extern uint8_t Lost_Flag;` 重复出现两次。
- `PID.h` 只暴露 `PID_Calc`；`Kp/Ki/Kd` 在 `PID.c` 里虽为非 `static` 全局量，但头文件没有 `extern` 声明 ⇒ 无法从外部调参，只能改 `PID.c` 的初值重编。
- `stm32g4xx_hal_conf.h` 的模块开关与 `cmake/stm32cubemx/CMakeLists.txt` 的源文件列表是两处真相，开新模块时容易只改一边。

## 下一步

- 需要在线调参时，把 `Kp/Ki/Kd` 提到 `PID.h` 并加 setter。
- 清理 `track.h` 的重复声明。

## 最近更新

- 2026-12-09 建立接口清单与"改三处"约定。
