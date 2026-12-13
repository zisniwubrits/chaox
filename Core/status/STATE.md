# status — Core

## 当前状态

应用层完整可编译：模式状态机、循迹、跟随已实现；**避障代码存在但从未被调用，实际不工作**（`Car_Control_NonBlocking()` 是死代码）；CMake 构建通过。

## 已知问题

- `Car_Control_NonBlocking()`（`main.c`）定义了但主循环从不调用，属于死代码；别以为避障回退在跑。
- `MODE_TURN_AROUND` 里用 `HAL_Delay(80)` 阻塞主循环，期间超声波与 PID 都停摆。
- 全局变量声明在 `main.c` 顶部且未集中到头文件，外部模块靠 `extern` 各自取用。

## 下一步

- 决定是否删除 `Car_Control_NonBlocking()`，或把它接回主循环。
- 若继续加模式，先把 `CarMode_t` 与切换条件收敛到一处。

## 最近更新

- 2026-12-09 首次梳理硬件映射与模式状态机，建立本文件。
