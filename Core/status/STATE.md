# status — Core

## 当前状态

应用层可编译：模式状态机（循迹/掉头/丢线后退/停车；丢线先保持方向前进 400 ms 才后退）、五路循迹已实现；`MODE_FOLLOW` 与避障代码保留但**当前不可达/不工作**（`CHAOX_KEY_ENABLE=0`、`Car_Control_NonBlocking()` 无人调用）；CMake 构建通过。

## 已知问题

- `MODE_FOLLOW` 在 `CHAOX_KEY_ENABLE=0` 下无任何入口，是死分支；其 180 后退也低于实测 40% 起转门槛。
- `Car_Control_NonBlocking()`（`main.c`）定义了但主循环从不调用，属于死代码；别以为避障回退在跑。
- `MODE_TURN_AROUND` 里用 `HAL_Delay(80)` 阻塞主循环，期间超声波与 PID 都停摆。
- 十字路口停车是**有意死锁**：命中即 `Motor_Stop()` + LED 常亮，只能断电/复位。
- 全局变量声明在 `main.c` 顶部且未集中到头文件，外部模块靠 `extern` 各自取用。

## 下一步

- 决定是否删除 `Car_Control_NonBlocking()`，或把它接回主循环。
- 若继续加模式，先把 `CarMode_t` 与切换条件收敛到一处。

## 最近更新

- 2026-12-14 标注 `MODE_FOLLOW` 不可达、路口停车为有意锁死。
- 2026-12-09 首次梳理硬件映射与模式状态机，建立本文件。
