# status — Core/Src

## 当前状态

四个手写模块（main / track / motor / PID）与 CubeMX 生成文件都在，GCC 构建通过。已把实现细节、时序常量、PID 结构写进同级 `AGENTS.md`。

## 已知问题

- `PID.c:28` 触发 `-Wmisleading-indentation`（两个 `if` 紧贴且缩进不一致）；行为正确，纯格式问题。
- PID 没有固定采样周期，`Ki=0` 才让当前写法没有明显副作用。
- `track.c` 在历史窗口未稳定时直接 `return`，此时 `Track_Error` / `Lost_Flag` 保持旧值，主循环无从判断"本周期没采到"。
- `ReadFilter` 的过渡返回值 2 与"黑"=1 的语义靠调用方区分，新加传感器时容易误用。

## 下一步

- 若要调参可复现，把 `PID_Calc` 改成带 `dt` 的定周期调用（需主循环定时器支撑）。
- 需要时给 `Track_Read` 增加"本周期有效"的返回码，替代静默 `return`。

## 最近更新

- 2026-12-09 记录主循环顺序、模式时序表、灰度误差映射与 PID 实现约束。