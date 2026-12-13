# status — Core/Src

## 当前状态

四个手写模块（main / track / motor / PID）与 CubeMX 生成文件都在，GCC 构建通过；细节见同级 `AGENTS.md`。

循迹为**五路**且台架实测方向正确（线在左 → 左转）；`S0..S4 = PD3 / PD0 / PD1 / PD2 / PD4`（S1–S3 不按引脚号顺序），权重 `{+2,+1,0,-1,-2}`。`PD3/PD4` 已进 `chaox.ioc`（`GPIO_Input`+`GPIO_PULLUP`，`Mcu.PinsNb=27`），CubeMX 6.16 复现，`gpio.c` 逐行一致。

**极性**：模块「检测到黑 → 输出高 1，白底 → 低 0」，指示灯"亮" = 检测到**白**；取反只做在 `Track_ReadRaw()` 与 `Track_ReadMiddleSensor()` 内部，返回 0 仍表示"检测到黑"，下游一律未动。

**参数**：`Kp=150`、`Ki=0`、`Kd=45`，积分夹 ±50、输出夹 **±400**；`BaseSpeed=400`、`back_Speed=200`、`PWM_MAX=999`、`SPEED_SCALE_PCT=100`（四个电机函数限幅后统一乘）⇒ 直行 `400/999` ≈ **40%**，满差速 `400±400` → **80% / 0%**。

## 已知问题

- `PID.c:25-29` 限幅 `if` 缩进不一致触发 `-Wmisleading-indentation`；行为正确，纯格式。
- PID 无固定采样周期（`last_error`/`integral` 为静态量，无 dt），`Ki=0` 才让这种写法无明显副作用。
- `Track_Read()` 任一路历史未稳定即整轮静默 `return`，`Track_Error` / `Lost_Flag` 保持旧值，主循环无从判断"本周期没采到"；`Track_Filter()` 三态返回值靠调用方区分语义，易误用。
- **两个超时默认关闭**：`CHAOX_RUN_TIMEOUT_MS` / `CHAOX_TURN_TIMEOUT_MS` 都是 `0u`（`main.c:86/88`），「上电 60 s 停机」「30 s 强制掉头」都不再生效，**不要当安全网依赖**；`StartTick` 已在 `main.c:289` 赋值。
- `MODE_LOST_BACK`（全白丢线、后退约 300 ms）期间不调用 `Track_Read()`，`Track_Error` 冻结。
- `Car_Control_NonBlocking()` 从未被调用（已被 `--gc-sections` 删除）⇒ HC-SR04 避障整链不工作；`MODE_FOLLOW` 已按 `DISTANCE_STALE_MS=300` 过期即 `Motor_Stop()`。
- 满差速时内侧占空比 0%，1 kHz 下等于停转；胶带宽 1.5–1.8 cm、间距 <1 cm ⇒ "恰好一路压线"很难，正常 2–3 路同时压黑，`err` 常在 ±4；`Kp=150` 让 `|err|>=3` 就可能打满 ±400。
- `LastDirection` 由 err 符号推导（<0→-1、>0→+1），`MODE_LOST_BACK` 据此选后退方向；与「err>0 = 线在左」是否对齐尚未实测。
- `main.c` 仍有 **95 处历史 U+FFFD**（12 行注释，原始字不可还原），见到可顺手补正。

## 下一步

- 给 `Track_Read()` 增加"本周期有效"返回码，替代静默 `return`；`MODE_STOP` / `MODE_LOST_BACK` 期间是否补采样要看丢线回退策略再定。
- 确认两个超时是否重新启用（属时序约定，**改前先问人**）；`Car_Control_NonBlocking()` 接进主循环或删掉。
- 实测满差速 0% 起步与线宽匹配，再定降 `Kp`、加最小占空比死区或改 PWM 频率。
- 若要调参可复现，把 `PID_Calc` 改成带 `dt` 的定周期调用（需主循环定时器支撑）。

## 最近更新

- 2026-12-14 **文档对齐源码**：参数改 `Kp=150`/±400/`SPEED_SCALE_PCT=100`，差速占空比重算 40% / 80% / 0%；删已修的 `StartTick`、"上电即驱动"、"无过期判据"等旧结论。
- 2026-12-14 **编码治理**：`Core/Src/*.c`、`Core/Inc/*.h` 由 GBK/混合编码迁为 UTF-8（无 BOM、CRLF），实改 `main.c`/`motor.c`/`track.c`；链接占用与 `.text` 逐字节不变。
- 2026-12-14 五路循迹上线并实测方向正确，修极性（取反收进 `Track_ReadRaw()`/`Track_ReadMiddleSensor()`）；`PD3/PD4` 进 `chaox.ioc` 并用 CubeMX 6.16 复现。
- 2026-12-09 记录主循环顺序、模式时序表、灰度误差映射与 PID 实现约束。