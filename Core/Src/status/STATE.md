# status — Core/Src

## 当前状态

四个手写模块与 CubeMX 生成文件都在，GCC 13.3.1 构建通过；细节见 `AGENTS.md`。占用 **FLASH 19620 B（text 19580 + data 40）、RAM 1920 B**（链接器口径；`size` 的 data+bss 1928 B，多算 8 B 在 FLASH）。

五路循迹实测方向正确（线在左 → 左转）；`S0..S4 = PD3 / PD0 / PD1 / PD2 / PD4`，权重 `{+2,+1,0,-1,-2}`。极性「黑 → 高 1，白 → 低 0」，灯"亮" = **白**；取反只在 `Track_Read*()` 内做。`PD3/PD4` 已进 `chaox.ioc`。

**参数**：`Kp=60`、`Ki=0`、`Kd=10`；积分夹 ±50、输出夹 **±200**；`BaseSpeed=400`、`back_Speed=400`、`PWM_MAX=999`、`SPEED_SCALE_PCT=100` ⇒ 直行 `400/999` ≈ **40%**（未变），循迹差速 `400±200` ≈ **60% / 20%**。

**起转门槛**：实测占空比 **<40% 电机不转**（24% 时轮子完全不动），故后退也取 400；原地左转半径实测 **17 cm**（圆心偏右后轮，不再优化）。

**新行为**：丢线后先保持最后方向前进 `CHAOX_LOST_FORWARD_MS`（**400 ms**），全白持续超时才进 `MODE_LOST_BACK` 后退；后退期间每轮先 `Track_Read()`，见线立即 `Motor_Stop()`+`HAL_Delay(40)` 回循迹，超时 **400 ms**；后退修正 `400/650`、`650/400`、`400/400`。十字路口：≥3 路稳定黑连续 3 帧置 `Track_CrossFlag`，`CHAOX_CROSS_STOP=1` 下进入 `MODE_JUNCTION_STOP`（`Motor_Stop()`+LED 常亮，450 ms）→ 直行对齐 300 ms → `MODE_JUNCTION_TURN` 持续原地转向（`CHAOX_JUNCTION_TURN_DIR` 可切右；速度 450、名义 900 ms 仅用于打开确认窗口）→ 最后 250 ms 窗口内中心线稳定压线且非多路黑连续 3 帧即停止并短刹车（40 ms）→ 清锁存/复位计时、600 ms 后重武装恢复循迹；到最大 1400 ms 仍未确认则 `MODE_JUNCTION_FAILED` 停车锁存（LED 亮）。推进/转向期间不判路口、不进入丢线后退。按键段 `CHAOX_KEY_ENABLE=0` 整段屏蔽，**无路径进 `MODE_FOLLOW`**。

## 已知问题

- **上电即驱动（未修，已知接受）**：`CarMode` 初值 `MODE_TRACK_FORWARD`、唯一 `Motor_Stop()` 在 `CHAOX_SMOKE_TEST`（=0）内、`CCR` 初值 0（低有效 = 满通）⇒ 复位后第一轮即约 40% 前进，无启动闸门。
- **右轮后退未单独实测**：`RightMotor_Back()` 按左轮结论对称改成 `PWM_MAX - pwm`，只验证过左轮。
- 路口参数未实车标定：对齐 300、转向 900、窗口 250、最大 1400 ms 为初值；转向超时进入 `MODE_JUNCTION_FAILED` 后需断电，旧抬车解锁已移除。L 形急弯同时压到 ≥3 路仍可能误判成路口。
- `PID.c:31-35` 限幅 `if` 缩进触发 `-Wmisleading-indentation`（纯格式）；PID 无固定采样周期。
- `Track_Read()` 任一路未稳定即整轮静默 `return`，`Track_Error`/`Lost_Flag` 保持旧值，主循环不知道"本周期没采到"。
- 两个超时默认关闭：`CHAOX_RUN_TIMEOUT_MS`/`CHAOX_TURN_TIMEOUT_MS` 均 `0u`，别当安全网。
- `Car_Control_NonBlocking()` 从未被调用 ⇒ 避障整链不工作。
- `LastDirection` 符号与「err>0 = 线在左」对齐尚未实测；`main.c` 残留 95 处 U+FFFD（12 行）。

## 下一步

- `Track_Read()` 加"本周期有效"返回码，替代静默 `return`。
- 右轮后退单独上车确认；`CHAOX_BOOT_SPIN_TEST`/`CHAOX_LEFT_TEST` 排查完保持 0。
- 确认两个超时是否重新启用、`Car_Control_NonBlocking()` 接回或删。
- 路口标定：先调直行对齐（转后中心线在车左→加大 `CHAOX_JUNCTION_ADVANCE_MS`、在车右→减小），再调 90° 转向时长/窗口/最大；实车验证左右转与 L 形急弯误判。

## 最近更新

- 2026-12-16 路口由永久停车改为停车 450 ms→直行对齐轴心 300 ms→持续原地转向至确认（默认左，可右）→恢复循迹；失败锁存；修正路口重新武装计时；占用 19620/1920。
- 2026-12-16 路口判据放宽为 ≥3 路稳定黑连续 3 帧（起步免疫用 `Track_IsJunctionPattern`）；PID 改 `Kp=60`/`Kd=10`、输出夹 ±200 防细线摆动。
- 2026-12-16 丢线改为先保持最后方向前进 400 ms，超时才进 `MODE_LOST_BACK` 后退。
