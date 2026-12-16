# status — chaox 根目录

## 当前状态

- 构建：`cmake --preset Debug && cmake --build build/Debug` 通过（CMakeCache 钉 GCC 10.3.1；PATH 首位已 14.2.1，重 preset 会换）。占用 **FLASH 18752 B（text 18712 + data 40）、RAM 1888 B**（链接器口径；`size` 的 data+bss 1896 B，多算 8 B 在 FLASH）。
- 烧录已通（2026-12-13，OpenOCD + CMSIS-DAP），芯片内是本仓库镜像；旧 Keil 固件备份 `build/fw-dump/old-firmware.bin`。
- 编码器不可用、只能开环；方向极性实测正确：**方向脚高 = 前进**，左右一致。
- 五路循迹：`S0..S4 = PD3/PD0/PD1/PD2/PD4`；「黑=高 1、白=低 0」、灯亮 = **白**，取反收在 `Track_Read*()` 内。`PD3/PD4` 已进 `chaox.ioc`。
- 控制参数：`Kp=60`、`Ki=0`、`Kd=10`，输出夹 **±200**；`BaseSpeed=400`、`back_Speed=400`、`PWM_MAX=999` ⇒ 直行 ≈40%（未变），循迹差速 `400±200` ≈ **60% / 20%**。实测 **<40% 占空比起转不起来**（24% 完全不动）；原地左转半径 **17 cm**（轮距约 25 cm，理论下限 12.5 cm，圆心偏右后轮，不再优化）。
- 新行为：丢线先保持最后方向前进 **400 ms**，超时才进后退；后退每轮先采样、见线即回，超时 **400 ms**（后退 400/650）；十字路口：≥3 路稳定黑连续 3 帧（十字/单侧 T）⇒ `Motor_Stop()` + LED 常亮 **永久锁死**（`CHAOX_CROSS_STOP=1`），起步免疫用瞬时 `Track_IsJunctionPattern()`；`CHAOX_KEY_ENABLE=0` 屏蔽按键，**无路径进 `MODE_FOLLOW`**。

## 已知问题

- **上电即驱动（未修，已知接受）**：`CarMode` 初值 `MODE_TRACK_FORWARD`、`Motor_Stop()` 只在 `CHAOX_SMOKE_TEST`（=0）内 ⇒ 复位后第一轮即约 40% 前进。**处置：用实体电源开关控制上电**。
- `CHAOX_RUN_TIMEOUT_MS` / `CHAOX_TURN_TIMEOUT_MS` 均 `0u` = **默认关闭**，别当安全网依赖。
- 路口锁死无复位按键，只能断电；L 形急弯贴边同时压到 ≥3 路仍可能误判成路口。右轮后退未单独实测。
- 线宽 **0.75–0.9 cm（约为原 1.5–1.8 cm 的一半）**、五路间距 <1 cm ⇒ 单路/少数路压黑更常见；PID 降到 `Kp=60`/`Kd=10`、输出夹 ±200，细线摆动仍需实车验证，内侧最低 200（<40% 门槛）可能停转。
- `Car_Control_NonBlocking()` 无人调用 ⇒ 避障不工作、跟随测距恒 0（`MODE_FOLLOW` 也已不可达）。
- `LastDirection` 符号与「err>0 = 线在左」是否对齐未实测；PE1–PE4 上**无按键**（PE1 悬空低）。
- **硬件未解项**：① PT5126A 手册矛盾（p.8 VIH=0.7×VCC→3.5V，p.7 写 1.8/3.3V）；② 超声板 PD6/PD7、代码用 PB15/PB14 ⇒ 零避障；③ 无 STBY/保险/急停，SOP8 版 1.3 A 上限。
- 探针是 CMSIS-DAP 非 ST-Link，pyOCD 无 G4 target ⇒ 只读。`main.c` 残留 95 处 U+FFFD（12 行）。
- **调试**：`halt()` 后直写 `GPIOx->BSRR`/`TIMx->CCR1..3`（`CCR=999-duty`）。

## 下一步

- 架空上电池判 **VIH 是否过得去**；编码器按原理图复查接在哪或没装。均**先问人**。
- 修超声引脚（改 `chaox.ioc` + `MX_*_Init`，**必须问人**）；补斜坡/限流。
- 右轮后退单独实测；`CHAOX_BOOT_SPIN_TEST`/`CHAOX_LEFT_TEST` 排查完保持 0。
- 定两个超时是否重新启用；`Car_Control_NonBlocking()` 接回主循环或删。

## 最近更新

- 2026-12-14 同步路口停车锁死、丢线 400 ms、按键屏蔽、40% 起转门槛与 18752/1888 占用。
- 2026-12-14 **事实回填**：「上电即驱动」写回已知问题；占用改链接器口径。
- 2026-12-14 **文档对齐源码**：参数改 `Kp=150`/±400/`SPEED_SCALE_PCT=100`。
- 2026-12-16 丢线改为先保持最后方向前进 400 ms、超时才后退；赛道线宽改为原来一半（约 0.75–0.9 cm）。
- 2026-12-16 路口判据放宽为 ≥3 路稳定黑连续 3 帧（起步免疫用 `Track_IsJunctionPattern`）；PID 改 `Kp=60`/`Kd=10`、输出夹 ±200 防细线摆动。
