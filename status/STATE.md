# status — chaox 根目录

## 当前状态

- 构建：`cmake --preset Debug && cmake --build build/Debug` 通过（纯 PATH 的 GCC 10.3.1，不依赖 ST bundle，故删 `.ld` 4 处 `(READONLY)`）；实测 **RAM 1904 B / FLASH 18652 B**（`CHAOX_SMOKE_TEST=0`，不含 6 段上电诊断序列）。
- 烧录已通并首烧（2026-12-13，OpenOCD + CMSIS-DAP）：芯片内是本仓库镜像；旧 Keil 固件备份 `build/fw-dump/old-firmware.bin`。
- 编码器不可用、只能开环：96 脚扫描无连续脉冲 ⇒ 编码器没接 MCU。方向极性实测正确：**方向脚高 = 前进**，左右一致。
- 五路循迹：`S0..S4 = PD3/PD0/PD1/PD2/PD4`（S1–S3 不按引脚号顺序），权重 `{+2,+1,0,-1,-2}`；模块「黑=高 1、白=低 0」、指示灯亮 = **白**，取反收在 `Track_ReadRaw()`/`Track_ReadMiddleSensor()` 内。`PD3/PD4` 已进 `chaox.ioc`。
- 控制参数：`Kp=150`、`Ki=0`、`Kd=45`，积分夹 ±50、输出夹 **±400**；`BaseSpeed=400`、`back_Speed=200`、`PWM_MAX=999`、`SPEED_SCALE_PCT=100` ⇒ 直行 ≈40% 占空比，满差速 **80% / 0%**。

## 已知问题

- `CHAOX_RUN_TIMEOUT_MS` / `CHAOX_TURN_TIMEOUT_MS` 均为 `0u` = **默认关闭**，别当安全网依赖：既无停机兜底、也无自动掉头。
- 满差速时内侧占空比 0%（`400-400`），1 kHz 下等于停转；线宽 1.5–1.8 cm、间距 <1 cm ⇒ 常 2–3 路压黑、`err` 常 ±4，`Kp=150` 下极易打满 ±400。
- `MODE_LOST_BACK` 期间不采样，`Track_Error` 冻结；`Car_Control_NonBlocking()` 无人调用 ⇒ 避障整链不工作、跟随测距恒 0（该模式已按 300 ms 过期即停）。
- `LastDirection` 符号与「err>0 = 线在左」是否对齐未实测；PE1–PE4 上**无按键**（PE1 悬空低）。
- **硬件未解项**：① PT5126A 手册矛盾（p.8 VIH=0.7×VCC→3.5V，p.7 写 1.8/3.3V）；② 超声板是 PD6/PD7、代码用 PB15/PB14 ⇒ 零避障；③ 无 STBY/保险/急停，SOP8 版 1.3 A 上限。
- 探针是 CMSIS-DAP 非 ST-Link，pyOCD 无 G4 target、pack 被墙 ⇒ 只读。`main.c` 残留 95 处 U+FFFD（12 行注释）。
- **调试手段**：`halt()` 后直写 `GPIOx->BSRR`/`TIMx->CCR1..3`（`CCR=PWM_MAX-duty`，999）；pyOCD 须 `target_override="cortex_m"`+`attach`、`GPIOD` 基址 `0x48000C00`。

## 下一步

- 架空上电池判 **VIH 是否过得去**（某占空比不动 = 落进 3.5V 档，需改 VCC 或加电平转换，**先问人**）。
- 编码器按原理图复查接在哪或是否没装（硬件，**先问人**）；确认前按开环推进。
- 修超声引脚（改 `chaox.ioc` + `MX_*_Init`，**必须问人**）；补斜坡/限流。
- 决定两个超时要不要重新启用（启用前先确认停机后出得来）；定 `MODE_STOP`/`MODE_LOST_BACK` 是否补采样（**先问人**）。
- 实测满差速 0% 起步与线宽匹配，再定是否降 `Kp` / 加死区；`Car_Control_NonBlocking()` 接主循环或删。

## 最近更新

- 2026-12-14 **文档对齐源码**：参数改 `Kp=150`/±400/`SPEED_SCALE_PCT=100` 并重算差速占空比；占用统一 RAM 1904 B / FLASH 18652 B；删已修项与旧引脚残留。
- 2026-12-14 **编码治理**：`Core/Src`、`Core/Inc` 全量迁 UTF-8（无 BOM、CRLF），实改 3 个文件；链接占用与 `.text` 逐字节不变。
- 2026-12-14 循迹 3 路 → **5 路**上线实测方向正确，修极性反相；`PD3/PD4` 进 `chaox.ioc` 并用 CubeMX 6.16 复现。
- 2026-12-13 推翻"编码器 8 脚恒 0 = 功率级没电"；扫描结论是编码器没接 MCU、只能开环。
- 2026-12-13 修 `Motor_Stop()` 假停车；验证 PWM/方向/定时器正常；打通构建与烧录，备份旧固件。