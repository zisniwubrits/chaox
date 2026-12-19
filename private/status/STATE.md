# status — private

## 当前状态

- 目录含 V2 底板原理图；本分支已在 CubeMX 启用 `S8`（`USART3 PD8/PD9`，115200 8N1，接 AIoTDK 视觉 `UART0`）与 `P4`（`I2C1 PA15/PB7`，400 kHz Fast Mode，避开 `PB8/BOOT0`，接 MPU6050）。

## 已知问题

- 原理图是 PDF，无文本层可检索；文件名含 `=`，脚本引用时需加引号。
- 待实车标定 `MISSION_YAW_SIGN`（MPU6050 航向符号）与 `MISSION_SPEED_CM_PER_S`（开环车速）。
- 是否补焊物理发车键及启用 `PC4` 蜂鸣器尚未最终确认；部分旧引脚（如超声 `PD6/PD7`、PT5126A 电平）待对照原理图收口。

## 下一步

- 上车实测标定 `MISSION_YAW_SIGN` 与 `MISSION_SPEED_CM_PER_S`，并确认是否补焊发车键/启用 `PC4` 蜂鸣器。
- 将原理图核对结论（驱动型号、电源轨、灰度接口电平）持续补进 `../Core/AGENTS.md`。

## 最近更新

- 2026-12-19 更新 `S8 (USART3 PD8/PD9)` 与 `P4 (I2C1 PA15/PB7)` 已在 CubeMX 启用，记录实车标定与按键/蜂鸣器待定项。
- 2026-12-09 建立资料目录约定。
