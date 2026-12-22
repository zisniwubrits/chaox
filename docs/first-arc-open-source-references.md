# 第一处分路圆弧至主线：开源参考整理

- 适用对象：`chaox`，无机械臂组，STM32G474 + 五路数字灰度
- 整理日期：2026-12-22
- 检索范围：Gitee / GitCode。GitHub 因本机 hosts 将 `github.com` 指向 `127.0.0.1`，未能逐行核对。
- 结论：没有找到与“2025 级 电子系统设计创新基础 II 期末赛题”同课程、同几何（45° 空白 → 40 cm 水平 → R30 分路圆弧 → 3.64 cm 短直中点 T 口）的公开工程。以下为最接近的参考，按适用度排序。

## 快速索引

| 排序 | 仓库 | 平台 / 传感器 | 许可证 | 对第一处的价值 |
|---|---|---|---|---|
| 1 | [2024_H_AutoCar](https://gitcode.com/Embodied-AI-Workshop/2024_H_AutoCar) | MSPM0G3507；8 路灰度 + 编码器 + MPU6050 | MIT | 斜线 / 空白到弧线的捕获确认、出弧后的绝对航向对正 |
| 2 | [xunji_demo_1](https://gitcode.com/PZ1888/xunji_demo_1) | STM32F103C8T6；8 路灰度；无 IMU | 无独立 LICENSE 文件，README 写明用户代码可自由使用 | 圆弧 + 岔口的方向记忆、防抖、软接管和限速 |
| 3 | [Intelligent-medicine-delivery-car](https://gitee.com/cyaya6/Intelligent-medicine-delivery-car) | STM32F103；5 路灰度 + 编码器 + OpenMV | MulanPSL-2.0 | 五路硬件 / 极性、90° 原地转、路线状态组织；**没有自动 T 口 / 圆弧识别** |
| 补充 | [FrontierForge/automatic-driving-car](https://gitee.com/FrontierForge/automatic-driving-car) | 5 路灰度 + MPU6050（2024 电赛 H 题） | 未声明 | 空白直线与实线循迹之间的简化切换 |

> 注意：第 1 个仓库的平台不是 STM32；第 2、3 个仓库的硬件和几何也与本车不同。能借用的部分详见各节。

## 1. 赛道与当前实现

赛题图 1 第一处的几何关系：

```text
45° 空白斜线 → 2/3 号 40 cm 水平线 → R30 分路圆弧
→ 两弧间短直约 3.64 cm（主路从短直中点以 T 口接出）→ 主路直行
```

赛道整理见 [competition-plan.md](competition-plan.md)。

当前工程的相关实现：

- [mission.c](../Core/Src/mission.c)：`MISSION_T1_ARC_TO_MAIN`、`MISSION_T1_MERGE_MAIN`
- [mission_config.h](../Core/Inc/mission_config.h)：`MISSION_ARC_MERGE_YAW_DEG = 50`、`MISSION_ARC_FORCE_YAW_DEG = 65`、`MISSION_ARC_MERGE_TARGET_DEG = 12`
- 当前做法：3 路压黑 + 航向门控触发；车头压线时原地回正，未压线时单侧前进绕弯；最后回到 ±12° 内并压黑确认。

上述三个开源仓库都没有“R30 四分之一圆弧 + 垂直 T 横带”的直接实现。参考价值主要有四类：

1. 空白 / 斜线后的弧线捕获确认；
2. 圆弧段限速与退出；
3. 出弧后的绝对航向对正；
4. 岔口 / 分路的方向记忆与锁定。

## 2. 逐项说明

### 2.1 2024_H_AutoCar（首选）

- 仓库：<https://gitcode.com/Embodied-AI-Workshop/2024_H_AutoCar>
- 平台：MSPM0G3507（非 STM32）
- 硬件：8 路灰度 + 编码器 + MPU6050
- 许可证：MIT（README 声明原创应用代码）
- 说明文档：[docs/ALGORITHM.md](https://gitcode.com/Embodied-AI-Workshop/2024_H_AutoCar/blob/main/docs/ALGORITHM.md)
- 核心代码：[code/2024_H_AutoCar/app_autocar.c](https://gitcode.com/Embodied-AI-Workshop/2024_H_AutoCar/blob/main/code/2024_H_AutoCar/app_autocar.c)
- 关键函数 / 状态：
  - `H_BeginArc`、`H_FinishSegment`、`Task_HRoute_Update`、`H_BeginHeadingAlign`
  - `H_PHASE_ARC_CAPTURE`、`H_PHASE_ARC`、`H_PHASE_FORWARD_TURN`、`H_PHASE_HEADING_ALIGN`
- 关键判据：
  - 捕获方向按路线阶段固定，避免外侧探头擦到圆弧端点后反向修正。
  - 满足以下任一条件进入弧线循迹：中央两路至少一路连续有效 3 次；或任意 1～4 路连续稳定 6 个控制周期且已观察 ≥120 ms。
  - 捕获速度 18；2.6 s 超时；45° 最大切入角；弧线预计距离 30% 的捕获距离上限。
  - 进入循迹后的前 300 ms 锁定路线方向，外侧探头将速度限制为 20。
  - 弧线速度按偏差分档：40 / 34 / 28 / 22 / 20；相对转角 ≥135° 时限制为 26。
  - 半圆退出需要同时满足：检测到过黑线、相对 yaw ≥150°、连续丢线 ≥80 ms。
  - 绝对航向对正使用带 GZ 角速度阻尼的 PD：航向 ±3°、角速度 ±5°/s、稳定 80 ms 后才完成；对正前先刹 60 ms；完成后按已知路线航向重新锚定原点。
- 可借：
  - “多条件确认 + 最低观察时间 + 方向锁”的弧线捕获结构；
  - 弧线分档限速与出弧后的绝对航向 PD 对正；
  - 每段重新锚定 yaw 原点，抑制累计零漂。
- 不可照搬：
  - 8 路阈、编码器距离和 MSPM0 平台；
  - 150° 是半圆退出判据，R30 四分之一圆弧不能直接使用；
  - 该工程没有 T 口，`T1_MERGE_MAIN` 的横带判定仍需自定义。

### 2.2 xunji_demo_1（圆弧 + 岔口状态管理）

- 仓库：<https://gitcode.com/PZ1888/xunji_demo_1>
- README 给出的 AtomGit 镜像：<https://atomgit.com/PZ1888/xunji_demo_1>
- 平台：STM32F103C8T6
- 硬件：8 路灰度；无 IMU
- 许可证：仓库无独立 LICENSE 文件；README 写明用户代码可自由使用
- 核心代码：[Core/Src/main.c](https://gitcode.com/PZ1888/xunji_demo_1/blob/main/Core/Src/main.c)
- 关键入口：`Line_Scan`、`Fork_Position`、`Route_CountCrossing` 等
- 关键判据：
  - 岔口判据：两端各一组、中央两路为空，即 `groups == 2` 且中间两路都不压线。
  - 入岔前窄线偏差 >0.5 持续 30 ms 才记录来弯方向，方向证据保留 1500 ms。
  - 确认 10 ms 后选择对侧；窄线稳定 80 ms 后解除选路锁。
  - 选路后 300 ms 局部跟踪；160 ms 软接管限速。
  - 圆弧上限 1200；确认换环 / 选路接管上限 700。
  - 另有 `fork_rearm_ready` 等防止第二次相切点误判的锁存逻辑。
- 可借：
  - “来弯方向记忆 + 选路锁存 + 稳定解锁”的状态管理；
  - 圆弧限速、软接管限速和防抖时间窗；
  - README 中大量回放测试与失败案例的组织方式。
- 不可照搬：
  - 它的岔口是相切 / 环口，不是垂直 T 横带；
  - 8 路白线判据和 PWM 数值需要按本车五路灰度重新标定；
  - 它没有 IMU，缺少与 `MPU6050` 航向环配合的部分。

### 2.3 Intelligent-medicine-delivery-car（5 路硬件参考）

- 仓库：<https://gitee.com/cyaya6/Intelligent-medicine-delivery-car>
- 平台：STM32F103
- 硬件：5 路灰度 + 编码器 + OpenMV
- 许可证：MulanPSL-2.0
- 主要入口：
  - `USER/main.c`
  - `HARDWARE/Tracking/tracking.c`
  - `SYSTEM/myconfig/myconfig.c`
  - 五路距离转向版：[我写的-Stm32-距离转向-五路灰度循迹](https://gitee.com/cyaya6/Intelligent-medicine-delivery-car/tree/master/我写的-Stm32-距离转向-五路灰度循迹)
- 代码实际情况（重要更正）：
  - 距离版 `USER/main.c` 使用 `Car_go(cm)` 和 `spin_Turn(90°/180°)` 做距离盲走；路线切换依据数字识别结果，而不是自动识别 T 口。
  - `HARDWARE/Tracking/tracking.c` 只有五路误差查表；注释里“用最外两路识别十字 / 丁字”只是计划，未实现。
  - 因此该仓库没有本赛道意义上的 R30 圆弧或自动 T 口识别。
- 可借：
  - 五路灰度的极性、误差表和硬件读取方式；
  - 90° 原地转的实现；
  - 按识别结果组织路线状态的结构。
  - 仓库里另有陀螺仪转向版，其 `HARDWARE/Control/control.c` 可参考 MPU6050 角度环。
- 不适用：距离盲走；自动 T 口 / 圆弧检测。

### 2.4 补充：FrontierForge/automatic-driving-car

- 仓库：<https://gitee.com/FrontierForge/automatic-driving-car>
- 2024 电赛 H 题；5 路灰度 + MPU6050
- 许可证：未看到明确许可证说明
- 相关实现：
  - `Hardware/Task.c`：空白直线段用 `controlLoop(angle, speed)` 保持航向；`readSensors() != 0x1F` 时切换到 `Track()`。
  - `Hardware/Track.c`：简单的五路 PID。
- 用途：五路 + MPU6050 的“空白 ↔ 实线”切换简化参考。它不覆盖 R30 圆弧汇入 T 口，也没有自动选路，未列入前三。

## 3. 对第一处的借鉴顺序

1. **弧线捕获**：优先对照 2024_H_AutoCar 的 `H_PHASE_ARC_CAPTURE`。五路映射时用中间三路做等效确认，保留“最短观察时间 + 方向锁”，避免外侧单灯把车带反。
2. **弧线速度**：参考 2024_H_AutoCar 的按偏差分档限速，以及 xunji_demo_1 的圆弧上限 / 软接管；数值须按本车重新标定，不要直接照搬 40、1200、700 等。
3. **出弧汇入 T 口**：2024_H_AutoCar 的 `H_PHASE_FORWARD_TURN` + `H_PHASE_HEADING_ALIGN` 是最接近“单侧前进绕弯 → 航向对正”的结构；T 横带检测继续使用本车现有的“3 路压黑 + 航向门控”。
4. **返程与重复经过**：可用 2024_H_AutoCar 的每段重锚定 yaw 原点，配合 xunji_demo_1 的方向记忆 / 防抖，避免返程再次误触发分支。
5. **2021 F 题的使用边界**：只取五路硬件、极性和 90° 原地转；不要把它的距离盲走作为第一处主方案。

## 4. 检索说明与 GitHub 线索

检索过的关键词包括：

- `电子系统设计创新基础II`
- `数字识别循迹与搬运小车`
- `R30 分路 圆弧`
- `3.64 短直 T口`
- `五路灰度 分路圆弧`
- `四连环 循迹 小车 开源`

没有找到同课程、同几何的公开工程。GitHub 上出现了若干 2024 电赛 H 题同类项目，但本机目前无法逐行核对，以下仅作为线索，未列入正式排序：

- <https://github.com/hshsgxlj/stm32>
- <https://github.com/colorcard/STM32Car_H>
- <https://github.com/abcuer/2024-NUEDC-H-TI_CAR>

## 5. 许可证提醒

- 2024_H_AutoCar：README 声明原创应用代码为 MIT；仓库内 HAL / CMSIS 等第三方驱动按各自许可。
- xunji_demo_1：无独立 LICENSE 文件，README 许用户代码自由使用；如要复制代码到正式提交，建议先联系作者确认。
- Intelligent-medicine-delivery-car：MulanPSL-2.0。
- FrontierForge：未看到明确许可证说明，仅适合作为学习参考。
