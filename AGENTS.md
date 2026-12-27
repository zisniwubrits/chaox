# chaox — STM32G474 无机械臂组小车

STM32G474VETx（LQFP100，512K FLASH / 128K RAM），裸机 HAL；CubeMX 生成外设骨架，`Core/` 是手写控制。`main.c` 默认 `CHAOX_MISSION_ENABLE=1u`，运行 `mission.c` 的赛题状态机；当前 `mission_config.h` 中 `MISSION_NO_VISION_MODE=1U`（不启用视觉协议，识别点停车后用预设数字），另含空白区、正五边形、圆环/虚线、返程任务。旧五路循迹/路口/掉头状态机只有在 `CHAOX_MISSION_ENABLE=0` 且 `CHAOX_IMU_SMOKE_TEST=0` 时才编译，属回退路径；`CHAOX_IMU_SMOKE_TEST=1` 只跑 IMU 冒烟测试。参赛组别为无机械臂组（见 `docs/competition-plan.md`）。

## 构建

```powershell
cmake --preset Debug          # 首次或改 CMake 后
cmake --build build/Debug     # 产物 build/Debug/chaox.elf
```

- 工具链脚本 `cmake/gcc-arm-none-eabi.cmake` 只按 PATH 找 `arm-none-eabi-`，不依赖固定 ST bundle 路径。完成判据：退出码 0 且输出 `Linking C executable chaox.elf`；FLASH/RAM 以本次链接输出为准，不抄缓存。
- `STM32G474XX_FLASH.ld` 的 4 处 `(READONLY)` 段属性已删（更老的 binutils 会报错）；不要加回。
- Python 工具装在项目 `.venv`，用 `.\.venv\Scripts\python.exe` 全路径，不依赖激活，不提交。

## flash.py（构建/烧录入口）

`.\.venv\Scripts\python.exe flash.py` 开 GUI；CLI：`--build-only` / `--no-build` / `--probe` / `--motor` / `--no-motor` / `-h`。

- 电机：`--motor`（GUI 勾选「启动马达」）注入 `CHAOX_MOTOR_DISABLE=0`；默认/`--no-motor` 为 `1`（电机禁转测试版，根 `CMakeLists.txt` 默认也是 1）。每次构建显式 configure 该 cache 变量并核对 `compile_commands.json` 中 `motor.c` 的宏；切换后须重编 `motor.c.obj`。直接 `cmake --build` 沿用 cache 旧值。`--no-build`/仅烧录不重编，模式与现有固件不符会拒绝烧录；勾选马达前先架高车轮。
- 烧录用 OpenOCD + `interface/cmsis-dap.cfg`、`target/stm32g4x.cfg`，`program build/Debug/chaox.elf verify` 后 `reset run`；成功判据 `Programming Finished` + `Verified OK`。
- `--probe` 只 `init` + `shutdown`（不擦不写），有目标识别信息且无 Error 判已连接；未连接退出码 2，其他错误 1。
- 日志在 `build/tmp/`（`flash-*.log`）；OpenOCD 查找顺序 `OPENOCD` 环境变量 → WinGet xPack → PATH。

## 烧录与只读探测

- 探针是 CMSIS-DAP（不是 ST-Link），`STM32_Programmer_CLI` 未安装。OpenOCD 0.12 xPack 必须用 `-s <openocd>/scripts` 指定 scripts 目录。
- **烧录由人执行**。覆盖前确认旧固件备份 `build/fw-dump/old-firmware.bin`（SHA256 `21d03e8a…`）仍在。回滚：同一 OpenOCD 连接 `program build/fw-dump/old-firmware.bin 0x08000000 verify` 后 `reset`。
- agent 只做只读探测，不烧不擦：`.\.venv\Scripts\pyocd.exe list`，再用 `.\.venv\Scripts\pyocd.exe cmd -t cortex_m` 读 `0xE0042000`（DEV_ID 0x469 → STM32G474）与 `0x1FFF75E0`（0x200 → 512K FLASH）。pyOCD 无内置 G4 target，只作只读探测。
- 大块读坑：这块 DAPLink 对 ≥256B 的块读约 10s 超时，`savemem` 整片必败；要 attach 后按 128B 分块读（整片 512K 约 30s）。

## 分工与提交

- 用户向 Antigravity 说明需求，Antigravity 保留用户原意，将需求转译为给 GPT 的提示词。GPT 按提示词和项目约束执行任务，并向用户反馈结果。
- 统筹只拆分、派单、汇总；调研、实现各由独立子智能体负责，实现者遵守硬约束、一次只交一个可独立验收的单元。需独立验收时，验收者新起、不共享实现者上下文，不按自述代替验证；验收只读，自行补 PATH 构建并回报退出码、`Linking C executable chaox.elf`、占用，不改文件、不烧录，问题回统筹再打回实现者。烧录与上车测试由人执行。
- 验证分级：**仅在极其必要时才起独立子智能体进行验收**（如涉及构建链、外设/引脚/时钟、跨模块重大重构或高风险改动）；一般的小调整（如参数微调、小范围逻辑修改、纯文档/注释/格式改动）无需起子智能体验收，由当前执行方自检构建并核对 diff 即可收口。同批缺陷修完由实现者自检 + 统筹看 diff 收口，不再全量复验。
- 提交：一个可独立验收的单元完成后提交一次；message `类型: 摘要`（`feat`/`fix`/`docs`/`chore`/`build`），中文说清改了什么 + 为什么。不提交 `build/`、`.venv/`、dump、日志等；确认 `.gitignore` 已覆盖，没覆盖就补、不要硬加；提交前 `git status` + `git diff --stat`，不用 `git add -A`。用户要求节点提交时主动提交并回报 hash。

## 硬约束

- `chaox.ioc` 与 `MX_*_Init()` 的引脚、外设、时钟参数先问人，不擅改。
- CubeMX 生成文件只改 `/* USER CODE BEGIN ... END */` 内；块外会被覆盖，手写模块除外。
- 源码统一 UTF-8 无 BOM、CRLF；新增/修改中文注释照此。
- `Drivers/` 是厂商 HAL，只读；要改行为在 `Core/` 封装。
- 临时文件只写工作区内（优先 `build/` 及 `build/tmp/`），不写 `%TEMP%`、用户目录、盘根；派单时写进子智能体指令。

## 目录路由

| 触发 | 读 |
|---|---|
| 模块划分、默认 mission 与旧回退、硬件映射（时钟/电机/灰度/超声/按键/LED/USART3/I2C4） | `Core/AGENTS.md` |
| 接口、声明、加模块、头文件索引 | `Core/Inc/AGENTS.md` |
| 实现（main、mission、vision_uart、mpu6050、track、motor、PID） | `Core/Src/AGENTS.md` |
| 动 Keil 工程或清构建产物 | `MDK-ARM/AGENTS.md` |
| 查原理图、引脚与供电资料 | `private/AGENTS.md` |

## status/

每目录的 `status/STATE.md` 记当前状态。**重大变更后**更新对应那份：运动行为、模式时序、模块划分、构建链或外设用法；改注释、小 bug、格式不动。固定四节：`当前状态 / 已知问题 / 下一步 / 最近更新`。每份 ≤2500 字符，`最近更新` ≤5 条（旧条直接删，不归档）；只写现在与未解决，不写调试流水账。
