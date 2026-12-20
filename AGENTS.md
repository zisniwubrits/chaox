# chaox — STM32G474 循迹避障小车

STM32G474VETx（LQFP100，512K FLASH / 128K RAM），裸机 HAL。CubeMX 生成外设骨架，`Core/` 里是手写运动控制：五路灰度循迹（避障与跟随代码保留，当前未接入/不可达）+ 掉头、丢线后退、路口识别后停车→直行对齐轴心→原地约 90° 转向→恢复循迹（方向可编译期选择，默认左转）。参赛组别为**无机械臂组**（不要求机械臂取放件，速度分 40 分；详见 `docs/competition-plan.md`）。

## 构建与验证

构建脚本是**纯 PATH 型**（`cmake/gcc-arm-none-eabi.cmake` 只找 `arm-none-eabi-` 前缀，没有硬编码 bundle 路径），本机 PATH 上已有 cmake 4.2.0 / ninja / 多代 arm-none-eabi-gcc：**首位是 14.2.1**（`C:\Program Files (x86)\Arm GNU Toolchain arm-none-eabi\14.2 rel1\bin`），其后还有 10.3.1、13.2-R1。**当前 `build/Debug` 的 CMakeCache 钉在 ST bundle 13.3.1**（`C:\Users\zbrg\AppData\Local\stm32cube\bundles\gnu-tools-for-stm32\13.3.1+st.9`），所以下文/STATE 里的占用数字只对该编译器成立；重新 `cmake --preset Debug` 会按 PATH 选到 14.2.1，产物占用随之变化，且 ld 2.43 会额外警告 `LOAD segment with RWX permissions`。不需要 ST bundle 也能编：

```powershell
cmake --preset Debug          # 首次，或改了 CMake 文件之后
cmake --build build/Debug     # 增量构建，产物 build/Debug/chaox.elf
```

以退出码 0 且出现 `Linking C executable chaox.elf` 为完成标准，链接时会打印占用：**FLASH 19620 B（text 19580 + data 40）、RAM 1920 B**（链接器口径，GCC 13.3.1；`arm-none-eabi-size` 的 `data 40 + bss 1888` = 1928 B，多算的 8 B 是 `.init_array`/`.fini_array`，实占 FLASH）。`CHAOX_SMOKE_TEST=0` 时不含 6 段上电诊断序列。编码相关告警不是失败。

`STM32G474XX_FLASH.ld` 里 4 处段属性 `(READONLY)` **已被删掉**（`.ARM.extab` / `.preinit_array` / `.init_array` / `.fini_array`）：该属性要 binutils ≥ 2.39，老的 10.3.1（ld 2.36.1）会报 `non constant or forward reference address expression`。删掉后布局不受影响（本工程没有 `.ARM.extab`/`.ARM.exidx` 输入节），换回 13.3.1 也照样能编，**不要"顺手"加回去**。

ST bundle 的 gnu-tools 13.3.1 已在本机（`C:\Users\zbrg\AppData\Local\stm32cube\bundles\gnu-tools-for-stm32\13.3.1+st.9`）并被当前 `build/Debug` 使用；要换版本时前置 PATH 即可，`.ld` 无需还原。

### Python 工具（venv）

Python 侧的工具（`pyocd` 探针/烧录、脚本、分析）**一律装在项目内 `.venv`**，不往全局 Python 里装包，也不把 venv 提交入库（`.gitignore` 已忽略 `.venv/`）：

```powershell
python -m venv .venv                                   # 首次，已在则跳过
.\.venv\Scripts\python.exe -m pip install pyocd        # 需要新工具时
.\.venv\Scripts\pyocd.exe list                         # 例：列调试探针
```

调用时写全路径 `.\.venv\Scripts\...`，不要依赖激活（`Activate.ps1` 可能被执行策略拦下）。

### 一键构建 / 烧录（`flash.py`）

仓库根的 `flash.py`（纯标准库，tkinter GUI + 可选命令行）：
- GUI：`.\.venv\Scripts\python.exe flash.py` 打开窗口（ttk vista + 雅黑 9 号，风格对齐 `GIGachaExpectation/src/gui.py`）：按钮「编译+烧录」「仅烧录」「仅编译」「探测连接」，复选框「启动马达（取消=电机禁转测试版）」**默认不勾选**；后台线程跑 cmake/OpenOCD，日志实时滚动，完成后弹窗；状态栏显示结果与「探针：已连接/未连接/探测异常」。
- 命令行：`--build-only` / `--no-build` / `--probe` / `--motor` / `--no-motor` / `-h`。`--motor`（勾选）= 正常输出电机 `CHAOX_MOTOR_DISABLE=0`；`--no-motor`（默认，不勾选）= 电机禁转测试版 `=1`。
- 电机开关：根 `CMakeLists.txt` 的 cache 变量 `CHAOX_MOTOR_DISABLE`（默认 `1`）经 `target_compile_definitions` 注入，`Core/Src/motor.c` 用 `#ifndef` 兜底 `1`。每次构建先 `cmake -S . -B build/Debug -DCHAOX_MOTOR_DISABLE=<0|1>`（未配置过则 `cmake --preset Debug -D...`）再 `cmake --build build/Debug`，核对 `build/Debug/compile_commands.json` 里 motor.c 的 `-DCHAOX_MOTOR_DISABLE=`，切换模式后要求 `motor.c.obj` 重编。直接 `cmake --build build/Debug` 会沿用 cache 里上次的值；走 `flash.py` 构建每次显式写入所选值（默认 1）。`--no-build`/「仅烧录」不重编，显式模式与现有固件不符会拒绝烧录，并在日志显示实际固件模式。
- 烧录：按下方现役 OpenOCD 参数烧 `build/Debug/chaox.elf`（`reset run` 收尾，成功判据 `Programming Finished` + `Verified OK`）；`--probe`/「探测连接」只用 `-c init -c shutdown`（不擦不写），输出含目标识别信息（Cortex-M / SWD DPIDR / stm32g4x.cpu 等）且无 Error 判已连接（退出码 0；探针未连接退出码 2，并用 `.venv\Scripts\pyocd.exe list` 辅助佐证；其他错误 1）。OpenOCD 按 `OPENOCD` 环境变量 → WinGet xPack 目录 → PATH 查找。日志写到 `build/tmp/`（`flash-configure.log` / `flash-build.log` / `flash-openocd.log` / `flash-probe.log` / `flash-probe-pyocd.log`）。

### 烧录与探测板子

探针是 **CMSIS-DAP**（`ARM DAPLink CMSIS-DAP`，本机 Unique ID `65566DBE`），**不是 ST-Link**；`STM32_Programmer_CLI` 未安装，`.vscode/launch.json` 的 `stlinkgdbtarget` 与下面这条老命令都用不了，留着备查：

```powershell
# 仅当哪天换回 ST-Link 才有意义
& "$b\programmer\2.21.0\bin\STM32_Programmer_CLI.exe" -c port=SWD -w build/Debug/chaox.elf -v -rst
```

现役烧录通道是 **OpenOCD 0.12（xPack，winget 装）**，脚本自带 `target/stm32g4x.cfg`。**必须加 `-s` 指到它的 scripts 目录**，否则找不到 cfg 文件：

```powershell
$root = "$env:LOCALAPPDATA\Microsoft\WinGet\Packages\xpack-dev-tools.openocd-xpack_Microsoft.Winget.Source_8wekyb3d8bbwe\xpack-openocd-0.12.0-7"
& "$root\bin\openocd.exe" -s "$root\openocd\scripts" `
    -f interface/cmsis-dap.cfg -f target/stm32g4x.cfg `
    -c "init" -c "reset halt" -c "program build/Debug/chaox.elf verify" -c "reset halt" -c "shutdown"
```

成功标志：`** Programming Finished **` / `** Verified OK **`，且 `halted ... msp:` 变成 `0x20020000`（新镜像的 `_estack`；旧 Keil 镜像是 `0x200007A8`）。烧完停在 halt，要让它跑就 `-c "reset run"` 或断电重上电。flash 是 **dual-bank** 模式，OpenOCD 会在末尾补 4 字节对齐并多擦一段（`0x08004888..0x08004FFF`），属正常。

**烧录由人执行**；覆盖芯片前先确认旧镜像备份还在（`build/fw-dump/old-firmware.bin`，SHA256 `21d03e8a…`）。

**一键回落 / 恢复原状**（两条路）：

```powershell
# a) 上电冒烟自检已默认关闭（Core/Src/main.c 里 CHAOX_SMOKE_TEST = 0）；要恢复自检就置 1，重编 + 重烧
# b) 整片回滚到出厂那份 Keil 旧固件（512K 全片镜像，按绝对地址写入）
& "$root\bin\openocd.exe" -s "$root\openocd\scripts" -f interface/cmsis-dap.cfg -f target/stm32g4x.cfg `
    -c "init" -c "program build/fw-dump/old-firmware.bin 0x08000000 verify" -c "reset" -c "shutdown"
```

agent 只做只读探测，不烧不擦：

```powershell
.\.venv\Scripts\pyocd.exe list          # 探针是否枚举
@"
read32 0xe0042000
read32 0x1fff75e0
"@ | .\.venv\Scripts\pyocd.exe cmd -t cortex_m
# 0xE0042000 = 0x20036469 → DEV_ID 0x469 即 STM32G474；0x1FFF75E0 = 0x00000200 → 512K FLASH
```

pyOCD 0.47 **没有内置 G4 target**（`pyocd list --targets` 无 `stm32g474`），pack 路线也走不通（`keil.com/pack/*.pack` 与 `keilpack.azureedge.net` 在本机被 TLS 重置），所以 pyOCD 只能当只读工具。

**读大块内存的坑**：这块 DAPLink 对 ≥256 B 的块读会在 10 s 处超时，`savemem` 整片读必然失败；要 `attach` 连接后按 **128 B 分块**读（整片 512K 约 30 s）。

## 分工（agent 工作流）

- **统筹 agent 只做拆分、派单、汇总**：把需求拆成"改动范围 + 验收判据"，不亲自调研/实现/验收。
- **调研、实现各由一个独立子智能体承担**；要不要独立验收见下面「验证分级」。真要验收时，验收者**不得与实现者共享上下文**（新起子智能体，不 fork 实现者），也不按实现者的自述代替验证。
- 实现子智能体受下面「硬约束」全约束，一次只交一个可独立验收的单元。
- 验收子智能体自己补 PATH 跑构建，回报退出码、`Linking C executable chaox.elf` 是否出现、RAM/FLASH 占用；它只读——不改文件、不烧录，问题回给统筹 agent 再打回实现者。
- 烧录与上车测试由人执行。

### 验证分级（别过度验收）

- **纯文档 / 注释 / 格式 / 错别字**：实现者自检（能编过就够），**不派独立验收子智能体**。
- **动了行为、构建链、外设用法、引脚、模式时序**：才派独立验收子智能体（新起，不与实现者共享上下文）。
- 同一批改动**不重复复验**：验收者报的具体缺陷修完后，由实现者自检 + 统筹 agent 看 diff 收口，不再开第二轮全量复验。

### 提交（commit 纪律）

- 一个**可独立验收的单元**做完、并过了它那一级的验证，就提交一次；不攒成一个大提交，也不中途提交半成品。
- message 用 `类型: 摘要`：类型取 `feat` / `fix` / `docs` / `chore` / `build`，摘要用中文一句话说清"改了什么 + 为什么"。正文可选，只在需要解释时写。
- **不提交**：`build/` 下的产物与临时目录、`.venv/`、dump、日志、探针脚本产物。确认 `.gitignore` 已覆盖；没覆盖就补 `.gitignore`，不要硬加。
- 提交前先 `git status` + `git diff --stat` 自查：暂存集合必须正好是本次单元的全部改动，**不要 `git add -A`** 顺手带走无关改动。
- 用户要求"必要改动节点要提交"：完成一个节点后主动提交并回报 hash，不要等用户催。

## 硬约束

- **CubeMX 配置先问人**：`chaox.ioc` 与 `MX_*_Init()` 里的引脚、外设、时钟参数是既定硬件事实，任何改动先问用户。
- **只改 `/* USER CODE BEGIN ... END */` 之间的内容**：`Core/Src` 的生成文件里，块外代码会在 CubeMX 重新生成时被覆盖。
- **源码统一 UTF-8（无 BOM）、CRLF 换行**：`Core/Src/*.c`、`Core/Inc/*.h` 已全部迁移完成（2026-12-14），新增/修改的中文注释一律按 UTF-8 写；编译器只按字节跳过注释，编码不影响生成代码。**不再需要字节级锚点替换，正常编辑即可**，整文件读写是安全的。历史说明：`Core/Src/main.c` 里仍有 **95 处历史遗留的 U+FFFD 损坏字符**（分布在 12 行注释里，转码时按原字节保留），原始字已不可还原，见到可顺手补正。`.md` 文档同样是 UTF-8。
- **`Drivers/` 是厂商 HAL，只读**：要改行为就在 `Core/` 上加封装。
- **临时文件只写工作区内**：脚本、dump、日志、渲染出的图片、中间产物一律落在仓库目录里（优先 `build/`，已被 gitignore；如 `build/fw-dump/`、`build/tmp/`），**不要**写 `%TEMP%`、用户目录、`C:\` 根或别的盘。子智能体同样遵守，派单时要写进指令。

## 目录路由

| 路径 | 什么时候读它的 AGENTS.md |
|---|---|
| `Core/AGENTS.md` | 改模块划分、模式状态机、定时器与引脚映射 |
| `Core/Src/AGENTS.md` | 改具体实现（main / track / motor / PID） |
| `Core/Inc/AGENTS.md` | 改接口、加模块、加声明 |
| `MDK-ARM/AGENTS.md` | 动 Keil 工程，或清理构建产物 |
| `private/AGENTS.md` | 查原理图、引脚与供电 |

## status/

每个目录的 `status/STATE.md` 与 `AGENTS.md` 同级，记录该目录当前状态。**重大变更后**更新对应那一份：改了运动控制行为、模式时序、模块划分、构建链或外设用法。改注释、修小 bug、调格式不用动它。格式固定为 `当前状态 / 已知问题 / 下一步 / 最近更新` 四个小标题，不新增结构。

字数与时效（写之前先数一下）：

- 每份 `STATE.md` **≤ 2500 字符**（约 40 行）；超限时压缩措辞或删除过时内容，不要靠新增段落来扩容。
- `最近更新` **最多 5 条**；更早的条目直接删除，不建归档文件、不压缩成摘要。
- 只写"现在是什么"和"还没解决什么"：不要写调试流水账、试错过程、已完成的旧计划。
