# chaox — STM32G474 循迹避障小车

STM32G474VETx（LQFP100，512K FLASH / 128K RAM），裸机 HAL。CubeMX 生成外设骨架，`Core/` 里是手写运动控制：三路灰度循迹 + HC-SR04 避障 + 跟随/掉头模式。

## 构建与验证

工具链在 STM32Cube 扩展的 bundle 里，**不在 PATH 上**，先补 PATH 再构建：

```powershell
$b = "$env:LOCALAPPDATA\stm32cube\bundles"
$env:PATH = "$b\cmake\4.0.1+st.3\bin;$b\ninja\1.12.1+st.9\bin;$b\gnu-tools-for-stm32\13.3.1+st.9\bin;$env:PATH"
cmake --preset Debug          # 首次，或改了 CMake 文件之后
cmake --build build/Debug     # 增量构建，产物 build/Debug/chaox.elf
```

改完代码就跑 `cmake --build build/Debug`，以退出码 0 且 `Linking C executable chaox.elf` 出现为完成标准；链接时会打印 RAM/FLASH 占用（当前约 1.9K / 18K）。编码相关的 GBK 注释只会产生 "invalid multibyte character" 类告警，不是失败。

烧录需要板子和 ST-Link，**由人执行**，agent 不自动烧：

```powershell
& "$b\programmer\2.21.0\bin\STM32_Programmer_CLI.exe" -c port=SWD -w build/Debug/chaox.elf -v -rst
```

VS Code 里另走扩展的流程：F5 用 `.vscode/launch.json`（`stlinkgdbtarget`）。

## 硬约束

- **CubeMX 配置先问人**：`chaox.ioc` 与 `MX_*_Init()` 里的引脚、外设、时钟参数是既定硬件事实，任何改动先问用户。
- **只改 `/* USER CODE BEGIN ... END */` 之间的内容**：`Core/Src` 的生成文件里，块外代码会在 CubeMX 重新生成时被覆盖。
- **源码是 GBK（ANSI）编码**：新增或修改 `.c` / `.h` 按 GBK 保存，中文注释才和现有文件一致；本文档等 Markdown 用 UTF-8。
- **`Drivers/` 是厂商 HAL，只读**：要改行为就在 `Core/` 上加封装。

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