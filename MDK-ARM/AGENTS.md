# MDK-ARM — Keil 工程

此目录只放 Keil 工程，不是改代码处；实际构建/验证走根目录 CMake（见根 `AGENTS.md`）。

| 文件 | 作用 |
|---|---|
| `chaox.uvprojx` | 工程与源文件列表；入库，改列表用 Keil GUI，不手改 XML |
| `chaox.uvoptx` | 调试器与目标选项；入库 |
| `startup_stm32g474xx.s` | Keil 语法启动文件；GCC 用仓库根同名文件，两者不可互替 |
| `stm32g474xx_flash.sct` | Keil 分散加载；CMake 用根 `STM32G474XX_FLASH.ld` |

- 增删源文件两边都登记：根 `CMakeLists.txt`（或 `cmake/stm32cubemx/CMakeLists.txt`）与 `chaox.uvprojx`；只改一边会让另一构建系统静默缺文件。当前是否同步见 `status/STATE.md`。
- 仅删产物：`chaox/`、`DebugConfig/`、`RTE/`、`*.uvguix.*`、`*.lst`、`*.scvd` 等已忽略；不要删工程、启动和分散加载文件。
- 不要从产物反推源码存在（曾残留 `hc_sr04.o` 而源文件已删）；以 `Core/Src` 与 CMake 列表为准。
