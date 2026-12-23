# MDK-ARM — Keil 工程（历史遗留，未同步）

只放 Keil 工程，不是改代码处；实际构建/验证走根 CMake（见根 `AGENTS.md`）。

| 文件 | 作用 |
|---|---|
| `chaox.uvprojx` | 工程与源文件列表；入库，改列表用 Keil GUI，不手改 XML |
| `chaox.uvoptx` | 调试器与目标选项；入库 |
| `startup_stm32g474xx.s` | Keil 语法启动文件；GCC 用仓库根同名文件，两者不可互替 |
| `stm32g474xx_flash.sct` | Keil 分散加载；CMake 用根 `STM32G474XX_FLASH.ld` |

- `chaox.uvprojx` 仍停在旧版本，缺 `i2c.c`、`usart.c`、`mission.c`、`vision_uart.c`、`mpu6050.c`、`sysmem.c`、`syscalls.c` 以及 HAL 的 i2c/uart 驱动，**本分支不能直接用 Keil 构建**；需在 Keil GUI 补齐后才谈可用，不要当可验证通道。
- 增删源文件两边都登记：根 `CMakeLists.txt`（或 `cmake/stm32cubemx/CMakeLists.txt`）与 `chaox.uvprojx`；只改一边会让另一构建系统静默缺文件。
- 仅删产物：`chaox/`、`DebugConfig/`、`RTE/`、`*.uvguix.*`、`*.lst`、`*.scvd` 等已忽略；不要删工程、启动和分散加载文件。
- 不要从产物反推源码存在；以 `Core/Src` 与 CMake 列表为准。