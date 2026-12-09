# MDK-ARM — Keil 工程与构建产物

这个目录是 Keil 工程的所在地，**不是改代码的地方**。代码在 `../Core`，构建在根目录用 CMake 完成（见根 `AGENTS.md`）。

## 文件分工

| 文件 | 作用 | 处理方式 |
|---|---|---|
| `chaox.uvprojx` | Keil 工程（源文件列表、目标配置） | 入库；不要手改 XML，改文件列表在 Keil GUI 里操作 |
| `chaox.uvoptx` | 调试器与目标选项 | 入库；同上 |
| `chaox.uvguix.admin` | 窗口布局，本机私有 | 已忽略 |
| `startup_stm32g474xx.s` | Keil/ARMCC 语法的启动文件 | 入库；GCC 用的是根目录那份，两者互不替代 |
| `stm32g474xx_flash.sct` | Keil 分散加载描述 | 入库；CMake 用根目录的 `STM32G474XX_FLASH.ld` |
| `chaox/` | 编译输出（`.o` / `.axf` / `.map` / `.hex`） | 已忽略，可整个删掉 |
| `DebugConfig/`、`RTE/` | Keil 调试与运行时环境生成物 | 已忽略 |
| `EventRecorderStub.scvd`、`*.lst` | 工具生成物 | 已忽略 |

## 规则

- 新增或删除源文件时，**两边都要登记**：根 `CMakeLists.txt`（实际用于构建和验证）与 `chaox.uvprojx`（保留可用的 Keil 工程）。只改一边会让另一个构建系统缺文件而不报错。
- 需要清场时直接删 `chaox/` 整个目录，它只是产物；不要为了"干净"去删 `*.uvprojx` / `*.sct`。
- **不要从产物反推源码存在**：`chaox/` 里有 `hc_sr04.o` / `hc_sr04.crf`，但 `hc_sr04.c` 早已删除。判断模块是否还在，看 `Core/Src` 与 `CMakeLists.txt`。