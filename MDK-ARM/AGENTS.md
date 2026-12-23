# MDK-ARM — Keil 工程

不改代码；构建验证用根 CMake。本树 `chaox.uvprojx` 与 CMake 源登记已漂移，**不是可用 Keil 工程**。

| 文件 | 作用 |
|---|---|
| `chaox.uvprojx` / `chaox.uvoptx` | 工程/调试选项；入库，Keil 工具维护，不手改 XML |
| `startup_stm32g474xx.s` | Keil/ARMCC 启动；GCC 用根的，互不替代 |
| `stm32g474xx_flash.sct` | Keil 分散加载；CMake 用根 `STM32G474XX_FLASH.ld` |
| `chaox/`、`DebugConfig/`、`RTE/`、`*.uvguix.*`、`*.lst`、`*.scvd` | 构建产物，已被 `.gitignore` 忽略 |

## 登记缺口

`chaox.uvprojx` 相对 CMake 缺：生成文件 `i2c.c`、`usart.c`；手写 `vision_uart.c`、`mpu6050.c`；newlib `sysmem.c`、`syscalls.c`；HAL 驱动 `stm32g4xx_hal_i2c.c`、`stm32g4xx_hal_i2c_ex.c`、`stm32g4xx_hal_uart.c`、`stm32g4xx_hal_uart_ex.c`。

## 规则

- 新增/删除源文件须同时登记 CMake 与 `chaox.uvprojx`，否则另一个构建缺文件。
- 清场只删 `chaox/` 等被忽略产物，别删工程文件；判断模块看 `Core/Src` 与 CMake，不从产物反推。