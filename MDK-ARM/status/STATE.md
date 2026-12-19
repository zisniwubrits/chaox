# status — MDK-ARM

## 当前状态

- Keil 工程文件保留但已不是主要构建路径：本机仅使用 CMake + Ninja + arm-gcc，当前所有构建验证均走 CMake。
- `chaox.uvprojx` 尚未同步 CMake 侧新增的 `usart.c`、`i2c.c`、`vision_uart.c`、`mpu6050.c`。

## 已知问题

- `chaox.uvprojx` 的源文件列表与 `CMakeLists.txt` 已产生漂移：既缺少新增的 `usart.c`、`i2c.c`、`vision_uart.c`、`mpu6050.c`，又残留历史 `hc_sr04` 相关旧产物。
- `chaox/` 里的旧产物从未清理，`hc_sr04.o` 易误导"模块仍存在"的判断。

## 下一步

- 决定 Keil 工程是继续维护还是删除；若保留则补齐 `usart.c` / `i2c.c` / `vision_uart.c` / `mpu6050.c`，若删除则同步从根 `AGENTS.md` 路由表移除本目录。
- 清理一次 `chaox/`，确认不影响任何脚本。

## 最近更新

- 2026-12-20 标注 Keil `.uvprojx` 尚未同步 CMake 新增的 `usart.c`、`i2c.c`、`vision_uart.c`、`mpu6050.c`。
- 2026-12-09 标注"构建以 CMake 为准"，记录产物与工程的边界。
