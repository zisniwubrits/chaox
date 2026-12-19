# status — MDK-ARM

## 当前状态

- Keil 工程文件保留但已不是主要构建路径：本机无 Keil，当前所有构建与验证均走 CMake（GCC 14.2.1）。

## 已知问题

- `chaox.uvprojx` 尚未同步 CMake 侧新增的 `usart.c`、`i2c.c`、`vision_uart.c`、`mpu6050.c`、`mission.c`，直接用 Keil 编译会缺文件。
- `chaox.uvprojx` 与 `CMakeLists.txt` 存在漂移，且 `chaox/` 目录仍残留 `hc_sr04.o` 等旧产物，易造成误导。

## 下一步

- 决定 Keil 工程是继续维护还是删除；若维护则同步补齐上述 5 个 `.c` 文件及头文件路径，若删除则同步从根 `AGENTS.md` 路由表移除本目录。
- 清理一次 `chaox/` 旧产物，确认不影响任何脚本。

## 最近更新

- 2026-12-19 注明 `chaox.uvprojx` 尚未同步 CMake 新增的 `usart.c`、`i2c.c`、`vision_uart.c`、`mpu6050.c`、`mission.c`。
- 2026-12-09 标注"构建以 CMake 为准"，记录产物与工程的边界。
