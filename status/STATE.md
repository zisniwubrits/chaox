# status — chaox 根目录

## 当前状态

可构建：`cmake --preset Debug && cmake --build build/Debug` 通过，RAM 1.9K / 128K，FLASH 18K / 512K。仓库刚初始化，Git 历史只有初始提交。构建链已从纯 Keil 工程切到 STM32 VS Code 扩展的 CMake + Ninja + arm-gcc。

## 已知问题

- `MDK-ARM/chaox/` 里残留旧编译产物（含已删除的 `hc_sr04`），已由 `.gitignore` 忽略，不要据此判断源码存在。
- `Drivers/CMSIS/DSP`、`NN`、`RTOS` 等整包随 CubeMX 带入，占仓库体积，但暂未清理。

## 下一步

- 补提交后确认 `build/` 不入库。
- 需要时给 CMake 加 `objcopy` 后处理，生成 `.hex` / `.bin` 供离线烧录。

## 最近更新

- 2026-12-09 初始化 Git 仓库；补建 CMake 构建链（`CMakeLists.txt`、`cmake/`、`STM32G474XX_FLASH.ld`、`startup_stm32g474xx.s`、`sysmem.c`/`syscalls.c`）；建立分层 AGENTS.md 与 status 约定。