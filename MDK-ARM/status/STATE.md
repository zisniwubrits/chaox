# status — MDK-ARM

## 当前状态

Keil 工程文件保留但已不是主要构建路径：本机只装了 STM32 VS Code 扩展（CMake + Ninja + arm-gcc），没有 Keil。当前所有验证都走 CMake。

## 已知问题

- `chaox.uvprojx` 的源文件列表与 `CMakeLists.txt` 是两处真相，已经出现漂移风险（Keil 侧列了 `hc_sr04` 相关的历史残留产物）。
- `chaox/` 里的旧产物从未清理，`hc_sr04.o` 会误导"模块仍存在"的判断。

## 下一步

- 决定 Keil 工程是继续维护还是删除；若删除，同步从根 `AGENTS.md` 的路由表里去掉本目录。
- 清理一次 `chaox/`，确认不影响任何脚本。

## 最近更新

- 2026-12-09 标注"构建以 CMake 为准"，记录产物与工程的边界。