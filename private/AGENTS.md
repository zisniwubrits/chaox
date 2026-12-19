# private — 硬件资料

只读的资料室，不是代码目录。里面是与板子相关的原始文档，查硬件事实时看这里。

## 现有资料

| 文件 | 内容 |
|---|---|
| `V2=底板原理图.pdf` | V2 底板原理图：供电、电机驱动、灰度传感器与超声接口的接线依据 |
| `RA6000-EVK-Designers-Guide-RA2.pdf` | Radicom RA6000-EVK Designer's Guide（RRD2Z50-210930001-A02-G1b，RA2 版）：Arduino/External Module/JTAG/FPC 引脚表、供电与烧录模式；实物为 RA3，引脚顺序需实测核对 |
| `HX6537-A-datasheet-v01.pdf` | Himax HX6537-A（WE-I Plus）数据手册 v01：400MHz ARC EM9D、2MB SRAM/Flash、GPIO/ADC 电平与封装引脚 |

## 规则

- 查引脚冲突、驱动芯片型号、供电能力、外部接口时，先看这份原理图，再相信代码里的注释。
- 不要在这里写代码、放构建产物或临时文件；代码只进 `../Core`。
- 文件名里的 `=` 在 PowerShell / shell 里可能被特殊处理，引用时整体加引号：`"private/V2=底板原理图.pdf"`。
- 新增资料按 `器件或板卡名-版本.pdf` 命名，并补到上表。
