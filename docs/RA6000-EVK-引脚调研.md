# RA6000-EVK（Radicom / Bluepacket）引脚与接口调研

> 调研对象：用户照片中的“视觉模块”实物。目标：搞清怎样供电、怎样与 STM32G474 小车连接、哪些排针可用、各脚电平/复用、摄像头 FPC 能否单独引线。
> 调研日期：2026-12-20。仅资料调研：未改代码、未烧录、未操作桌面。
>
> **证据等级标记**：
> - **【官方】**：Radicom《RA6000 Designer's Guide》（RRD2Z50-210930001-A02-G1b）与 Bluepacket/Radicom 产品页、彩页。
> - **【官方芯片】**：Himax HX6537-A 数据手册、Himax WE-I Plus EVB 资料（针对芯片/同芯片开发板，不等同于 RA6000 载板）。
> - **【第三方】**：公开的参赛/开源项目，只作旁证，不是一手引脚表。
> - **【照片/推断】**：从用户照片或间接证据推断，**待万用表实测**。

---

## 0. 结论摘要

1. **板卡身份**：实物是 Radicom / Bluepacket **RA6000-EVK**，由 **RA6000MB 载板 + RA6000C-M 摄像/计算模块 + RBW6100-RA（RTL8711AM WiFi + RBB762C/RB8762CMF-a BLE）** 组成【官方】。实物主板丝印 “ARC EM9D IoT DK”、贴纸 “1288-00 / RA3 147A / ARC EM9D-MB”，射频子板丝印 “Radicom RA6000MR RA3 / RBW6100-RA RA2 / 1700-0012-91”【照片】。它和 Synopsys 学术计划里的 **ARC EM9D AIoT DK** 是同一套硬件平台（规格一致），**不是**旧版 “ARC IoT Development Kit (IoTDK)”【推断，见 §1.3】。
2. **不能直接把摄像头当 STM32 的 DVP 摄像头用**：摄像头（按公开固件推断为 HM0360-M，VGA 黑白）的 DVP/I2C 只接到模块上的 HX6537-A，40pin FFC 是模块与载板之间的板间口（SPI/I2C/UART/GPIO/电源），**不是摄像头数据口**；STM32G474 也没有 DCMI 并口摄像头外设。要把它用于小车，只能让 HX6537-A 跑视觉固件，再通过 UART 把“结果/坐标”发给 STM32；原厂指南只有示例程序（GPIO/ADC/UART 回显、WiFi 透传、摄像头采集演示等），**没有现成的“给 STM32 的视觉协议”**。
3. **与 STM32 最现实的接口**：RA6000 用独立 5V 供电（与 STM32 共地），STM32 的 USART（3.3V TTL）接 **Arduino socket 的 UART：J37 最上面两脚 “Arduino UART RX / Arduino UART TX”**（官方接的是板载 SC16IS752 的 UART A，不是 HX6537 原生 UART1）。需要自己在 HX6537 固件里读写 SC16IS752、定义协议；原厂 `Lab1_ArduinoUART` 只是回显示例【官方 p46-47】。
4. **供电要点**：整板 **VDD +5.0V**【官方 p3】。指南（RA2 版）说板上两个 mini-USB：一个接 USB HUB，一个作外部供电输入；3.3V/5V 均由 USB 供电。**DC 圆孔是 7V 输出（给 Arduino Vin 供电），不是电源输入**；**Arduino Vin / 5V / 3.3V 都不应拿来给 RA6000 主板供电**。实测板上有 `POWER SWITCH` 拨动开关和 `BAT+/BAT-` 焊盘；RA3 实物右侧是两个 USB-A 母座 + DC 圆孔，哪一个对应“外部供电输入”需补拍/实测确认。
5. **不要做的事**：
   - 不要把旧 Synopsys “ARC IoT Development Kit” 的 Arduino / Pmod / mikroBUS / **2×18 扩展排针** 引脚表套到这块板上（两者芯片、时钟、外设、连接器完全不同）。
   - 不要把 **PGPIO9 / PGPIO12** 当复位：官方指南明确它们是 **SPI 片选译码（74HCT139 的 1A0/1A1）**；真正同时复位 SC16IS752/SC16IS750 的是 **PGPIO8 拉低**。
   - 不要把 5V 直接灌进 Arduino socket 的 3.3V/5V 脚、也不要往 DC 座加 12V/5V。
6. **最大缺口**：RA6000MB / RA6000C-M 的 **官方原理图未公开**；指南是 **RA2 版（2021）**，实物是 **RA3 版**，排母的**物理 pin1、逐针编号**无法从现有照片确认；下文所有排母表格的“顺序”是官方 Figure 7 的排列顺序，不是实物丝印编号。

---

## 1. 板卡身份与组成

### 1.1 官方确认的组成

| 型号 | 说明 | 出处 |
|---|---|---|
| **RA6000MB** | 载板（MB board），带 DIP 通孔座，插摄像头模块与射频模块；提供 Arduino socket、External Module socket、USB、RJ45、JTAG、电源等 | 【官方】Designer's Guide p2、p5-6；Bluepacket 产品页 |
| **RA6000C-M** | 摄像/计算模块板（Camera module board），通过 40pin FFC 与 RA6000MB 相连；模块主控为 HX6537-A，摄像头大概率 HM0360 | 【官方】指南 p2、p14；HX6537/HM0360 为【第三方】SDK +【照片】推断，非官方明文 |
| **RBW6100-RA** | BT 5.1 + WiFi 模块：RTL8711AM（WiFi，屏蔽罩标 “Radicom RW8711AM RA1”，FCC ID TX2-RTL8711AM）+ RBB762C（BLE，标签 “Model:RBB762C”，FCC ID K7T-RBB762C） | 【官方】指南 p29；【照片】 |

> 产品页 https://www.bluepacket.net/en/product/detail17 写明 RA6000-EVK = RA6000MB + RA6000C-M + RBW6100-RA；彩页/指南还列出 RA6001-EVK（RW8300M-a + RB8762C-RA）与 RA6002-EVK（RW8300M-a-B3），三者共用 RA6000MB + RA6000C-M。因此主板上会同时出现 RW8300/RB8762 的焊盘与走线，以及外部模块座 J1。
>
> 实物照片：![RA6000-EVK 实物](RA6000-EVK-assets/radicom-ra6000-evb-photo.png)

**实物与指南版本差异**：指南封面日期 2021-10-15（文件名带 E20220106），里面的板子照片和 Figure 11 丝印是 **RA6000MB RA2**；用户实物是 **RA3**（贴纸 RA3 147A，射频子板 RA6000MR RA3 / RBW6100-RA RA2）。引脚表大概率兼容，但**改版是否动过连接器必须实测**。

### 1.2 系统架构（官方框图）

![官方系统框图（Bluepacket 产品页）](RA6000-EVK-assets/system-block-diagram.png)

官方 Designer's Guide 的 Figure 1（p10）与上图的对应关系：

- **RA6000C-M 是主控枢纽**：HX6537-A（ARC EM9D @400MHz，2MB SRAM，内置 Flash）+ 摄像头 + 自己的 Flash。
- **SPI Master 总线**（片选由 74HCT139 译码）挂三路：
  - CS0：FT4222H（USB↔SPI/I2C 桥，给 PC 烧录/调相机用）
  - CS1：**SC16IS752** 双 UART 桥（UART A → Arduino socket；UART B → WiFi 模块 RBW6100-RA / RW8300M-a）
  - CS2：Arduino socket 的 SPI（对 Arduino 子板而言是“SPI slave”）
- **I2C Master 0**（HX6537 原生 I2C0）挂：OPT3001（0x44，光传感）、GMA303KU（0x19，加速度计）、PCA9672（0x20，I2C 转 8 位 GPIO → Arduino GPIO）、**SC16IS750**（UART+GPIO，给蓝牙模块/外部模块 J1 用）、MCP3021（0x4F，I2C ADC → Arduino ADC）、蓝牙模块（0x50）。
- **I2C Master 1** 只接 Arduino socket（J35 的 SCL/SDA、J10 的 SDA/SCL）。
- **FT4222H** 接 RA6000C-M 的 SPI（主/从可选）与 I2C 从，并通过 USB HUB 到 PC。
- **USB HUB** 下面：FT4222H、FT232R（→ RA6000C-M UART1）、CP2102（→ RA6000C-M UART0）；PC 上会枚举出 2 个 COM 口 + FT4222 的 A/B 两个接口【官方 p13，Figure 4】。

> **重要含义**：Arduino 座的 GPIO、ADC、UART、WiFi 都不是 HX6537 的裸引脚直出，而是经由 **SC16IS752 / PCA9672 / SC16IS750 / MCP3021** 这些桥片扩展出来的。STM32 若把它们当“普通 GPIO/UART”用，必须先让 HX6537 固件去配置/读写这些桥片。

### 1.3 与 Synopsys 旧 ARC IoTDK、新 ARC EM9D AIoT DK 的区别（必须看）

| | 旧 **ARC IoT Development Kit (IoTDK)** | 本板 **RA6000-EVK / ARC EM9D AIoT DK** |
|---|---|---|
| 主芯片 | ARC IoT SoC（EM9D Data Fusion Subsystem，144MHz，256KB eFlash，2MB SPI Flash…） | **Himax HX6537-A**（ARC EM9D DSP @400MHz，2MB SRAM，2MB Flash） |
| 摄像头 | 无（板载 9 轴传感器、蓝牙、音频等） | **大概率 HM0360-M VGA 黑白**（经 RA6000C-M） |
| 扩展接口 | Arduino UNO R3、2×Pmod、mikroBUS、**2×18 扩展排针**、microSD、USB OTG | 仅 Arduino socket、External Module socket J1（2×7）、JTAG J9、DEBUS UART J18；**没有 2×18 排针** |
| 官方引脚表 | Synopsys《ARC IoT Development Kit User Guide》（2018，本地 `ARC_IoTDK_User_Guide.pdf`） | Radicom《RA6000 Designer's Guide》（本文主依据） |
| 引脚电平 | 5V 模拟量程、3.3V IOREF（旧板） | Arduino ADC 量程 0–3.3V；HX6537 PIF IO 1.8–3.3V |

**两条板子的丝印都含 “ARC EM9D … DK”，但绝对不能混用引脚表。** 旧 IoTDK 的 User Guide 第 30–35 页（Pmod B/C、mikroBUS、Arduino、2×18）与 RA6000 无关；RA6000 的 2×18 也不存在。本文所引“2×18”只是提醒用户：照片里那条长排母需要重新核对（见 §7）。

---

## 2. 接口与引脚表（【官方】RA6000 Designer's Guide，RA2 版）

> **读表说明（重要）**：官方 Figure 7（p17）是示意图，J37/J35/J10/J36 四组排母**没有标数字 pin 号**，只给出“从上到下”的信号顺序。下表的“序 1..n”= Figure 7 中自上而下的第 n 个位置，**不是** PCB 丝印的 pin1。实物 pin1 请按 §7 的方法用万用表/背面丝印确认。
>
> ![官方 Arduino socket 引脚图（指南 p17；PDF 第20页）](RA6000-EVK-assets/arduino-socket-pin-def.png)

### 2.1 Arduino socket（J37 / J35 / J10 / J36）

官方 Figure 34 的 Arduino UART 接法（USB-UART 的 TX 接 J37 序1，RX 接序2）：

![官方 Arduino UART 测试接线（指南 p46；PDF 第49页）](RA6000-EVK-assets/arduino-uart-test-wiring.png)

官方原文：“RA6000 series EVK provides similar Arduino socket for some external I/O card or module…”；“RA6000MB provides a DC jack for Arduino Vin (7V). This pin is an output pin to provide I/O card power (7V). Arduino Vin don't provide power (3.3V and 5V) to RA6000MB. The power (3.3V and 5V) of RA6000MB is from mini USB.”

**J37（1×8，数字口一侧；Figure 7 自上而下）**

| 序 | 信号（官方原词） | 说明 |
|---:|---|---|
| 1 | Arduino UART RX | SC16IS752 UART A 的 RX 输入；外部主机的 TX 接此脚（官方 Figure 34 的接法） |
| 2 | Arduino UART TX | SC16IS752 UART A 的 TX 输出；外部主机的 RX 接此脚 |
| 3 | 752 GPIO 1 | SC16IS752 的 GPIO1 |
| 4 | 9672 GPIO 5 | PCA9672 的 GPIO5（I2C 扩展） |
| 5 | 752 GPIO 0 | SC16IS752 的 GPIO0 |
| 6 | 9672 GPIO 4 | PCA9672 GPIO4 |
| 7 | 9672 GPIO 3 | PCA9672 GPIO3 |
| 8 | 9672 GPIO 2 | PCA9672 GPIO2 |

**J35（1×6，模拟口一侧；Figure 7 自上而下）**

| 序 | 信号（官方原词） | 说明 |
|---:|---|---|
| 1 | RA6000C-M I2C Master 1 SCL | HX6537 原生 I2C1 |
| 2 | RA6000C-M I2C Master 1 SDA | HX6537 原生 I2C1 |
| 3 | 752 GPIO 7 | SC16IS752 GPIO7 |
| 4 | 752 GPIO 6 | SC16IS752 GPIO6 |
| 5 | 752 GPIO 5 | SC16IS752 GPIO5 |
| 6 | 3021 ADC AIN0 | MCP3021 的唯一 ADC 通道，**0–3.3V、官方称 12 bit** |

**J10（1×10，数字口另一侧；Figure 7 自上而下）**

| 序 | 信号（官方原词） | 说明 |
|---:|---|---|
| 1 | 9672 GPIO 1 | PCA9672 GPIO1 |
| 2 | 9672 GPIO 0 | PCA9672 GPIO0 |
| 3 | RA6000C-M SPI Master CS2 | HX6537 SPI Master 的片选 2（对 Arduino 子板做 SPI slave） |
| 4 | RA6000C-M SPI Master MOSI | 同上 |
| 5 | RA6000C-M SPI Master MISO | 同上 |
| 6 | RA6000C-M SPI Master SCK | 同上 |
| 7 | GND | |
| 8 | NC | 原 Arduino UNO 的 AREF 位置，此处 NC |
| 9 | RA6000C-M I2C Master 1 SDA | 与 J35 的 SDA 同一总线 |
| 10 | RA6000C-M I2C Master 1 SCL | 与 J35 的 SCL 同一总线 |

**J36（1×8，电源口一侧；Figure 7 自上而下）**

| 序 | 信号（官方原词） | 说明 |
|---:|---|---|
| 1 | Arduino Vin | **7V 输出**（来自 DC 座，给 I/O 子板供电）；**不是输入** |
| 2 | GND | |
| 3 | GND | |
| 4 | 5V | 板载 5V 电源轨输出（由 USB 供电产生），不是给 RA6000 的输入 |
| 5 | 3.3V | 板载 3.3V 电源轨输出 |
| 6 | 752 GPIO 2 | **同时还是 PCA9672 的 RESET（低有效）**；不要随意拉低，否则 PCA9672 的 Arduino GPIO 会复位 |
| 7 | NC | |
| 8 | NC | |

**Arduino 座的关键注意**
- 官方称该座是“similar Arduino socket”，**不是**完整 UNO R3（没有 IOREF、RESET，J36 只有 8 针，J10 第 8 针 AREF 为 NC）。
- 所有数字 GPIO 都经 **SC16IS752（SPI）** 或 **PCA9672（I2C）** 扩展，**不是 HX6537 的原生 PGPIO**；ADC 是 I2C 的 MCP3021，**不是 HX6537 内部 ADC**。
- Arduino 的 I2C 是 **HX6537 的 I2C Master 1**，只接 Arduino 座；I2C Master 0 上才是 OPT3001/PCA9672/MCP3021/SC16IS750/蓝牙。
- Arduino 的 SPI（J10 第 3–6 序）是 **HX6537 做 SPI Master**、对端做 SPI Slave；不能反过来说“Arduino 座的 SPI 是 STM32 做主机”。
- **电压**：HX6537-A 的 PIF_IOVDD 推荐 1.7–3.3V（典型 3.3V），绝对最大 3.96V；VIH=0.7×IOVDD、VIL=0.3×IOVDD，输出 VOH≈0.8×IOVDD（IOH=-2mA）、VOL≈0.3×IOVDD【芯片手册 p19-20】。**没有 5V 容忍说明**。RA6000 指南未逐脚说明 I/O 电压，按 3.3V 处理并先实测更稳。
- 指南示例 `Lab1_ArduinoADC`（p45）用 0–3.3V 电源接 J35 第 6 序（AIN0）与 J36 的 GND；`Lab1_ArduinoUART`（p46-47）用 USB-UART 口接 Arduino UART 做回显。**这些是示例，不是可直接给 STM32 用的成品协议。**

### 2.2 External Module socket J1（2×7，共 14 针）

官方图：Figure 12/13（p21）；下表为 Table 9 原文。**J1 是 2×7，不是 2×5**（实物照片中也是 14 孔）。

![官方 J1 引脚图（指南 p21；PDF 第24页）](RA6000-EVK-assets/external-module-j1-pin-def.png)

| Pin | 信号 | Pin | 信号 |
|---:|---|---:|---|
| 1 | 750 UART CTS | 8 | 3.3V |
| 2 | 750 UART TX | 9 | 750 GPIO2 |
| 3 | 750 UART RX | 10 | GND |
| 4 | 750 UART RTS | 11 | GND |
| 5 | I2C M0 SDA | 12 | I2C M0 SCL |
| 6 | NC | 13 | NC |
| 7 | 750 GPIO7 | 14 | 750 GPIO6 |

- **Pin1 方位**：Figure 13 把 J1 画成上排 1→7（左→右）、下排 8→14（左→右），并标了一个圆点/方向缺口；实物上请用丝印/缺口对准。官方说明该座“supports GPIO, UART and I2C”，用于插 **RB8762C-RA BLE 模块**或兼容该脚序的外部模块。
- “750” = SC16IS750（I2C 地址 0x90，8 位写地址；7 位地址 0x48）的 UART/GPIO；它的 UART 同时用于板载蓝牙模块，插外部模块前需确认不冲突。
- J1 的 **I2C M0** 是 HX6537 的 I2C0（不是 Arduino 座的 I2C1），与板上 OPT3001/PCA9672/MCP3021 等同一总线。
- J1 **不是**给 STM32 直接用的“HX6537 原生串口”；它的 UART 属于 SC16IS750，由 HX6537 通过 I2C 控制。

### 2.3 40-pin FFC（RA6000C-M ↔ RA6000MB）

官方 Table 4（p14）；这张表是“摄像头模块能单独引线吗”的关键：它全是 **HX6537 的电源 + 数字接口**，没有摄像头 DVP 并行数据。

![官方 40pin FFC 引脚表（指南 p14；PDF 第17页）](RA6000-EVK-assets/ffc-40pin.png)

| Pin | 信号 | Pin | 信号 |
|---:|---|---:|---|
| 1 | 3.3V | 21 | I2C_MASTER_1_SCL |
| 2 | PGPIO6 | 22 | I2C_MASTER_1_SDA |
| 3 | PSPI_SLV_SCLK | 23 | NC |
| 4 | PSPI_SLV_CS | 24 | I2C_MASTER_0_SCL |
| 5 | PSPI_SLV_SDI (MOSI) | 25 | I2C_MASTER_0_SDA |
| 6 | PSPI_SLV_SDO (MISO) | 26 | TESTMODE |
| 7 | SPI_MASTER_CS0 | 27 | NC |
| 8 | SPI_MASTER_SDIO0 (MOSI) | 28 | NC |
| 9 | SPI_MASTER_SDIO1 (MISO) | 29 | NC |
| 10 | SPI_MASTER_SCK | 30 | NC |
| 11 | I2C_SLV_SDA | 31 | NC |
| 12 | I2C_SLV_SCL | 32 | NC |
| 13 | PGPIO4 | 33 | PGPIO14 |
| 14 | PGPIO5 | 34 | BOOT_OPT0 |
| 15 | GND | 35 | PGPIO8 |
| 16 | UART1 TX | 36 | PGPIO9 |
| 17 | UART1 RX | 37 | PGPIO12 |
| 18 | GND | 38 | PGPIO13 |
| 19 | UART0 TX | 39 | BOOT_OPT1 |
| 20 | UART0 RX | 40 | BOOT_OPT2 |

- 指南原文：pin 3–6 是 SPI slave；pin 7–10 是 SPI master；pin 26、34、39、40 是 boot option 引脚。
- **Pin1 识别**：pin 1 = 3.3V，pin 15/18 = GND，pin 16/17 = UART1，pin 19/20 = UART0（见上表）。RA6000MB 的 FPC 座旁有三角形/缺口标记，但照片看不清；**断电时用万用表量 pin1 对 3.3V 电源轨、pin15/18 对 GND 即可唯一定向**。
- 这 40 根里**没有** HM0360 的 D0–D7、PCLK、MCLK、VSYNC、HSYNC、SDA/SCL；摄像头数据只在 RA6000C-M 内部连接 HX6537。**不能通过这 40pin 把摄像头直接引到 STM32。**

### 2.4 JTAG J9（2×7，14 针）与 J19

官方 Figure 111（p84）只定义了 4 根；其余 10 针在公开指南里**未给出**（缺口）：

| Pin | 信号 | 说明 |
|---:|---|---|
| 1 | 3.3V ↔ VDD | 目标板参考电压 |
| 2 | RX ↔ TMS | 指南原文写法；实际为 JTAG TMS |
| 3 | TX ↔ TCK | 指南原文写法；实际为 JTAG TCK |
| 4 | GND ↔ GND | |
| 5–14 | **未查到** | 不要猜 TDI/TDO/RESET；需原理图或示波器/万用表确认 |

- 指南的 JTAG 示例用 Digilent **HS2** 接 J9；要求 **J19 短接**、J20/J22 开路、RA6000C-M 的 SW1 全 off、Normal 模式；软件用 MetaWare + Digilent Adept【官方 p83-87】。
- 实物照片里的 JTAG 针座也是 2×7（14 针，带防呆框）【照片】。
- J19 是“For JTAG”的单排跳线座（实物见 Figure 112/113），不是引脚排。

### 2.5 Debug UART J18（1×3）

官方 Figure 19/20（p25-27）：J18 从上到下为 **TXD0、RXD0、GND**，接 USB-UART 转换器时 TXD0→转换器 RX、RXD0→转换器 TX、GND→GND。**115200 8N1**。同一 UART0 也接 CP2102 到 USB HUB；插着 USB 时不要再把另一个主机并到 J18 上，避免两个 TX 打架。

### 2.6 跳线与启动/烧录模式

官方 Table 8（p20）：

| 跳线 | 功能（官方原文） |
|---|---|
| J68 | Backup solution（备用） |
| J67 | Backup solution（备用）；实物旁印 RX/TX，勿当普通串口用 |
| J19 | For JTAG（JTAG 时短接） |
| J11 | SPI connection for upgrading firmware（升级固件时短接） |
| J7 | For connecting to FT4222H SPI master |
| J2 | For connecting to FT4222H SPI slave |
| J20 | For enabling upgrade mode（升级模式） |
| J22 | For enabling repair mode（修复模式） |

启动模式（官方 Table 10/11，p22-24）：

| 模式 | RA6000C-M 上 SW1（6 位拨码） | 主板跳线 |
|---|---|---|
| Normal | 全部 off | J20 开路、J22 开路 |
| Upgrade | 全部 off | **J20 短接、J22 开路**；FT4222 烧录时还要 **J11 短接** |
| Repair | 全部 off | **J22 短接、J20 开路** |

- **烧录主 CPU（FT4222H 方式）**：SW1 全 off → J20 短接 → J11 短接 → USB（USB HUB 口）接 PC → 装 FT4222H 驱动 → 运行 `HMX_FT4222H_GUI` → Read ID 应为 `ef/60/15` → Chip Erase → 选 `output.img` 编程【官方 p72-77】。
- **OTA 方式**：Normal 模式（J20/J22 都开路），通过 USB 的 debug UART 用 `ota.exe` 升级【官方 p66-71】。
- **Repair 模式**：J22 短接，`ota.exe` 经 I2C 灌 2nd bootloader【官方 p78-82】；示例路径写的是 `HX6539-A04TLDG-1111K_LQFP128_Debug` 的 bootloader，说明这代模块用 LQFP-128 封装（旁证）。
- **第三方项目 ARC-AIOT 的操作**是“短接 J11 和 J20 烧录，烧完拔掉，按 Reset”，与官方 Upgrade 流程一致；他们把 J11 称作 Recovery 是口误/简称，**官方 J11 是“SPI 升级连接”，真正的 Repair 是 J22**。本文以官方 Table 8 为准。

### 2.7 LED（官方 Table 7，p19）——上电自检可看

| LED | 颜色 | 含义 |
|---|---|---|
| D9 | 绿 | 5V 电源 |
| D8 | 绿 | 3.3V 电源 |
| D7 | 红 | CP2102 suspend |
| D10 / D15 | 蓝 / 红 | 电池待机 / 充电 |
| D1（R_LED） | 红 | PGPIO8 状态 |
| D2（B_LED） | 蓝 | PGPIO9 状态 |
| D3（G_LED） | 绿 | PGPIO12 状态（这些 LED 与 SPI 片选复用，见官方 Table 5） |
| D13 / D14 | 绿 | FT232R UART RX / TX |

> 上电后至少 D9（5V）、D8（3.3V）应亮；它们是最直观的供电自检。

---

## 3. 摄像头模块 RA6000C-M 深入

### 3.1 硬件

- **主控**：Himax **HX6537-A**（WE-I Plus）：ARC EM9D DSP @400MHz，含 FPU；2MB SRAM；2MB Flash（SIP）【官方芯片 p1-2；第三方 SDK 使用 HX6537】。
- **封装**：HX6537-A 数据手册给出 WLCSP-38 / QFN-72 / LQFP-128。**QFN-72 没有 PGPIO12/13/14、UART0、SPI slave**；官方 RA6000 的 FFC/GPIO 表却大量使用这些信号，因此 RA6000C-M 很可能是 **LQFP-128**（推断；与实物照片的四边引脚 QFP 外形、第三方 128pin 库、指南 repair 路径中的 LQFP128 一致；最终以芯片丝印为准）。
- **摄像头**：大概率 Himax **HM0360-M（VGA 黑白，始终在线超低功耗）**【推断】：官方指南只写 “Camera module”，没写型号；第三方 SDK 配置宏 `CIS_HM0360_M_REVB_EXTLDO_MCLK24M`、摄像头驱动 `synopsys_sdk_camera_drv.c` 都针对 HM0360，Himax WE-I Plus EVB 也标配 HM0360。**不能排除 RA3 版换 sensor，补拍镜头正面可确认**。
- **摄像头接口**：HM0360 是 DVP 并口 + I2C（HX6537 的 SEN_D0–D7、PCLK、MCLK、VSYNC/HSYNC/LVALID、SI2C 等）【HX6537 手册 p11-12 引脚表】。这些信号**只在模块内部**。
- **模块上的摄像头 FPC 座**：实物照片顶部可见一个细间距 FPC 座（旁边有 “J5”/“40 5…” 类丝印），但官方指南没有给出它的型号与 pinout。**未查到**；不要按普通 24pin 摄像头 FPC 猜。

### 3.2 “摄像头 FPC 能不能单独引线？”

| 你想做的 | 结论 | 原因 |
|---|---|---|
| 把 40pin FFC 接到 STM32 的 DCMI/并口，直接收图像 | **不行** | 40pin FFC 上只有 HX6537 的 SPI/I2C/UART/GPIO/电源，没有 SEN_D0–D7/PCLK/VSYNC 等摄像头并口；而且 STM32G474 没有 DCMI |
| 把 HM0360 小 FPC 从模块上拔下，直接接 STM32 | **不建议/基本不可行** | HM0360 是 DVP 传感器，需要 MCLK、I2C、8 位并口 + 同步；G474 无 DCMI，GPIO 模拟并口抓 VGA 帧不现实；且传感器 FPC 座 pinout 未公开 |
| 让 RA6000 跑视觉，把结果发给 STM32 | **可行（推荐）** | HX6537 自己采图并做 TinyML/传统算法，通过 Arduino socket UART（J37 顶两针）把“目标坐标/状态”发给 STM32；需自行修改 HX6537 固件 |
| 用 USB 把 RA6000 当 UVC 摄像头接主机 | **未确认/不推荐** | 官方 USB 枚举为 FT4222H + 2 个 COM 口（CP2102/FT232R），不是 UVC；取图要走 FT4222H 的 SPI 接口和厂商 GUI/驱动。STM32G474 也不是 USB Host |

### 3.3 HX6537-A 芯片级要点（与扩展口相关）

| 项目 | 参数 | 出处 |
|---|---|---|
| 内核/主频 | ARC EM9D DSP + FPU，400MHz | HX6537-A DS |
| 片内 SRAM / Flash | 2MB / 2MB | HX6537-A DS |
| PIF IO 电源（GPIO、SPI、I2C、UART、I2S 等） | 1.7–3.5V（典型 1.8V 或 3.3V）；绝对最大 3.96V | DS p19 |
| SIF IO 电源（传感器接口） | 1.7–1.9V（典型 1.8V） | DS p19 |
| GPIO 输入/输出电平 | VIH ≥ 0.7×IOVDD；VIL ≤ 0.3×IOVDD；VOH ≈ 0.8×IOVDD @ -2mA；VOL ≈ 0.3×IOVDD @ 2mA | DS p20 |
| 内部 ADC | 12-bit，1MSPS，VREF+ ≈ 0.95–1.05V，模拟输入 **0–1V** | DS p26 |
| 外部 ADC（Arduino 座） | MCP3021，AIN0 量程 **0–3.3V**，官方称 12 bit（MCP3021 器件本身为 10-bit，实测为准） | 指南 p45 |
| 启动 | BOOT_OPT0/1/2（+ LQFP 的 BOOT_OPT3）；SW1 拨码或 J20/J22 | 指南 p22-24 |
| 烧录/调试 | FT4222H SPI（Upgrade）、CP2102/FT232R UART、HS2 JTAG（J9）、OTA、I2C Repair | 指南 p66-87 |

> 注意：HX6537 内部 ADC 量程 0–1V，**不要**把它和 Arduino 座的 0–3.3V ADC 搞混；Arduino 座用的不是内部 ADC。

---

## 4. 无线模块 RBW6100-RA（WiFi + BLE）

### 4.1 组成与连接

- **RTL8711AM**（WiFi 802.11b/g/n，屏蔽罩 “Radicom RW8711AM RA1”，FCC ID TX2-RTL8711AM）：UART AT 指令；可作 AP 或 STA；开 TCP Server/Client；支持透传；默认 UART **115200 8N1**（ATSU 可改 2400–921600）【官方指南 p29-35】。
- **RBB762C / RB8762CMF-a**（BLE 5.1，标签 Model:RBB762C，FCC ID K7T-RBB762C）：UART AT 指令；主/从；默认 data passthrough【官方 p29；照片】。
- 两个模块各有复位按键（实物：WIFI_RST / BT_RST）【官方 Figure 28；照片】。

**RA6000 内部连接（官方 Table 1、Figure 2/3、Table 6）**：

| 模块/功能 | 接到哪里 | 备注 |
|---|---|---|
| WiFi（RBW6100-RA 的 RTL8711AM） | **SC16IS752 UART B**（HX6537 SPI CS1） | 官方 Figure 3 画的是 UART B → RBW6100-RA（WiFi） |
| 板载蓝牙（RBW6100-RA 的 RBB762C） | **SC16IS750 UART**（HX6537 I2C0，0x90） | 官方 Table 1 “SC16IS750 … For Bluetooth module” |
| WiFi 复位 | **SC16IS750 GPIO5**（低有效）；另有 WIFI_RST 按键 | Table 6；不建议 STM32 直接拉 |
| WiFi 模块 GPIOC4/C5 | SC16IS750 GPIO3 / GPIO4 | Table 6 |
| BLE 复位 | **SC16IS750 GPIO2**（低有效）；另有 BT_RST 按键 | Table 6 |
| 外部模块 J1 | SC16IS750 UART（CTS/TX/RX/RTS）+ GPIO2/6/7 + I2C M0 | Table 9 |

- 结论：**WiFi/BLE 的 UART 全在 HX6537 后面，不是 STM32 能直接插的串口**。想用这块 WiFi，需在 HX6537 固件里通过 SC16IS752/750 发 AT 指令（官方示例 `Lab2_WiFi_TCP_S_Passthrough` 等）。J1 上的 UART 属于 SC16IS750，是给外部 BLE 模块的，也不等于“HX6537 的调试串口”。

### 4.2 对 STM32 的意义

- 如果小车上已有自己的 WiFi/蓝牙方案（或只想用 UART 拿结果），**不要动 RA6000 的射频部分**，把它当“AI 传感器”即可。
- 如果想让 RA6000 把图像/结果透传给手机或电脑：HX6537 的示例可让 RTL8711AM 开 AP（默认 SSID `8711_test` / 密码 `12345678`）或 STA、开 TCP Server/Client、透传；但 STM32 并不直接参与，除非再加一路串口协议。

---

## 5. 电源、启动、烧录与调试汇总

### 5.1 供电

| 项目 | 官方说法 |
|---|---|
| 输入电压 | **VDD +5.0V**（指南 p3 Specifications） |
| 供电入口（RA2 版） | 两个 mini-USB：一个接 USB HUB，一个 **external power input**；板上 3.3V（和 5V）由 USB 提供（p13、p17） |
| DC 圆孔 | 7V 输出给 Arduino Vin（给 I/O 子卡供电），**不是给 RA6000MB 的输入**（p17） |
| Arduino 5V / 3.3V 脚 | 板子的电源轨输出，**不能**反过来给 RA6000MB 供电（p17 原文） |
| 功耗（5V 侧，指南 p4） | 整板无模块：上电 150/180/210 mA；RTL8711AM：上电 135/140/145 mA、Active 180/200/220 mA；RB8762CMF-a：上电 3/4/5 mA、Active 15/25/30 mA（Min/Typ/Max） |
| 电池相关 | 有 BAT+/BAT- 焊盘、充电/待机 LED（D10/D15）；充电管理与电流上限未在指南给出（未查到） |

**小车供电建议**：单独用一颗 **5V / ≥1A** 的降压（或 5V UBEC）给 RA6000，**与 STM32 共地**。典型总电流约 0.2–0.45A；不要从 3.3V 或 STM32 的 5V 小电流脚直接取电；不要给 DC 座加 12V。RA3 实物上哪个 USB 口是“外部供电输入”、POWER SWITCH 是否必须拨到 ON，需要补拍/实测确认（§7）。

### 5.2 启动/烧录/调试速查

| 目的 | 模式/跳线 | 接口与工具 |
|---|---|---|
| 正常运行 | SW1 全 off；J20、J22 开路 | 5V 上电；J18/CP2102 可看 UART0 日志（115200 8N1） |
| 升级固件（FT4222） | SW1 全 off；J20 短接、J11 短接 | “USB HUB” USB 口接 PC → FT4222H 驱动 → `HMX_FT4222H_GUI` → Read ID `ef/60/15` → 编程 `output.img` |
| 升级固件（OTA） | Normal；J20/J22 开路 | USB debug UART + `ota.exe` |
| 修复 bootloader | J22 短接、J20 开路；SW1 全 off | `ota.exe` 经 I2C 下载 2nd bootloader |
| JTAG 调试 | J19 短接；J20/J22 开路；SW1 全 off；Normal | HS2 JTAG 接 J9（2×7）；MetaWare + Digilent Adept |
| 看调试日志 | — | CP2102（USB HUB 口）或 J18（TXD0/RXD0/GND）；115200 8N1 |
| FT232R | — | 接 RA6000C-M UART1；指南的 USB HUB 图（p13）有列出，但用途未详述 |

> FFC 上的 UART0/UART1 和 J18 的 TXD0/RXD0、CP2102/FT232R 是同一组 UART 的多个出口；同时接多个主机可能冲突。

---

## 6. 与 STM32G474 小车的对接建议

### 6.1 推荐拓扑

```
小车 5V/1A 降压 ──► RA6000 外部供电 USB 口（5V + GND，与 STM32 共地）
STM32G474 USART TX ──► J37 序1 “Arduino UART RX”（SC16IS752 UART A 的 RX 输入）
STM32G474 USART RX ◄── J37 序2 “Arduino UART TX”（SC16IS752 UART A 的 TX 输出）
GND ── GND（必须共地）
```

- **先确认电平**：3.3V TTL；HX6537 PIF IO 的 VIH≈0.7×3.3≈2.31V，STM32 的 3.3V 输出满足。不要用 5V 推挽直接灌入；不要给 Arduino socket 的 5V/3.3V 脚反向供电。
- **固件前提**：RA6000 上电后跑的是 HX6537 的固件。原厂 SDK 的 `Lab1_ArduinoUART` 只是把 Arduino UART 收到的字符回显到 USB；**没有“识别结果协议”**。要当小车视觉传感器，需要改 HX6537 固件：初始化摄像头 → 跑你的算法 → 通过 SC16IS752 UART A 发帧（例如 `#L,<x>,<y>\n` 或二进制帧）→ STM32 解析。
- **波特率**：SC16IS752 的 UART 波特率由 HX6537 固件通过 SPI 配置；两边约定一致（如 115200 8N1）。原厂示例没有给 Arduino UART 的默认波特率，需在你自己的固件里设置并实测。
- **方向**：官方 Figure 34 中 USB-UART 的 TX 接 J37 序1（标 “Arduino UART RX”），USB-UART 的 RX 接序2；所以 **STM32 TX → 序1、STM32 RX ← 序2**。接反不会烧，但无数据；可用串口回环先确认。
- **引脚顺序的物理确认**：官方 Figure 7 只给“自上而下”的顺序。照片里 J37 实物没有可读 pin1 标记；请按 §7 用万用表确认 J37 哪一端是序1（Arduino UART RX）。如果懒得量，先用示波器/串口看 HX6537 启动后用 `Lab1_ArduinoUART` 回显试探，**不要凭排母位置猜**。

### 6.2 备选接口（可行但更麻烦）

| 接口 | 可行性 | 说明 |
|---|---|---|
| Arduino socket SPI（J10 序3–6） | 可行但麻烦 | HX6537 是 SPI Master（CS2），STM32 需做 SPI Slave；要从 HX6537 固件读写 SC16IS752/SPI，工作量大于 UART |
| Arduino socket I2C（J35 序1/2、J10 序9/10） | 可行但麻烦 | HX6537 是 I2C Master 1，STM32 做 I2C Slave；需固件支持 |
| 直接接 WiFi 模块 UART | 不行（未引出到 STM32） | WiFi 在 SC16IS752 UART B；控制它的是 HX6537 |
| 直接接蓝牙模块 UART | 不行（未引出到 STM32） | 板载 BT 在 SC16IS750 UART；J1 虽引出 750 UART，但仍由 HX6537 通过 I2C 控制 |
| USB（FT4222/CP2102/FT232R） | 不行（G474 无 USB Host） | RA6000 是 USB 设备；STM32G474 只有 USB FS Device，不能直接枚举/取图；要 PC/树莓派/USB Host |
| 接 40pin FFC 的 SPI slave（pin3–6） | 理论可行，不推荐 | 那是 HX6537 的 PSPI slave，供 FT4222 烧录用；STM32 做 SPI master 只应离线烧录时用，不要边跑边接 |
| J1 External Module 的 750 UART | 只适合外部 BLE 模块 | 由 SC16IS750 控制；STM32 要接需先让 HX6537 配置它，仍然绕不开 HX6537 |

### 6.3 如果只是想“给小车加摄像头循迹/避障”

- 按公开固件推断这块板是 HM0360-M（**VGA 黑白、低帧率 always-on** 的 AI 传感器），定位是“人形/物体检测”等 TinyML，不是高速巡线相机；把它当循迹相机需要自己写 HX6537 固件做灰度图像采集、降采样、阈值/边线提取，并考虑帧率（毫秒–几十毫秒级），**不应当作“接上就能用”的 STM32 摄像头**。
- 如果最终仍想用 STM32 直接读图，需换用带 DCMI 的 STM32（如 F4/F7/H7）或选 SPI 接口的摄像头；G474 无 DCMI，这是芯片外设限制，不是接线问题。

---

## 7. 未确认清单与建议补拍

### 7.1 未确认/缺口（按重要性）

1. **没有公开的 RA6000MB/RA6000C-M 原理图**（只有 Designer's Guide 的表格与框图）；且指南是 RA2，实物是 RA3，**改版差异未知**。
2. **排母/针座的物理 pin1 方位**：J37/J35/J10/J36 在指南里只有 Figure 7 的排列顺序；实物照片看不到 pin1 标记，不能确定哪一个物理孔是“序1”。J1 的 1/8 脚方位、J9 的 1 脚位置也需实物确认。
3. **最初从照片误认的“中间 2×18 长排针”**：官方 RA6000 资料中**没有 2×18 排针**。实物照片中 WiFi 模块左侧有一条长排母，底端可见 “J36” 丝印；但官方 J36 只有 8 针（Arduino 电源）。它可能是 RA3 改版连接器，也可能是 J10(10)+J36(8) 的视觉误读。**确认前不要把它当 2×18 扩展口用**。
4. **J9 JTAG 的 5–14 脚定义未查到**（官方只给 1–4）；J9 是否支持标准 14pin Digilent JTAG 还需对照 HS2 线序。
5. **哪一个是外部 5V 供电口**：RA2 指南是两个 mini-USB（USB HUB / External Power）；RA3 照片是 2×USB-A + DC 座 + POWER SWITCH。USB-A 是纯供电还是带数据、DC 座是否仍是 7V 输出，需要补拍/实测。
6. **RA6000C-M 摄像头传感器型号**：官方只写 Camera module；HM0360 来自 SDK 配置/第三方，未在 Radicom 文档中明文。摄像头 FPC 座型号/脚序未公开。
7. **RA6000C-M 的 SW1（boot 拨码）位置**：照片可见面未见 6 位拨码（可能在另一面/镜头面），需补拍确认；升级/修复前必须确认它全 off。
8. **Arduino socket 的 I2C 总线归属存在资料冲突**：官方 Figure 7 明确 J35/J10 的 SCL/SDA = HX6537 **I2C Master 1**；第三方 ARC-AIOT 项目却说他们把 OLED 挂在 **I2C0**（SS_IIC_0_ID）并和 0x4F 的 MCP3021 同总线。可能他们用了非 Arduino 座的测试点/改线，或 RA3 改了走线；以官方图为准，但需实测。
9. **Arduino 座各 IO 的精确电压/驱动能力**：指南未逐脚给出；HX6537 手册给的是芯片级 1.8–3.3V 可配、无 5V 容忍。RA6000 实际把 PIF_IOVDD 接 3.3V 是合理推断（WE-I Plus EVB 原理图为 3.3V），但请以实测为准。
10. **原厂出厂固件的具体功能**（是否能直接输出某种视觉结果）未公开；官方文档只描述 SDK 示例，不保证出厂固件有你需要的协议。
11. **J1 的 750 UART 与板载蓝牙是否同时占用**、J1 pin 2/3 的方向（TX/RX 对谁而言）需查原理图/实测。
12. **5V 电源入口的过流/反灌保护、USB-A 口是否仅 VBUS/GND** 未查到。

### 7.2 建议补拍照片（给用户的具体清单）

1. **主板正面垂直全景**：能同时看清四角、所有排母/针座位置；在图上能读到 J35、J36、J37、J10、J1、J9、J18、J11、J20、J22、J19 等丝印。
2. **J37 与 J35 的两端微距**（各 1 张，对焦排母旁丝印与排母两端）：确认 pin1/方向；若排母旁没有丝印，请把板子翻到背面拍焊盘旁的丝印。
3. **J10 与 J36 的微距**：数清各自孔数；如果它们确实在同一条长排母上，请拍全整条并拍两端编号；如果不在一起，分别拍。重点确认“2×18”是否存在。
4. **J1 External Module 2×7**：正面垂直微距 + 周围丝印（看清缺口/圆点/1 脚标记）；拍下排母内是否有针弯/空脚。
5. **J9 JTAG 2×7**：正面微距，确认 14 针与 1 脚标记；**J18** 3 针（TXD0/RXD0/GND）同框。
6. **主板背面整体**：背面常有排母的脚位丝印与测试点；这张对 pin1 定位最重要。RF 子板背面也拍一张。
7. **右侧接口区**：两个 USB-A、DC 座、POWER SWITCH、BAT+/BAT- 焊盘、充电/电源 LED 的微距；能拍到接口旁的丝印（USB HUB / External Power / 5V / 7V 等）。
8. **RA6000C-M 模块两面**：A 面拍 HX6537 芯片丝印（型号/封装）、晶振、FPC 连接器；B 面拍镜头/传感器（看清镜头旁丝印或 sensor 标记）、DIP 开关 SW1（若有）；顺便拍模块边缘的 40pin FFC 座。
9. **40pin FFC 两端连接器**：RA6000C-M 端与 RA6000MB 端各一张，拍清连接器丝印、pin1 三角/缺口；FFC 排线本身的 1 脚色标（如果有）。
10. **RF 子板上的测试点/小排针**：`P03 / GND` 焊盘、`WIFI_JTAG` 排针（若存在）及其周围丝印的微距，便于以后查清用途。

### 7.3 不用补拍也能做的万用表核对（断电进行）

- **J36** 是最容易定位的：序1 Arduino Vin 与 DC 座正极/“Arduino Power”跳线相连；序2/3 与 GND 导通；序4 接 USB 5V（VBUS，经 POWER SWITCH 后）；序5 接 3.3V 稳压输出。量出这四个就能唯一确定 J36 的方向与每一脚。
- **FPC**：pin1 对 3.3V 电源轨、pin15/18 对 GND；pin8/9/10 会到 FT4222 侧；由此确定 pin1 端。
- **J37/J35/J10**：与已知的 J36 GND/3.3V/5V 反推位置；再量 J37 序1/序2 是否分别到 SC16IS752 的 TX/RX（查 SC16IS752 引脚），或直接上电后用 `Lab1_ArduinoUART` 回显验证。
- **Arduino SCL/SDA 归属**：量 J35 序1/2 是否与 J1 pin5/12 或板载 PCA9672 的 SCL/SDA 导通；若与 J1 的 I2C M0 导通则说明第三方说的 I2C0 可能成立（届时以实测覆盖官方图的推断）；若不导通则是 I2C1。
- **电源入口**：在 USB-A/DC 座处量 5V 与 GND 的极性/二极管压降，确认哪一个是供电入口；**不要盲目通电**。

---

## 8. 参考资料与本地文件

### 8.1 一手/官方

- Radicom **RA6000 Designer's Guide**（RRD2Z50-210930001-A02-G1b，2021-10-15；GitHub 公开副本，文件名 `RA6000 Designer's Guide (RRD2Z50-210930001-A02-G1b)E20220106.pdf`）：<https://github.com/coherent17/2023-Workshop-on-Synopsys-ARC-Processor-with-TensorFlow-Lite/blob/main/RA6000%20Designer's%20Guide%20(RRD2Z50-210930001-A02-G1b)E20220106.pdf> ；本地 `build/tmp/vision-module/ra6000_guide/RA6000_Designers_Guide.pdf`。本文引用的页码：p3（规格/供电）、p10-13（系统框图/I2C/SPI/USB）、p14（FFC）、p15-16（GPIO）、p17（Arduino）、p19（LED）、p20（跳线）、p21（J1）、p22-24（启动）、p25-27（调试串口）、p29-35（RBW6100、AT）、p42-47（Arduino 示例）、p66-87（烧录/JTAG）。
- Bluepacket **RA6000 Series EVK 产品页**：https://www.bluepacket.net/en/product/detail17 （组成、Features、框图）。
- Bluepacket 系统框图原图：https://img.bluepacket.net/UserFiles/e76fd5a80db7dea16d6c8dbe6269e865.jpg （本地 `build/tmp/vision-module/bluepacket/block_diagram_3x.png`）。
- Radicom 旧版产品页：https://www.radi.com/modular116.htm ；内嵌彩页：https://www.radi.com/images/RA6000%20Serial%20Brochure(RRB2Z50-211008001-A02-G1).jpg （本地 `RA6000-EVK-assets/radicom-ra6000-brochure.jpg`；该彩页确认 5V 供电、接口与套件组成）。
- Radicom 博客：https://m.radi.com/index.php/2023/08/08/wireless-ai-camera-sensor-evk-ra6000-evk-wifi-camera-sensor-interface/ ；产品图 https://m.radi.com/wp-content/uploads/2023/08/RA6000.png （本地 `radicom_blog_RA6000.png`）。
- Radicom 旧版 MIPI 摄像头页（RA6000M，非本 EVK，仅供对照）：https://www.radi.com/modular117.htm

### 8.2 芯片/同芯片开发板

- Himax **HX6537-A 数据手册**（公开 v01，Preliminary，2020-02；本地 `build/tmp/vision-module/HX6537-A_DS_public_v01.pdf`）：Core Electronics 的 WE-I Plus EVB 页面 “Documents” 给出 https://core-electronics.com.au/attachments/localcontent/HX6537-A_DS_public_v01_1__1439088dc5f.pdf ；较新 v05（2021-05）可在 https://robu.in/wp-content/uploads/2023/02/Himax_HX6537-A09TDIG-1111V_Datasheet.pdf 找到（本机下载被 Cloudflare 403，仅搜索摘要）。引用页：p10-12（引脚表）、p19（绝对最大/推荐工作条件）、p20（GPIO 电平）、p26（12-bit ADC）。
- Himax **WE-I Plus EVB Technical Document v03**（2021-01；本地 `build/tmp/vision-module/himax/WE-I_Plus_EVB_technical_v03.txt`/PDF）：https://core-electronics.com.au/attachments/localcontent/WE-I_Plus_EVB_Technical_Document_v03_279681bfddd.pdf （与 SparkFun DEV-17256 同板）。
- Himax WE1 EVB **用户指南 & 原理图**（GitHub `HimaxWiseEyePlus/bsp_tflu`）：https://github.com/HimaxWiseEyePlus/bsp_tflu/tree/master/HIMAX_WE1_EVB_user_guide ；原理图 https://raw.githubusercontent.com/HimaxWiseEyePlus/bsp_tflu/master/HIMAX_WE1_EVB_user_guide/docs/HIMAX_WE1_EVB_board_sch.pdf （本地 `build/tmp/vision-module/himax/WE1_EVB_board_sch.pdf`）。该板的 **J3 7pin 扩展口**（1=3.3V、2=TXD、3=RXD、5=SCL、6=SDA、7=GND；Pin4 在示例中未用）见 https://github.com/HimaxWiseEyePlus/WE_I_Plus_User_Examples/blob/main/SmartAgriculture-example/README.md 。**这是 WE-I Plus EVB，不是 RA6000MB，不可直接套用为 RA6000 的排针。**
- 旧 Synopsys **ARC IoT Development Kit User Guide**（Version 5796-001，2018-11；本地 `build/tmp/vision-module/ARC_IoTDK_User_Guide.pdf`，以及在线 embARC 文档 https://foss-for-synopsys-dwc-arc-processors.github.io/embarc_osp/doc/build/html/board/iotdk.html ）——**仅用于说明“不要混用”**。
- Synopsys Academic 的 ARC EM9D AIoT DK 介绍：https://sara.synopsys.com.tw/StaticPage/1 （本机 DNS 解析失败，仅作名称/功能对照；搜索摘要写“以 ARC EM9D CPU 为核心，内建 DSP，搭配 embedded camera、BT、Wi-Fi”）。

### 8.3 第三方公开项目（只作旁证）

- **ARC-AIOT/Hardware**：https://github.com/ARC-AIOT/Hardware （2022 新思 ARC 杯参赛队）。其 `combine/img_src/HWScheme.png` 与 `combine/iCare_Hardware_Scheme.pdf` 画了 “ARC EM9D AIoT DK Arduino socket” 接线；文字引脚名含 TX、752 GPIO1/0/7/6/5、3021 ADC、SCL、SDA、GND、5V。源码用 `GPIOSetPinMode(SC16IS750_PROTOCOL_SPI, CH_A, ...)` 操作 752 GPIO；`TrigPin=GPIO7`、`EchoPin=GPIO0`、`JoyBtn=GPIO5`、`JoyVRx=GPIO6`、`BUSY_PIN=GPIO1`；UART 走 CH_A 的 THR（9600 8N1 驱动 DFPlayer Mini）；README 说板上只有一个 ADC（Y 轴可读双向，X 轴只有一路）；README 给出 SDK 为 “Synopsys_SDK_V22.01”（https://arc.synopsys.com.tw/resourceDetail/6 ），并写“短接 J11 和 J20 烧录，烧完拔掉，按 Reset”。**这些是第三方经验，引脚名/编号与官方指南有出入之处（见 §7.1 第 8 条）时以官方为准并实测。**
- **wildman8606/ARC_EM9D_AIoT_DK**：https://github.com/wildman8606/ARC_EM9D_AIoT_DK 。`inc/SC16IS750_Bluepacket.h` 定义 `SC16IS75x_I2C_INTERFACE SS_IIC_0_ID`、`SC16IS75x_SPI_INTERFACE USE_DW_SPI_MST_1`、`SC16IS75x_BT_IRQ IOMUX_PGPIO14`、`SC16IS75x_WIFI_IRQ IOMUX_PGPIO13`；`src/SC16IS750_Bluepacket.c` 的 `HX_GPIOSetup()` 设 PGPIO9=1、PGPIO12=0 并在每次 SPI 访问前后翻转，正好对应官方 Table 3 的 74HCT139 片选译码；固件还包括 HM0360 的 `synopsys_sdk_camera_drv`、`main.c` 用 `GPIOGetPinState(CH_A, GPIO7)` 触发拍照。该项目是旁证：官方指南的表 5/表 3 已能独立证实 PGPIO8=复位、PGPIO9/12=SPI CS。
- **c119cheng/WOLO-ARC-EM9D**：https://github.com/c119cheng/WOLO-ARC-EM9D 。同类固件（UART0/UART1 115200、SC16IS750 over SPI、HM0360 配置）；可作为“SC16IS750 与 HX6537 通过 SPI1 连接”的第二份旁证。

### 8.4 本文引用的关键截图/渲染页（相对 docs/）

- `../build/tmp/vision-module/ra6000_guide/pages/page014.png`：I2C 总线与地址（指南 p11）
- `RA6000-EVK-assets/spi-bus-and-cs-decoder.png`：SPI 总线、J2/J7/J11、片选译码（指南 p12）
- `../build/tmp/vision-module/ra6000_guide/pages/page016.png`：USB HUB 与两个 mini-USB 位置（指南 p13）
- `RA6000-EVK-assets/ffc-40pin.png`：40pin FFC（指南 p14）
- `RA6000-EVK-assets/arduino-socket-pin-def.png`：Arduino socket 引脚图（指南 p17）
- `../build/tmp/vision-module/ra6000_guide/pages/page023.png`：跳线（指南 p20）
- `RA6000-EVK-assets/external-module-j1-pin-def.png`：J1 External Module（指南 p21）
- `RA6000-EVK-assets/debug-uart-j18-location.png` / `debug-uart-j18-pinout.png`：J18 debug UART（指南 p25-26）
- `../build/tmp/vision-module/ra6000_guide/pages/page032.png`：RBW6100-RA 硬件介绍（指南 p29）
- `../build/tmp/vision-module/ra6000_guide/pages/page045.png`：Arduino GPIO 测试接线图（指南 p42）
- `../build/tmp/vision-module/ra6000_guide/pages/page048.png`：Arduino ADC 测试（指南 p45）
- `RA6000-EVK-assets/jtag-j9-location.png` / `jtag-j9-pin-def.png`：JTAG（指南 p83-84）
- `../build/tmp/vision-module/ra6000_guide/RA6000_Designers_Guide.txt`：全文文本（便于检索）
- 实物裁剪图：`../build/tmp/vision-module/crops/`（grid.jpg、right_top.png、right_mid.png、left_bottom.png、bottom_edge.png、jtag_zoom.png、ext_module.png 等）

---

### 附：一句话给 STM32 项目

**RA6000-EVK 不是“STM32 的摄像头”，而是一块自带 HX6537-A 的 AI 摄像主机。小车项目里把它当 5V 供电、3.3V TTL UART 输出的智能传感器：5V/1A 独立供电、共地；STM32 的 USART 接 Arduino socket 的 J37 顶两针（UART RX/TX，注意交叉与 3.3V 电平）；RA6000 端必须自己写 HX6537 固件来产生检测结果。** 排母物理 pin1、RA3 的供电 USB 口、长排母的针数/归属，是下一步必须用补拍/万用表确认的三件事。