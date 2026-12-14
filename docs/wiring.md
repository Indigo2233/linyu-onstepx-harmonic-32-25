# Linyu 主板接线

适用于项目使用的 Linyu 0818 ESP32 主板、RA 外置张大头 Y57 V3.0、DEC 板载 TMC5160 和 PM-U25 NPN。表中的 GPIO 表示信号功能。定位实板针脚时，核对丝印和通断。

## 电源和主板接口

| 接口 | 本项目用途 |
| --- | --- |
| 主电源 | 首次联调使用 12 V DC。主板和 Y57 从同一电源并联取电，两者共地。按实板电源输入标识核对极性 |
| USB | ESP32 刷写和串口诊断。若只接 USB 时系统未枚举串口，接上主板 12 V |
| MCU / SWS 拨杆 | 刷写 ESP32 时拨到 MCU |
| AXIS-RA / CN1 | 板载 RA TMC5160 的两相绕组输出。本配置留空，板载模块可留在原位 |
| AXIS-DEC / CN2 | 板载 DEC TMC5160 的两相绕组输出，接 DEC 四线电机 |
| HOME-RA | GPIO25 信号针用作 Y57 UART TX |
| HOME-DEC | GPIO15 信号针用作 DEC 光电输入 |
| LIMIT | 与 GPIO39 相通的信号针用作 Y57 UART RX |
| ST4 | 接兼容的 ST4 或 OnStep 手控器。使用和两端针序匹配的手控线 |
| BRAKE | 该实板曾测得两针分别与主电源正端、地相通。其他批次需复测，且接口额定电流未确认。Y57 从主电源分线取电 |
| HOME-SW | 两针接口用途和针序待板级资料或通断测量确认，本配置留空 |

焊接、换针或插拔电机前，断开主电源和 USB。通断测量在断电后做。带电时用直流电压档，以已确认的电源地为参考。

如需改用 24 V，先核对主板、驱动器及所有与主电源并联的外设的额定输入电压。

个别板有 `LIMIT1` 和 `LIMIT2`。先核对哪一座的**信号针**连到 GPIO39。若两座共用 GPIO39，仅选其中一座接 Y57。固件的 `LIMIT_SENSE=OFF`，物理限位开关功能未启用。没有确认 `+` 针电压前，保持该针空置。针序以实板为准。

## RA 外置 Y57

使用 **PLC 脉冲输入＋TTL 通信版**。以下 GPIO 方向均以 ESP32 主板为参考。

| Y57 端子 | 接到哪里 |
| --- | --- |
| `V+` | 12 V 主电源正极的并联分支 |
| `Gnd` | 电源负极与 OnStep 主板 GND |
| `Com` | PLC 脉冲输入版留空。若实物为光耦脉冲输入版，按该版本手册接脉冲公共端 |
| `En` | RA 驱动模块控制侧 EN 焊盘，GPIO4，低电平使能 |
| `Stp` | RA 驱动模块控制侧 STEP 焊盘，GPIO18 |
| `Dir` | RA 驱动模块控制侧 DIR 焊盘，GPIO19 |
| `R/A/H`，TTL RX | HOME-RA 的 GPIO25 信号针。ESP32 → Y57 |
| `T/B/L`，TTL TX | LIMIT 的 GPIO39 信号针。Y57 → ESP32 |

**只从驱动模块的逻辑侧引出 EN、STEP、DIR。** CN1 的 `A+`、`A−`、`B+`、`B−` 带电机绕组驱动电压，不可接到 Y57 的控制端子。模块焊盘的顺序以实物丝印或通断为准。GPIO4 是两轴共用使能，DEC 寻零时 Y57 也可能处于使能状态。

在 Y57 屏幕设置下列参数，并按驱动板标识接备份电池。

| 菜单 | 值 |
| --- | --- |
| `MotType` / `CtrlMode` | `1.8°` / `CR_VFOC` |
| `P_Pul` / `P_Serial` | `PUL_ENA` / `UART_FUN` |
| `En` / `MStep` | `L` / `128` |
| `UartBaud` / `ID_Addr` | `9600` / `1` |
| `Checksum` | 固定 `0x6B` |
| `O_POT_En` | `Disable`，由 OnStep 读取当前 RA 多圈位置 |
| `Clog_Pro` | `Enable` |

Y57 的 R/A/H、T/B/L 用 3.3 V TTL 电平。RS-485、RS-232、CAN 套餐的同名端子按各自的接口规范连接。此固件通过 UART 读取保护状态，软件不要求另接 Y57 报警线。

## DEC 四线步进电机

1. 将电机从主板拔下，用万用表电阻档在**电机线束一侧**找两组有稳定低阻值的导线。两个不同绕组之间应不导通。六针外壳中若只有四根线，按实际导线测量。
2. 第一组接 CN2 的 `A+` 和 `A−`，第二组接 `B+` 和 `B−`。插头针序按主板丝印核对。
3. 若转动顿挫，先复查两组绕组是否混接、端子有无退针。若两组正确但方向相反，按实机方向检查配置，修改方向后重新确认光电寻零方向。

DEC 由板载 TMC5160 的 SPI 配置驱动，逻辑 STEP 为 GPIO27、DIR 为 GPIO26。正常细分 16，GoTo 细分 8，400∶1 对应正常模式约 3555.56 步/度。RA 的 128 细分由 Y57 设置。

## DEC 光电传感器 PM-U25

原厂 **PM-U25 NPN** 有两个开集电极输出。默认固件需要**无遮挡低电平、遮光高电平**。直连 GPIO15 的 3.3 V 上拉输入时，使用原厂黑色 Light-ON 输出。

| PM-U25 导线 | 直接连接 |
| --- | --- |
| 棕 | 12 V 正极。传感器额定 5–24 V DC，使用已量测确认的电源 |
| 蓝 | 12 V 电源负极与主板 GND |
| 黑，Light-ON | HOME-DEC 的 GPIO15 信号针。无遮挡时输出管导通，信号被拉低 |
| 白，Dark-ON | 单独绝缘 |

固件对 GPIO15 启用了内部上拉。若使用外部上拉，接 **3.3 V**。棕线的供电电压不得接到信号针。接线后先实测信号，无遮挡应接近 0 V，挡住光槽应接近 3.3 V，对应 `:GXFH#` 第二列 `0` / `1`。

已有线束如果接的是白线，先实测 GPIO15。若板上电路已反相且符合预期电平，保留接法。若电平相反，断电后改用黑线，或把 `LINYU_DEC_HOME_ACTIVE_HIGH` 改为 `false` 后重编。成功识别遮光状态后，再验证挡片边沿对应的是实际机械零位。若寻零到相隔 180° 的另一条边沿，核对挡片安装和 `LINYU_DEC_HOME_FORWARD_ENTERS_FLAG`。

## 接线依据

- 板上 GPIO 和电平定义。[Pins.MaxESP3.h](../OnStepX/src/pinmaps/Pins.MaxESP3.h) · [Config.h](../OnStepX/Config.h)
- 张大头《ZDT_Y42 断电记忆闭环步进电机用户手册 V1.2》第 12、26、29 页。用于核对同系列接口说明、ESP32 脉冲接法及 TTL 收发方向。Y57 实物端子与选件以对应型号标识为准。
- PM-U25 NPN 供电与输出规格，PM-25 系列 I/O 接线图。[PM-U25 规格](https://industry.panasonic.com/global/en/products/fasys/sensor/micro/number/pm-u25) · [PM-25 接线资料](https://industry.panasonic.com/global/en/products/fasys/sensor/micro/pm-25)
