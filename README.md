# Linyu OnStepX Harmonic 32/25

用于 Linyu 0818 ESP32 德式赤道仪的 OnStepX 固件。32 和 25 表示两轴谐波减速器的规格。

| 轴 | 传动 | 驱动与位置基准 |
| --- | --- | --- |
| RA | 32 型谐波直驱，总减速比 120∶1 | 外置 Y57 V3.0，STEP/DIR 控制，UART 读取多圈绝对位置 |
| DEC | 25 型谐波减速器加同步带，总减速比 400∶1 | 板载 TMC5160 SPI，PM-U25 光电寻零 |

## 安装和验收

1. 按[接线指南](docs/wiring.md)连接电源、RA 驱动信号、DEC 电机和光电传感器。指南含主板插座用途及 Y57 设置。
2. 按[刷写与首次验收](docs/bring-up.md)编译或刷写，在 zsh 查询串口，校准零位并检查 GoTo 速度记忆。

## v0.11

- 上电先执行 DEC 光电寻零，随后从 Y57 恢复 RA 位置。RA 越限时按 0.5°/s 退到限位内约 0.5°，单次最多 15°，完成后保持跟踪关闭。
- 1× GoTo 上限为 RA 3°/s、DEC 2°/s。手柄或 App 设置的倍率可跨重启保留，实际速度受脉冲速率上限约束。
- 北半球默认机械零位且 RA 固定时，N、S 分别让 DEC 从北天极向东、西起步。日常回零使用已建立的机械零位。

v0.11 固件基于 OnStepX 10.24c。已完成 ESP32 编译、镜像校验和主机回归测试，实机退限与高速负载待验收。源码和编译依赖在 `OnStepX/`、`libraries/`，预编译 BIN 可按[刷写指南](docs/bring-up.md#linux-刷写应用-bin)中的 SHA256 核验。

## 许可证

OnStepX 使用 GNU GPL v3，随附库保留各自许可证。[OnStepX LICENSE](OnStepX/LICENSE) · [Rtc by Makuna COPYING](libraries/Rtc_by_Makuna/COPYING)
