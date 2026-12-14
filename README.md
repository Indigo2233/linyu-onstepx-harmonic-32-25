# Linyu OnStepX v0.3 Y57 DecHome

适用于 Linyu ESP32 主板、RA 张大头 Y57 V3.0 PLC＋TTL、DEC 板载 TMC5160 SPI 和 PM-U25 NPN。固件基于 OnStepX 10.24c 和本项目的 v0.2 DecHome。RA 为 1.8° 步进、128 细分、120∶1 减速。DEC 的 Goto 速度为 RA 的 50%。

启动时，RA 读取 Y57 的多圈位置并恢复轴坐标。DEC 按 PM-U25 的开机遮光状态选择寻零方向，以第一次可靠的遮光状态切换建立零位。两轴就绪后才允许常规 Goto、点动和跟踪。上电仅启动 DEC 寻零。用户发出回零命令后，两轴才移动到各自的机械零位。回零保持解除停放状态。

## 刷写前

请在断电时接线。Y57 需要 TTL 版本，两板共地。沿用本项目已接好的 STEP/DIR/EN 线路。

| OnStep 主板 | Y57 或 PM-U25 |
| --- | --- |
| GPIO18，RA STEP | Y57 Stp |
| GPIO19，RA DIR | Y57 Dir |
| GPIO4，低有效共享 EN | Y57 En |
| HOME-RA 信号针 GPIO25 | Y57 R/A/H |
| LIMIT 的 GPIO39 信号针 | Y57 T/B/L |
| GND | Y57 GND |
| HOME-DEC 信号针 GPIO15 | PM-U25 白线，遮光时低有效 |
| HOME-DEC GND | PM-U25 蓝线 |
| 确认过的 5–24 V DC | PM-U25 棕线 |

PM-U25 黑线单独绝缘。若 HOME-DEC 电源针是 3.3 V，通过 12 V 主电源给传感器供电并共地。接好后测量 GPIO15 信号，无遮挡时应接近 3.3 V，遮光时应接近 0 V。GPIO39 是 3.3 V 逻辑输入。另一个 LIMIT 插座若也通到 GPIO39，保持其信号针空置。DEC 启用期间，GPIO4 会同时使能两轴驱动，主板只向 DEC 发送运动脉冲。

在 Y57 屏幕上设置以下参数并装好备份电池。12 V 可以用于首次低速测试。

| 菜单 | 值 |
| --- | --- |
| MotType | 1.8° |
| CtrlMode | CR_VFOC |
| P_Pul | PUL_ENA |
| P_Serial | UART_FUN |
| En | L |
| MStep | 128 |
| UartBaud | 9600，出厂常见值为 115200 |
| ID_Addr | 1 |
| Checksum | 固定 0x6B |
| O_POT_En | Disable |
| Clog_Pro | Enable |

固件根据驱动器回包区分 X 和 Emm 模式。请在首次标定后保留相同模式、DIR 极性、细分和安装方向。操作前核对 Y57 屏幕上的位置记录状态。若显示 Pos Record Error 或 Sta Record Error，先排查电池和驱动器。

## Linux 刷写

此应用 BIN 用于已安装 ESP32 引导程序、默认 4 MB 分区表且从 app0 启动的主板。若板上已刷过 v0.2 DecHome，可用同一应用分区地址更新。以下命令只写 app0，保留 NVS。关闭串口监视器，并按系统实际端口名替换 /dev/ttyUSB0。若 Linux 只在主板接入 12 V 后枚举串口，刷写时保持主板 12 V 供电。先让机构处在安全范围内，主板刷写完成后会重启。

~~~sh
sha256sum -c SHA256SUMS.txt &&
python3 -m esptool --chip esp32 --port /dev/ttyUSB0 --baud 115200 \
  write_flash 0x10000 Linyu-OnStepX-v0.3-Y57-DecHome-app-0x10000.bin
~~~

## 首次标定与验收

1. 控制首次运行的负载和行程。把 RA 摆到规定的机械零位。把 DEC 摆在挡片附近，在起点两侧各留至少 5.5° 安全行程。请从同一个挡片边沿的两侧启动。光电传感器的迟滞可能使进入和退出两次测得的位置略有差异。上电未遮光时，DEC 正转进入挡片。上电已遮光时，DEC 反转退出挡片。速度约 0.10°/s。信号切换持续 15 ms 后减速停车，首次切换位置为零位。找边沿最多走 5°，含停车的位移上限为 5.5°，总超时 60 秒。若装配方向相反，改 Config.h 中的 LINYU_DEC_HOME_FORWARD_ENTERS_FLAG 为 false 后重编。查询命令使用主板 USB 串口，波特率 9600，行结束符设为无。
2. 在 Y57 屏幕选择 AbsZero → Set AbsO，把当前位置设为多圈绝对零位。查询 :GXFH# 和 :GXFY#。DEC 应显示 OK，RA 初次应显示 HOME，电池电压至少 2400 mV。若 DEC 返回 PARKED，发送 :hR# 解除停放，再发送 :hD# 重试 DEC 寻零。
3. RA 需要有双向各至少 0.25° 的安全空间。关闭跟踪，发送 :hY#，收到 1 表示请求已接受。RA 以约 0.10°/s 沿逻辑正方向移动约 0.15°，DEC 保持静止。等待 :GXFY# 返回 OK，方向字段为 1 或 -1。停在移动后的位置属于正常行为。运动异常时发 :Q# 或切断主电源。
4. 设置日期、时间和观测地点。发送 :hC#，检查 RA 和 DEC 都回到机械零位。再把 RA 移到安全的非零位置，优先验证超过 3° 的 RA 输出位移，以覆盖至少一整圈电机轴。记录 :GXFT# 和 :GXFR#，停止运动后切断 12 V 主电源，保留备份电池，再上电。在 RA 保持静止、两轴就绪后核对读数。低速验收通过后，可在安全行程内验证跟踪中断电及再次回零。每次上电前给 DEC 留足寻零空间。

只在机械零位执行 Set AbsO。更换电机或修改 X/Emm 模式、DIR 极性、对应的 OnStep 轴方向后，重新建立绝对零位并运行 :hY#。常规重启直接读取 Y57。OnStep 闪存仅保存方向标定，运行中无需把 RA 位置写入 OnStep 闪存。

## 串口诊断

| 命令 | 返回或动作 |
| --- | --- |
| :GXFZ# | 固件标识 Linyu-OnStepX-v0.3-Y57-DecHome# |
| :GXFH# | DEC 状态、遮光标志及故障。OK,1,-# 表示入挡片寻零完成，OK,0,-# 表示出挡片寻零完成 |
| :GXFY# | RA 状态、电池 mV、X/Emm 模式、硬件号、固件号、标定方向、0x3B 状态 |
| :GXFX# | RA 状态、0x3A 电机状态和多圈位置换算到 RA 轴的角度 |
| :GXFT# | Y57 0x36 有符号原始值。每电机圈 X 为 3600，Emm 为 65536 |
| :GXFR# | RA 状态、OnStep 的 RA 和 DEC 输出轴相对机械零位的度数 |
| :GXFW# | 电机轴单圈编码器计数及角度 |
| :GXFV# | 有效帧数、拒绝帧数、超时数和最近超时命令码 |
| :hY# | 从 RA 机械零位开始方向和细分校验 |
| :hD# | DEC 寻零失败或被中止后重试 |
| :hC# | 双轴按机械基准回零 |
| :Q# | 中止当前 Goto、寻零或方向标定 |
| :GE# | 查看最近一条命令的错误码 |

RA 的 HOME 表示等待首次标定。LINK 时，核对波特率、地址、R/A/H、T/B/L 和共地。BAT 时，核对备份电池。PROTECT、STALL、POSITION 和 RESTART 表示保护触发、跟随异常或电机重启。排查原因后重新上电。设备检测到这类运行故障会停止并锁定运动。Y57 手册未给出可通过上述 UART 命令读取的多圈历史有效位，电池电压与编码器就绪状态只用于确认工作条件。请以屏幕告警和整圈断电验收确认位置记忆是否有效。

## 从源码编译

Arduino IDE 打开 OnStepX/OnStepX.ino。选择 ESP32 Dev Module、ESP32 Arduino 2.0.17、DIO、40 MHz、默认 4 MB 分区，安装 libraries 中的 Rtc_by_Makuna。Arduino CLI 可在本目录执行下面的命令。

~~~sh
arduino-cli compile \
  --fqbn 'esp32:esp32:esp32:FlashMode=dio,FlashFreq=40,FlashSize=4M,PartitionScheme=default,UploadSpeed=115200' \
  --libraries libraries --output-dir build OnStepX
~~~

生成的 OnStepX.ino.bin 是应用镜像。协议依据《ZDT_Y42 断电记忆闭环步进电机用户手册 V1.2》第 12、17、64–65、69、74–79 页。本版本通过 ESP32 编译、镜像校验、UART 录波回放、多圈坐标换算与标定数据测试、DEC 寻零状态机测试。实机串口、断电恢复和回零行程待验收。
