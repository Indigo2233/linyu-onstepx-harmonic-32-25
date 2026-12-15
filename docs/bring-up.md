# 刷写与首次验收

上电且未停放时，DEC 会自动寻零，最大行程 120°。RA 超出配置的机械轴角限位时，DEC 寻零完成后还可能移动 RA。首次上电让挡片靠近正确的零位边沿，两轴都预留活动空间。上电前核对电源、传感器电平和两轴接线。[主板接线](wiring.md)

## 从源码编译

在 Git 仓库根目录执行。使用 ESP32 Arduino 板包 2.0.17。编译时写入当前提交的短哈希，已跟踪文件有本地修改时会加上 `-dirty`。

```sh
build_rev=$(git describe --always --dirty --abbrev=12 --exclude '*') &&
  arduino-cli compile \
    --fqbn 'esp32:esp32:esp32:FlashMode=dio,FlashFreq=40,FlashSize=4M,PartitionScheme=default,UploadSpeed=115200' \
    --build-property "compiler.cpp.extra_flags=-DLINYU_GIT_REV=$build_rev" \
    --libraries libraries --output-dir build OnStepX &&
  (cd build && sha256sum OnStepX.ino.bin > SHA256SUMS.txt)
```

CLI 生成的应用镜像是 `build/OnStepX.ino.bin`。使用 Arduino IDE 时，打开 `OnStepX/OnStepX.ino`，选择 ESP32 Dev Module、DIO、40 MHz、4 MB Flash、Default 分区，编译时使用仓库内的 `Rtc_by_Makuna`。Arduino IDE 默认构建的提交标识为 `unknown`。

## Linux 刷写应用 BIN

可直接在 zsh 执行。Arch Linux 用 `sudo pacman -S --needed esptool` 安装刷写工具。已经有与本板兼容的 `esptool` 时可直接使用。

以下命令适用于已安装引导程序及默认 4 MB 分区表，并从 app0 启动的主板。仅写应用偏移 `0x10000`，可保留 NVS 与 RA 标定。关闭串口监视器和占用串口的 App，拨杆切到 MCU，保持主板 12 V 供电。

```zsh
ls -l /dev/ttyUSB0
port=/dev/ttyUSB0
(cd "$HOME/Downloads" && sha256sum -c SHA256SUMS.txt &&
  esptool --chip esp32 --port "$port" --baud 115200 write-flash 0x10000 OnStepX.ino.bin)
```

将 `OnStepX.ino.bin` 和该次构建的 `SHA256SUMS.txt` 放到同一目录，按实际端口和文件位置调整命令。esptool 4.x 使用 `write_flash`。

## 在 zsh 查询串口

刷完使用 **9600、8N1，无行结束符**。可用 Arduino 串口监视器逐条发送，或在 zsh 中定义以下函数。参数传入完整的 OnStep 命令。

```zsh
port=/dev/ttyUSB0

onstep_open() {
  exec 3<> "$port" || return 1
  stty 9600 raw cs8 -parenb -cstopb -echo -hupcl clocal -crtscts <&3
}

os() {
  local cmd reply
  for cmd in "$@"; do
    printf '%s' "$cmd" >&3 || return 1
    case "$cmd" in
      ':hC#'|':SX93,'*|':RC#'|':Mn#'|':Ms#'|':Qn#'|':Qs#'|':Q#'|':ERESET#')
        continue ;;
      ':Td#'|':Te#'|':GX89#'|':hY#'|':hD#'|':hJ#'|':hR#')
        IFS= read -r -t 3 -k 1 -u 3 reply || { print -u2 -r -- "$cmd 等待回包超时"; return 1; } ;;
      *)
        IFS= read -r -t 3 -d '#' -u 3 reply || { print -u2 -r -- "$cmd 等待回包超时"; return 1; }
        reply="${reply}#" ;;
    esac
    printf '%-9s %s\n' "$cmd" "$reply"
  done
}

onstep_open && os ':GXFZ#' ':GXFH#' ':GXFX#' ':GXFR#' ':GU#'
```

`:GXFZ#` 返回 `Linyu-OnStepX-<提交短哈希>#`，可与构建时的 Git 提交核对。USB 串口断开再插入后，执行 `exec 3>&-` 关闭旧句柄，再运行 `onstep_open`。

## 首次标定

- **DEC 光电寻零。** `:GXFH#` 预期经过 `WAIT`、`SEEK`、`STOP`、`BACK`，最后为 `OK`。固件按开机遮光状态选搜索方向，以 2°/s 搜索，找到边沿后减速，再以 0.5°/s 回到边沿。搜索上限 118°，含制动的总行程上限 120°。完成后目视确认镜筒指向正确天极。出现 `RANGE_OR_SWITCH` 时先检查电平、挡片边沿与行程，将 DEC 移到正确边沿附近，再发 `:hD#`。
- **RA 多圈位置。** 从 v0.4 至 v0.10 升级后，已有的 16 字节 RA 标定可继续使用。v0.3 的 12 字节标定记录需要重建。若 `:GXFY#` 返回 `OK`，跳过标定。首次硬件标定时，先将 RA 放在**实际机械零位**，在 Y57 屏幕选择 `AbsZero → Set AbsO`。确认 DEC 为 `OK`、Y57 备份电池至少 2400 mV、驱动器无位置记录告警。
- **执行 RA 标定。** 关跟踪，确认 RA 两个方向各有至少 0.25° 空间，再执行 `os ':Td#' ':hY#'`。RA 会以约 0.10°/s 转动约 0.15°。完成后 `:GXFY#` 显示 `OK`，方向字段为 `1` 或 `-1`，末列为 `3600` 或 `65536` 计数/电机圈。更换 Y57、改变 X/Emm 模式或更改 RA 方向后，重新核对机械零位和标定。

## 验收顺序

1. **回零。** 在 App 同步日期、时间和观测地点。执行 `os ':Td#' ':GX89#'`，等两轴状态为 `OK`，且 `:GX89#` 返回 `0`。确认回零路径空旷后执行 `os ':hC#' ':GE#'`，`00#` 表示已接受。停稳后用 `os ':GU#' ':GXFR#'` 查看 `H`、`p` 和两轴角度。运行中的 `:hC#` 按已建立的机械零位定位。DEC 怀疑丢步时，让挡片靠近正确边沿，再通过重启触发光电寻零。
2. **DEC 点动。** 在北半球默认机械零位和跟踪关闭状态，用 App 或 ST4 手柄的 8× 档，分别短按 S 和 N。每次测试前回零，松键后查 `:GXFR#`。S 方向应为负值、镜筒向西偏，N 方向应为正值、镜筒向东偏。RA 仍应接近零。串口复测可用 `:RC#` 设置 8×，以 `:Ms#` / `:Mn#` 启动，并用 `:Qs#` / `:Qn#` 停止。
3. **RA 跟踪和掉电恢复。** 在可跟踪的位置开启跟踪至少 3 分钟，观测 `os ':GXFX#' ':GXFR#' ':GXFL#'`。RA 应持续变化，`:GXFL#` 第五列链路停机计数应保持不变。关跟踪、停稳后，让 RA 留在安全的非零位置，断电前后比较 `:GXFT#` 和 `:GXFR#`。断电期间为 Y57 保留备份电池，重启后等 DEC 寻零和 RA 恢复完成。
4. **GoTo 速度和记忆。** 先选 1× 和同座侧的近目标，确认方向、路径和负载。1× 上限为 RA 3°/s、DEC 2°/s。切到 2× 后，实际配置上限受步进脉冲速率约束，当前约为 RA 4.39°/s、DEC 2.93°/s。读取 `os ':GX92#' ':GX93#' ':GX97#'`，`GX93 ÷ GX92` 是所选倍率，`GX97` 是实际配置的 RA 上限，单位 °/s。切换后至少等 5 秒再断电，重启后再次读倍率。
5. **停放启动。** 保持停放并重启。`:GXFH#` 应显示 `WAIT,<遮光位>,PARKED`，RA 轴角合规且标定有效时，`:GXFX#` 可先显示 `OK`。执行 `:hR#` 后 DEC 自动寻零。若此前发过 `:Q#`，DEC 显示 `FAIL,<遮光位>,ABORT`，用 `:hD#` 重新寻零。
6. **RA 开机退限。** 先验证只越子午线限位时能读到 RA 坐标且 RA 保持静止。随后只在确认机构和线缆有空间的测试位置验证短距离机械轴角越限。等待解除停放和 DEC 寻零时，RA 显示 `RETREAT_WAIT`。满足条件后 RA 以 0.5°/s 退到轴角限位内约 0.5°。`:GXFX#` 应从 `RETREAT` 变为 `OK`，`:GU#` 应有 `n`。所需行程大于 15° 时显示 `RANGE` 且 RA 保持静止，需按第 7 步逐步退回。
7. **取消与重试。** 在 RA 退限前或退限中执行 `:Q#`，越限时应显示 `RETREAT_ABORT`，RA 保持停止。等 DEC 为 `OK`，确认 RA 路径安全、Y57 位置稳定后，执行 `os ':hJ#'`。返回 `1` 表示接受重试，`0` 表示条件未满足，可紧接着查询 `:GE#`。完成后检查 RA 为 `OK` 且跟踪仍关闭。行程超过 15° 时 `:hJ#` 每次只退 15° 并停在限位外，此时仍显示 `RANGE`，继续执行 `:hJ#` 直到 RA 恢复 `OK`。

也可在两轴停稳后通过串口切换 GoTo 倍率。`os ':SX93,3#' ':GE#'` 设为 1×，`os ':SX93,1#' ':GE#'` 设为 2×。`:GE#` 返回 `00#` 表示命令已接受。

用 `os ':Q#' ':Td#'` 停止运动及跟踪。有碰撞风险时切断主电源。当前 `LIMIT_SENSE=OFF`，台架验收应确认实际机械行程。

## 常用诊断

| 命令 | 读数 |
| --- | --- |
| `:GXFH#` | DEC 寻零状态、遮光位、故障 |
| `:GXFX#` | RA 状态、Y57 状态位、按 Y57 多圈位置换算的 RA 角度 |
| `:GXFY#` | RA 状态、电池 mV、模式提示、硬件号、固件号、方向、编码器状态、计数/电机圈 |
| `:GXFR#` | RA 状态及 OnStep 内部记录的 RA、DEC 相对机械零位角度 |
| `:GXFT#` / `:GXFW#` | Y57 多圈原始计数 / 电机轴单圈编码器计数与角度 |
| `:GXU2#` | DEC TMC5160 状态 |
| `:GXFV#` | UART 有效帧数、拒绝帧数、超时数和最近超时命令码 |
| `:GXFL#` | 位置、驱动、编码器的帧龄，最大轮询间隔，链路停机次数，最近停机掩码及当时的轮询间隔。时间单位 ms |
| `:GE#` | 前一条命令的错误码。应在同一连接中紧接着查询 |

`LINK` 表示 RA 关键帧超过 500 ms 未更新。先查 TTL 方向、共地、速率和地址。快转、标定及开机退限的停机阈值为 500 ms，跟踪和静止时为 2 秒。普通运行失联达到停机阈值后，固件停止运动，再尝试重建 RA 坐标。若随后显示 `RECOVER`，等恢复到 `OK` 后再手动启用跟踪。

开机退限发生 `RETREAT_LINK`、`RETREAT_POS`、`RETREAT_TIME`、`RETREAT_DRIVER`、`RETREAT_MOTION` 或 `RETREAT_RANGE` 时，先排查串口、驱动器及机构，再用 `:hJ#` 重试。显示 `RANGE` 表示所需行程超过单次 15° 上限，RA 保持静止；确认路径安全后重复执行 `:hJ#`，每次最多退 15°，直到 RA 恢复 `OK`。出现 `BAT` 时检查备份电池。`PROTECT`、`STALL`、`POSITION`、`RESTART` 等故障需要查看 Y57 屏幕和机械状态，排除故障后重新上电。

`:GXFL#` 的帧龄为 `4294967295` 时表示该类帧尚未收到。停机掩码的 `1`、`2`、`4` 位分别对应位置、驱动和编码器。电池电压合格和编码器就绪仅代表工作条件，掉电位置记忆以驱动器屏幕告警和断电前后实测为准。

GPIO39 的 RMT 滤波为 120 个 APB 时钟周期，80 MHz 时约 1.5 µs。排查串口丢包时可记录 `:GXFV#` 的计数增量，缩短信号线并远离电机相线，避免给 GPIO39 增加大电容。

两侧 DEC 点动已有实机记录。停放等待、退限取消与重试，以及高速负载待实机验收。
