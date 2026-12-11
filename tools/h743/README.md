# H743 Rust 维护工具

## 标准流程：下载 Release → 校验 → 刷写

整车主机不保留本地 Rust / `arm-none-eabi` 工具链，下一次固件更新统一按以下固定流程执行：

1. **下载并保留 Release 副本**（在 `H743_Localization_Fusion_CAN/` 目录运行，自动匹配当前子模块锁定的 Git tag；亦可用 `--tag <tag>` 或 `--tag latest` 指定，已有完全匹配的本地副本时直接复用，并在纯离线时支持 `--check-only` 复核）：

```sh
python3 tools/h743/h743_release_fetch.py
# 指定版本或拉取最新 Release：
python3 tools/h743/h743_release_fetch.py --tag <tag>
python3 tools/h743/h743_release_fetch.py --tag latest
# 纯离线核对已保留的 SHA256SUMS.txt 与 ELF 预检：
python3 tools/h743/h743_release_fetch.py --check-only
```

脚本仅使用 Python 3 标准库，同时校验 GitHub Release API digest 与 Release Notes SHA-256、离线预检 Bootloader 与 `APP_A` ELF 分区/向量表，并将核验通过的副本保留在被 Git 忽略的 `build/releases/<tag>/`（含 `h743-boot.elf`、`h743-app-a.elf` 与 `SHA256SUMS.txt`）。

2. **日常串口更新 `APP_A`**（从 `build/releases/<tag>/` 读取 `h743-app-a.elf` 与 `SHA256SUMS.txt`）：

```sh
TAG="$(git describe --tags --abbrev=0 HEAD)"
APP_SHA="$(awk '$2 == "h743-app-a.elf" {print $1}' "build/releases/${TAG}/SHA256SUMS.txt")"

# 先做纯离线计划校验：
python3 tools/h743/h743_boot_cli.py plan \
  --slot A --image "build/releases/${TAG}/h743-app-a.elf" --sha256 "${APP_SHA}"

# 在线原生串口 owner 维护租约模式（推荐）：
python3 tools/h743/h743_boot_cli.py flash \
  --slot A --image "build/releases/${TAG}/h743-app-a.elf" --sha256 "${APP_SHA}" \
  --maintenance-socket /path/h743-gnss-relay.sock.boot --baud 460800

# 或在已释放串口时直连更新：
python3 tools/h743/h743_boot_cli.py flash \
  --slot A --image "build/releases/${TAG}/h743-app-a.elf" --sha256 "${APP_SHA}" \
  --device /dev/ttyTHS1 --baud 460800 --direct-enter
```

3. **仅空白板或引脚迁移需要写 Bootloader 时**（先 ST-Link 仅刷首 128 KiB Bootloader 扇区，再按步骤 2 串口刷 `APP_A`）：

```sh
BOOT_SHA="$(awk '$2 == "h743-boot.elf" {print $1}' "build/releases/${TAG}/SHA256SUMS.txt")"
python3 tools/h743/h743_flash_factory.py \
  --boot "build/releases/${TAG}/h743-boot.elf" --sha256 "${BOOT_SHA}"
python3 tools/h743/h743_flash_factory.py \
  --boot "build/releases/${TAG}/h743-boot.elf" --sha256 "${BOOT_SHA}" \
  --probe 0483:3748:<STLINK_SERIAL> --execute
```

## 工具说明

日常更新只用 `h743_boot_cli.py`，Boot 线速默认 460800 8N1。它直接读取 GitHub Actions Release
发布的生产裸 ELF（`h743-app-a.elf`；实验槽 `--slot B` 同样支持自定义实验 ELF 或裸 `.bin`），在纯 Python 标准库内
提取并校验 ARM `PT_LOAD` Flash 段、向量表、容量和 CRC32C，无需本地 `arm-none-eabi-objcopy`
或任何交叉编译工具链。支持包清单、只读计划、Boot INFO、所选 APP 分片更新/CRC 重传/COMMIT/RUN
及明确 ABORT，不写 Boot 或另一槽。

运行中的 APP 经 `app_boot_wire.py` 的匹配 Protobuf ACK 返回 Boot；唯一 native 串口 owner
以 maintenance socket 有限租约交接 UART，结束后归还。直连操作默认使用已确认的
主机板载 RS-232 设备 `/dev/ttyTHS1`，460800 8N1；不扫描或自动改投 USB 串口。
显式 `--device` 可覆盖其他已核对的接线；使用 maintenance socket 时始终采用 owner
返回的实际设备，显式 `--device` 若与其不一致则拒绝。

```sh
python3 tools/h743/h743_boot_cli.py plan --slot A --image build/releases/<tag>/h743-app-a.elf --sha256 <expected-sha>
python3 tools/h743/h743_boot_cli.py flash --slot A --image build/releases/<tag>/h743-app-a.elf --sha256 <expected-sha> \
  --maintenance-socket /path/h743-gnss-relay.sock.boot --baud 460800
```

串口没有在线 native owner、已由维护者独占时，可直接查询 Boot 或从 APP 返回 Boot：

```sh
python3 tools/h743/h743_boot_cli.py info --device /dev/ttyTHS1 --baud 460800
python3 tools/h743/h743_boot_cli.py flash --slot A --image build/releases/<tag>/h743-app-a.elf --sha256 <expected-sha> \
  --device /dev/ttyTHS1 --baud 460800 --direct-enter
```

PB14 TX / PB15 RX 是 MCU 侧 USART1（AF4）引脚，经电平收发器连接主机 RS-232。
普通 UART 极性、8N1、无硬件流控由 Boot 和 APP 保持一致。`capture_serial.py` 的
`--port`（或 `--device`）同样默认 `/dev/ttyTHS1`；运行前释放原有串口 owner。
`plan`、`package` 只处理文件，不连接默认设备。
当前 sd8 的 `/dev/ttyTHS1` 为 `root:dialout 0660`，交互用户无 `dialout` 组权限时，
直连维护命令需使用 `sudo`；已有 native owner 模式遵循服务自身的设备权限。

## 首次烧录：ST-Link + 官方预构建 probe-rs（仅 Bootloader）

空白板或引脚迁移需要写 Bootloader 时，使用官方预构建 `probe-rs` CLI 配合
`h743_flash_factory.py` 直接烧录保留在 `build/releases/<tag>/` 的 Release `h743-boot.elf`。入口在离线预检阶段
严格校验 ELF `PT_LOAD` 段完全落在首个 128 KiB 扇区（`0x08000000..0x08020000`），
绝不启用全片擦除（`--chip-erase`），保护 `APP_A`（`0x08020000`）与 `APP_B`（`0x081C0000`）。

在 `aarch64`（如 `sd8`）或 `x86_64` Linux 主机上可直接获取官方预构建 `probe-rs` 二进制，无需本地 Rust 工具链：

```sh
ARCH="$(uname -m)" # aarch64 或 x86_64
curl -fsSL "https://github.com/probe-rs/probe-rs/releases/latest/download/probe-rs-tools-${ARCH}-unknown-linux-gnu.tar.xz" \
  | tar -xJf - --strip-components=1 -C /usr/local/bin
probe-rs --version
```

先离线校验 `h743-boot.elf` 分区与向量表，再显式指定 ST-Link 序列号执行烧录与读回校验：

```sh
python3 tools/h743/h743_flash_factory.py --boot build/releases/<tag>/h743-boot.elf --sha256 <expected-sha>
python3 tools/h743/h743_flash_factory.py --boot build/releases/<tag>/h743-boot.elf --sha256 <expected-sha> \
  --probe 0483:3748:<STLINK_SERIAL> --execute
```

Bootloader 写入复位后，再通过串口 `h743_boot_cli.py info` 与 `h743_boot_cli.py flash --slot A --image build/releases/<tag>/h743-app-a.elf` 安装 `APP_A`（及按需安装 `APP_B`）。`build_factory_image.py` 仅保留为离线布局构造工具，同样直接支持 `.elf` 输入。
