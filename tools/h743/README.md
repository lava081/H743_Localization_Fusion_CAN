# H743 Rust 维护工具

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
python3 tools/h743/h743_boot_cli.py plan --slot A --image /path/h743-app-a.elf --sha256 <expected-sha>
python3 tools/h743/h743_boot_cli.py flash --slot A --image /path/h743-app-a.elf --sha256 <expected-sha> \
  --maintenance-socket /path/h743-gnss-relay.sock.boot --baud 460800
```

串口没有在线 native owner、已由维护者独占时，可直接查询 Boot 或从 APP 返回 Boot：

```sh
python3 tools/h743/h743_boot_cli.py info --device /dev/ttyTHS1 --baud 460800
python3 tools/h743/h743_boot_cli.py flash --slot A --image /path/h743-app-a.elf --sha256 <expected-sha> \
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
`h743_flash_factory.py` 直接烧录 Release 发布的 `h743-boot.elf`。入口在离线预检阶段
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
python3 tools/h743/h743_flash_factory.py --boot /path/h743-boot.elf --sha256 <expected-sha>
python3 tools/h743/h743_flash_factory.py --boot /path/h743-boot.elf --sha256 <expected-sha> \
  --probe 0483:3748:<STLINK_SERIAL> --execute
```

Bootloader 写入复位后，再通过串口 `h743_boot_cli.py info` 与 `h743_boot_cli.py flash --slot A --image h743-app-a.elf` 安装 `APP_A`（及按需安装 `APP_B`）。`build_factory_image.py` 仅保留为离线布局构造工具，同样直接支持 `.elf` 输入。
