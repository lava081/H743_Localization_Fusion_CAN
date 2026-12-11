# H743 Rust 维护工具

日常更新只用 `h743_boot_cli.py`，Boot 线速默认 460800 8N1。它支持包清单、只读计划、
Boot INFO、所选 APP 分片更新/CRC 重传/COMMIT/RUN，以及明确 ABORT，不写 Boot 或另一槽。
运行中的 APP 经 `app_boot_wire.py` 的匹配 Protobuf ACK 返回 Boot；唯一 native 串口 owner
以 maintenance socket 有限租约交接 UART，结束后归还。直连操作默认使用已确认的
主机板载 RS-232 设备 `/dev/ttyTHS1`，460800 8N1；不扫描或自动改投 USB 串口。
显式 `--device` 可覆盖其他已核对的接线；使用 maintenance socket 时始终采用 owner
返回的实际设备，显式 `--device` 若与其不一致则拒绝。仅明确访问旧设备时使用独立
`--app-baud`/`--baud` 覆盖，不保留旧 C 实现或自动降回 1M。

```sh
# 推荐：直接使用 GitHub Actions Release 固件包（无需本地编译链或手动解压）
python3 tools/h743/h743_boot_cli.py plan --slot A \
  --release-bundle /path/h743-firmware-<tag>.tar.gz --profile sd8
python3 tools/h743/h743_boot_cli.py flash --slot A \
  --release-bundle /path/h743-firmware-<tag>.tar.gz --profile sd8 \
  --maintenance-socket /path/h743-gnss-relay.sock.boot --baud 460800

# 或显式指定单槽 BIN 与期望 SHA256
python3 tools/h743/h743_boot_cli.py plan --slot A --image /path/app-a.bin --sha256 <expected-sha>
python3 tools/h743/h743_boot_cli.py flash --slot A --image /path/app-a.bin --sha256 <expected-sha> \
  --maintenance-socket /path/h743-gnss-relay.sock.boot --baud 460800
```

串口没有在线 native owner、已由维护者独占时，可直接查询 Boot 或从 APP 返回 Boot：

```sh
python3 h743_boot_cli.py info --device /dev/ttyTHS1 --baud 460800
python3 h743_boot_cli.py flash --slot A --image /path/app-a.bin --sha256 <expected-sha> \
  --device /dev/ttyTHS1 --baud 460800 --direct-enter
```

PB14 TX / PB15 RX 是 MCU 侧 USART1（AF4）引脚，经电平收发器连接主机 RS-232。
普通 UART 极性、8N1、无硬件流控由 Boot 和 APP 保持一致。`capture_serial.py` 的
`--port`（或 `--device`）同样默认 `/dev/ttyTHS1`；运行前释放原有串口 owner。
`plan`、`package` 只处理文件，不连接默认设备。
当前 sd8 的 `/dev/ttyTHS1` 为 `root:dialout 0660`，交互用户无 `dialout` 组权限时，
直连维护命令需使用 `sudo`；已有 native owner 模式遵循服务自身的设备权限。

## 首次烧录：ST-Link + probe-rs，仅 Bootloader

首次安装入口仍叫 `h743_flash_factory.py`，但现在只接受 Bootloader BIN，
仅擦写 `0x08000000–0x08020000` 的首个 128KiB 扇区。APP_A/B 及其 commit 元数据均在
允许范围之外；禁止全片擦除，不接受旧 Boot+A 工厂镜像/合同，也不依赖 pyOCD。
`build_factory_image.py` 仅保留为离线布局构造工具，不参与首次烧录。

ST-Link 使用 SWDIO、SWCLK、GND 和目标板参考电压连接，目标板须按板级要求供电。
探针序列号来自已核对的身份收据，不自动选择第一只探针。使用普通 attach，SWD 请求上限
500kHz；ST-Link V2 可使用不高于该值的实际档位（例如 480kHz）。probe-rs 普通 attach
会为清理硬件断点短暂暂停并恢复原运行核；入口在连接前再次核对维护边界，attach 不复位 MCU。

GitHub Actions Release 已自动构建并发布 `h743-probe-rs-linux-arm64-<tag>.tar.gz` 与
`h743-probe-rs-linux-x86_64-<tag>.tar.gz`（含静态链接 `h743-probe-rs`、`describe.json`
及 `source-sha256.json`），车端主机无需保留本地 Rust 工具链即可核验与使用。
在独立开发环境中如需从本仓库源码构建固定 `probe-rs=0.31.0` 的主机后端（与 MCU 固件工作区分开）：

```sh
CARGO_BUILD_JOBS=2 CARGO_TARGET_DIR="$PWD/build/h743-probe-rs" \
  cargo +1.94.0 build --locked --release \
  --manifest-path tools/h743/probe_rs/Cargo.toml
build/h743-probe-rs/release/h743-probe-rs --describe
```

`--describe` 只输出内建目标/算法/允许范围，不枚举探针或接触 USB；无参数及 `--help`
同样不接设备。后端通过一个持续的 probe-rs 会话完成身份核对、首扇区擦写和复位后读回，
不会逐条启动多个 CLI 会话。后端程序供已审核的 Python 入口使用，不直接作为烧录命令。

Boot 镜像与审计收据已包含在 Release 包的 `boot/` 目录中；独立开发构建时也可单独构建和审计：

```sh
WHEEL_PROFILE="$PWD/profiles/sd8.json" WHEEL_PROFILE_SHA256="$(sha256sum profiles/sd8.json | cut -d' ' -f1)" \
  ./rust/cargo.sh build --locked --release -p h743-boot --features firmware
python3 rust/platform/audit_elf.py \
  --toolbin /usr/bin --images build/rust-target/thumbv7em-none-eabihf/release \
  --image boot --output build/elf-audit
arm-none-eabi-objcopy -O binary \
  build/rust-target/thumbv7em-none-eabihf/release/h743-boot \
  build/bootloader.bin
```

审核合同使用 `h743-bootloader-publication-v1`。所有文件描述符均为规范化绝对路径及 SHA256，
可附 `bytes`；实际执行还要求 `template_not_executable=false`。主要字段如下：

| 字段 | 内容 |
|---|---|
| `publisher_sha256` | 当前 `h743_flash_factory.py` 的 SHA256 |
| `user_flash_scope` | `{"base":134217728,"bytes":131072,"purpose":"bootloader_only_initial_installation","erase_authorized":true}` |
| `execution_policy` | `{"prewrite_flash_backup":false,"automatic_rollback":false,"failure_action":"root_owned_halt_or_unknown"}` |
| `bootloader_bin` / `bootloader_elf` / `elf_audit` | Boot BIN、对应 release ELF、审计生成的 `elf-audit.json` 描述符；不传 APP 或 2MiB 镜像 |
| `repository_root` / `mcu_source_manifest` | 仓库绝对路径与 Rust 构建输入清单描述符；清单使用 `files:{仓库相对路径:SHA256}` 或 `source_files:[{path,sha256}]` |
| `identity` | 已核对的 ST-Link/MCU 身份 JSON 描述符，含 `probe_uid`、`mcu_uid`、`device_id`、`flash_size_kib`、`rdp`、`swap_bank`、`registers` 和 `boot_registers` |
| `probe_rs` | 下述固定后端绑定，不再接受 `pyocd_root` / `pyocd_source_hashes` |
| `boot_sector_review` | 首扇区擦写闭包审核 JSON 描述符，格式见下文 |
| `temporary_debug_watchdog_freeze` | `{"register":"0x5c001054","mask":"0x00040000","mode":"halt_only","restore":"after_verified_reset_running","root_authorized":true}` |
| `fresh_guard` | 本次新鲜维护边界 JSON 描述符；离线验证时不打开它 |

`probe_rs` 包含 `executable`（后端 ELF 描述符）、`metadata`（`--describe` 的完整 JSON）及
`source_sha256`。后者按 `probe_rs/` 相对路径绑定 `Cargo.toml`、`Cargo.lock`、
`rust-toolchain.toml`、`src/main.rs` 四个文件的 SHA256。执行前再次核对后端输出，并从已验证且
封存的内存文件执行相同字节，避免原程序路径在审核后被替换。

身份沿用 2MiB STM32H743、RDP `0xaa`、无 bank swap/写保护及 `BOOTADD0=0x0800` 的要求；
`registers` 为工具核对的八个 Flash 选项寄存器，`boot_registers` 为 `0x52002040`。
空白板不要求已有 APP 观测或 RUNNING 起始状态；初装 Boot 不要求 APP/主机 ABI 配对收据。
选项字节只读，不自动解除保护或修改启动地址。

首扇区审核收据的 schema 为 `h743-probe-rs-boot-sector-review-v1`，必须有 `passed=true`、
与后端描述/程序一致的 `algorithm_sha256` / `helper_sha256`、`erase_sector_calls=1`、
`erase_chip_calls=0`、`user_flash_range={"base":134217728,"bytes":131072}`、
`skip_erase_on_program=true`、`options_or_otp_or_system_rom_written=false`。
这份收据需要实际审核后生成，不能把旧 pyOCD 全片擦除审核直接改名使用。

维护边界 schema 为 `h743-bootloader-maintenance-guard-v1`，包含
`root_reviewed=true`、`localization_interruption_authorized=true`、
`single_can_sender_verified=true`、`h743_serial_reader_stopped=true`、
`can_sender_count` 为 0 或 1，以及有效期不超过 300 秒的 `observed_at_unix` / `expires_at_unix`。
这些字段记录实际确认的维护边界，不能用固定示例冒充现场证据。

先离线验证已审核合同，再明确执行。以下命令从仓库根目录运行：

```sh
python3 tools/h743/h743_flash_factory.py \
  --contract /absolute/bootloader-contract.json --contract-sha256 <reviewed-contract-sha256>
python3 tools/h743/h743_flash_factory.py \
  --contract /absolute/bootloader-contract.json --contract-sha256 <reviewed-contract-sha256> \
  --execute --output /absolute/journal/attempt-001
```

不加 `--execute` 只检查本地文件，不运行后端、不打开设备。执行时镜像补 `0xff` 到首扇区，
仅擦一次该扇区，写入时设置 `skip_erase=true`；复位运行后只读回并核对该 128KiB。
默认不备份旧 Flash，不自动重试、回滚或重刷；变更后失败保留暂停/看门狗调试冻结状态，
或者明确记录状态未知，交给维护者恢复。

空白 APP_A 时，Boot 留在维护入口并发送 F0 帧；通过串口 `info` 确认后，再使用前述
`h743_boot_cli.py flash --slot A ...` 安装 APP_A，APP_B 按需单独安装。若原来有有效 APP_A，
Boot 保持既有的 1.5 秒后默认启动 A 行为。烧录收据的 `flash_verified` 只表示 Boot 字节读回一致，
`boot_protocol_verified` 仍为 false，需另行完成串口 INFO 和现场运行核验。

上游 API 与目标算法来源：
[probe-rs 0.31.0](https://docs.rs/probe-rs/0.31.0/probe_rs/)、
[首扇区范围擦除](https://docs.rs/probe-rs/0.31.0/probe_rs/flashing/fn.erase.html)。

协议源与生产生成工具保留；自有测试、PTY peer 与冻结测试输入已清理。
`capture_maintenance_guard.py` 继续负责 host 绑定和所有权证据；其旧 APP/全片 guard 不能直接
用于新的 Bootloader 合同。
