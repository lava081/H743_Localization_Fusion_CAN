# H743 Rust 原始观测采集与分区维护

H743 仅采集、解析并转发 GNSS、九轴 IMU 和物理前轮观测；Jetson 执行空间定位与融合。
固件不运行车辆导航融合、CAN 或旧融合输出，也不在失败时恢复这些旁路。
唯一现役实现是 [rust 工作区](rust/README.md)。项目自有、已跟踪的旧 C 源码及补丁可从 Git 历史查阅。
旧 ST HAL 的完整依赖此前有 156 个文件未纳入 Git；恢复旧 C 构建还需匹配已核的 HAL 1.11.5
官方源码与历史项目补丁。版本号本身不足以保证完整旧 SDK 逐字节恢复，本次未固定其官方 tag
或补齐缺失的许可文件；不在现役工程重新保留旧 HAL。

维护链路在 2026-11-07 的实板验收基线为 APP_A `h743-rust-collector-protofix-v1-20261107`、
APP_B `h743-rust-app-b-protofix-v1-20261107`；稳定 Boot 为 `h743-rust-boot-v1-20261106`。
该实板基线使用 USART1 PA9/PA10、460800 8N1。当前源码已将 Boot、APP_A、APP_B 的
主机串口统一改为 **USART1 PB14 TX / PB15 RX（AF4），460800 8N1**；需同步更新 Boot 和
两个 APP。PB14/PB15 是 MCU 侧 UART 引脚，经 RS-232 电平收发器连接主机 232 端口：
PB14 TX 送往主机 RX，主机 TX 经收发器送入 PB15 RX，并连接信号地。普通 APP 串口更新器不写 Boot，
因此仅更新 APP 不能完成此引脚迁移。采集、串口更新与短时负载验收不能证明车辆
定位精度、物理同步总误差或最坏执行时间。

## 构建和验证

工具链固定 Rust 1.94.0，目标 `thumbv7em-none-eabihf`；依赖和局部 HAL 修正由 Cargo.lock
及源码固定。命令不操作设备，本地构建输出隔离在被 Git 忽略的 `build/`：

```sh
./rust/cargo.sh check --target x86_64-unknown-linux-gnu --workspace --lib
WHEEL_PROFILE="$PWD/profiles/sd8.json" WHEEL_PROFILE_SHA256="$(sha256sum profiles/sd8.json | cut -d' ' -f1)" \
  ./rust/cargo.sh build --release -p h743-boot -p h743-app-a -p h743-app-b --features firmware
```

主机为 aarch64 时改用 `aarch64-unknown-linux-gnu`。推送至 `main` 的固件或构建输入变更由
[`.github/workflows/build-firmware.yml`](.github/workflows/build-firmware.yml) 自动执行
Protobuf 契约核对、主机与 ARM 严格 Clippy、Boot 与各车型（`profiles/sd8.json`、`profiles/sd9.json`）
APP_A/APP_B Release 编译、`rust/platform/audit_elf.py` 段边界/SRAM 写入闭包审计、
`rust/platform/startup_audit.py` Cortex-M7 Reset 仿真，以及静态 `h743-probe-rs`（`linux-arm64` /
`linux-x86_64`）打包，并发布 GitHub Release。车端主机无需保留 Rust 或 `arm-none-eabi`
编译工具链，可直接以 Release 固件包（`--release-bundle`）作为唯一产物输入更新槽位。

正式固件必须同时指定 profile 和期望 SHA；
构建期从 `vehicle_geometry.wheel_radius_m` 生成外径，并由同一配置的 `length_m` 生成
双天线基线闭区间：车长先以 `floor(length_m * 1000 + 0.5)` 取整毫米，再取半车长至
一点五倍车长（下界向下、上界向上取整）。单位必须显式为米；非法或溢出几何使构建失败。
生成常量与收据绑定该 profile 的 SHA256，运行中不读配置或自动改径。范围外的原始 RELPOS
仍完整转发，仅以拒收掩码值 `4` 撤销准入；该宽包络不代表精确天线标定或导航资格，详见
[双天线语义](rust/collector/README.md#dual-gnss-source-semantics-and-vehicle-geometry)。
实际 release ELF 的向量、启动段、DMA 区和 SRAM Flash 写入闭包由
`rust/platform/audit_elf.py` 审计。

## 分区和升级

| 分区 | 起点 | 大小 |
|---|---|---|
| Boot | `0x08000000` | 128 KiB |
| APP_A | `0x08020000` | 1664 KiB |
| APP_B | `0x081c0000` | 256 KiB |

两个 APP 的最后 32 字节由 Boot 最后提交完整性元数据，不属于链接空间。
无任务默认启动完整的 APP_A；A 无效时停留 Boot，每秒发送固定启动失败帧，不自动运行 B。
常规更新全部走 [Boot 串口 CLI](tools/h743/README.md)，只擦所选 APP，保护 Boot 和另一个槽。
分片 CRC 错误请求有限重传，长度、整镜像 CRC、向量和元数据校验通过后才运行所选槽。
APP_A 和 APP_B 均支持运行时 Protobuf 请求返回 Boot，ACK 必须真实发送完成后才复位。
首次安装使用 [ST-Link + probe-rs](tools/h743/README.md#首次烧录st-link--probe-rs仅-bootloader)，
仅擦写首个 128KiB Bootloader 扇区，随后通过 Boot 串口分别安装 APP_A/B。
不作全片擦除，不备份旧 Flash，不自动回滚或重刷。

## 采集合同

- A 固定 USART2 PA2/PA3 moving base，B 固定 USART3 PB10/PB11 rover，接收机 UART1 均为 460800；A UART2 TX → B UART2 RX 也为 460800。
  接收机 UID 只作诊断，不选路、不授权。B 的一次性持久配置见 [配置说明](docs/GNSS_B_ROVER_INIT.md)。
- RAW_IMU 100 Hz 是报告刷新率；现有 YB-MRA02 独立 RAW 身份约 25 Hz，RAW_MAG 报告 10 Hz。
  重复报告保留源序号和接收时间，详见 [采样语义](rust/docs/imu_sampling.md)。
- RAW_WHEEL/CLOCK_REF 报告 20 Hz。ADC 每秒约 100000 对样本，按 650 mm 外径、每圈
  160 个运动事件脉冲构建；无脉冲时有限零读数不自动授予方向或运动有效性。
- 保留 GNSS 配置审计、PPS/coarse UTC seed/probe、GPIO 固定路由的 NTRIP/RTCM，真实 UART TC
  不等于接收机解算接纳；估计时间不冒充已知物理同步总误差界。

详细接口见 [协议](docs/PROTOCOL.md)、[原始观测](docs/RAW_COLLECTOR.md)、
[Boot](docs/BOOTLOADER.md) 和 [代理约束](AGENT.md)。Agent 编写 APP_B 必须遵守
[持续维护服务合同](rust/app_b/AGENTS.md)。编译输出与外部构建缓存位于被忽略的 `build/`，
机器私密配置与现场验收证据不入 Git。

## 版本号规范

固件版本号在 `rust/Cargo.toml` 的 `[workspace.package].version` 中定义，采用标准三段式语义版本号 `MAJOR.MINOR.PATCH`（CI 自动发布标签格式为 `<版本>-<短提交哈希>`）：

- **小版本号（PATCH，`x.y.Z`）**：板端固件普通功能新增、兼容改进与缺陷修复（主机端协议与调用方式保持兼容）时递增。
- **中版本号（MINOR，`x.Y.0`）**：破坏性更新——即主机端通信协议、分区维护接口或采样契约需要协同更改时递增，并将小版本号归零。
- **大版本号（MAJOR，`X.0.0`）**：必须由人工明确指定方可推进，禁止自动递增。
