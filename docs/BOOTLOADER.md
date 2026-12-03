# Rust Bootloader 与双 APP 分区

Boot `0x08000000`/128KiB，APP_A `0x08020000`/1664KiB，APP_B `0x081c0000`/256KiB。
槽末 32B 由 Boot 最后写入 commit，应用链接不可使用它。布局和协议由
`rust/contract` 定义，平台 Flash 原语在 SRAM 执行。
主机链路为 USART1 PB14 TX / PB15 RX（AF4），460800 8N1，Boot 与 APP_A/B 必须一致。
旧 PA9/PA10 固件迁移需要显式更新 Boot 和两个 APP；普通 APP 串口更新器不写 Boot，
不能只更新 APP 后将迁移视为完成。PB14/PB15 是 MCU 侧 UART 引脚，主机链路使用
RS-232 电平收发器：PB14 TX 经收发器送往主机 RX，主机 TX 经收发器送入 PB15 RX，
并连接信号地。固件保持普通 UART 极性、8N1 和无硬件流控。

普通开机监听 1.5 秒，无任务只跳转通过完整性校验的 A；维护请求或 INFO claim 后空闲
30 秒恢复 A。A 缺失/不完整则留在 Boot，以约 1Hz 发送固定 24B 帧：

```
4837424c01f0010b000000000000000000000000bbaa8483
```

不会自动选 B，也不回滚或自动重刷。B 只在本次明确烧录/运行时选择，不改变以后默认 A。

H7BL updater 使用 INFO/BEGIN/DATA/COMMIT/RUN/ABORT，有会话、严格序号与 offset、CRC32C。
坏片返回 RETRY，主机重发相同待确认 wire，次数有限。BEGIN 使选定槽元数据失效并只擦该槽；
COMMIT 读回长度/整图 CRC/向量后最后写 commit。RUN ACK 物理 TC 完成后才跳转所选 APP。
保持 Boot、另一 APP、启动选项和保留元数据边界，禁止把裸 APP 当全片镜像。

构建使用 `rust/cargo.sh`、固定工具链/Cargo.lock 和显式 profile+SHA：

```sh
cd rust
WHEEL_PROFILE=/selected/profile.json WHEEL_PROFILE_SHA256=<expected-sha256> \
  ./cargo.sh build --release -p h743-boot -p h743-app-a -p h743-app-b --features firmware
```

首次安装使用 **ST-Link + probe-rs，仅烧录 Bootloader**：单独构建 `h743-boot`，
将 release ELF 经 `rust/platform/audit_elf.py --image boot` 审计后转换 BIN，
交给 `h743_flash_factory.py` 的 Bootloader-only 合同核对。入口默认离线；明确执行时只擦写
`0x08000000–0x08020000` 首个 128KiB 扇区，APP_A/B 和末尾 commit 区均不在允许范围。
不使用全片 EraseChip，不把 `build_factory_image.py` 生成的 Boot+A 镜像作为初装输入。

它核对探针/MCU UID、2MiB 容量、保护/启动选项、Rust 源码、Boot release ELF 审计与
固定 probe-rs 后端，不要求已安装 APP 或主机 APP ABI 配对。不写选项字节，不备份旧 Flash，
不自动回滚/重试。烧录后复位并核对首扇区读回；空白 APP_A 时留在 Boot，后续 APP_A/B
全部使用 `h743_boot_cli.py package/plan/flash` 串口更新。已有有效 A 时保留默认启动 A 的行为。
实际命令、合同和维护收据见[首次烧录步骤](../tools/h743/README.md#首次烧录st-link--probe-rs仅-bootloader)。

语言无关主机工具见 [工具 README](../tools/h743/README.md)。APP_B 编写者遵守
[持续维护服务要求](../rust/app_b/AGENTS.md)，不可为了实验关闭返回 Boot 的入口。
