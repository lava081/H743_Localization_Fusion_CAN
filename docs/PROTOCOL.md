# H743 公共协议

唯一公共协议源是主工程 `protocol/h743/v3/h743.proto`。它生成当前 Rust
`rust/protocol` 消息、host C++/Python 元数据和 host nanopb codec。旧 MCU C typed-view
及其独立 wire_v3 实现已退役；canonical nanopb 仍由主机原生桥接使用。

主机 USART1 使用 PB14 TX / PB15 RX（AF4），460800 8N1，Boot、APP_A/B 一致。
标准 Google Protobuf payload、COBS 零分隔和 CRC32C；无文本或
旧定长 payload fallback。普通头 30B：version=3、kind、boot nonce[16]、per-kind attempt u32、
report clock_us u64；事务 kind240..246、248..250 使用 22B 头，kind247 仍为普通头。
raw 最大 768B、wire 最大 774B。未知/重复/缺 required 字段、错误 enum/bytes/varint、CRC
或非有限非法数值在外部解析边界拒绝。NaN 仅在合同允许时表示无数值。

当前采集生产 RAW_GNSS kind16、RAW_IMU17、RAW_WHEEL18、RAW_MAG19，以及 CLOCK_REF12、
HELLO 和接收器/运行时诊断、配置审计、time/relay/Boot 事务。旧融合 kind 留在 schema 仅供
历史解码，固件不生产融合位置、航向、TIMED_STATE、NAV_DIAG、HEADING_DIAG 或 selected WHEEL。
报告 attempt 在准入前消耗；原观测 source_sequence 与接收时间只随真实新包/ADC 批次推进。

HELLO 携带 UID、build、实际线速和 boot-valid；APP_A capabilities bit0 表示 host RX DMA、
bit1 表示 collector-only，init_status=0 表示初始化成功，不授予 GNSS、轮速或时间质量。
APP_B capabilities=0，其 init_status 沿用独立维护位：bit0 UART RX 错误、bit1 维护循环间隔
超过 100us、bit2 hook 超过 50us 后暂停；它们累计而非 APP_A 的初始化失败码。
随机 boot nonce 来自有界硬件 RNG，不以 UID/tick 伪造；重启和计数域改变不允许旧完成续鲜。

GPIO 固定 A/B、源 epoch、质量、有限年龄及真实 TC 控制 GNSS/time/RTCM 接纳。
接收机 UID 只作诊断。软件包验证/接收时刻不能冒充已知物理采样时刻或总同步界。
PPS 来自实际 PA15 TIM2_CH1；CLOCK_REF 独立 20Hz。PROBE/UTC seed、同源 GNSS cohort
与 RTCM 语义以 canonical 字段定义和 Rust collector 模块为准。

BOOT_ENTER_REQ249/ACK250 使用当前 boot nonce、request nonce 和匹配请求序号；ACK 真实 TC
完成后才写一次性 RTC marker 并复位。Boot 中使用单独 H7BL 分片协议，见
[Boot 文档](BOOTLOADER.md)。普通空间位置、heading 和导航资格由 Jetson 融合定义，不由
此原始采集串口授予。

报告率、独立样本率和有限预算见 [RAW_COLLECTOR.md](RAW_COLLECTOR.md)、
[采样语义](../rust/docs/imu_sampling.md)；程序员必须保留各层身份、时间和拒收原因。
