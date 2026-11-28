# H743 公共协议

唯一公共协议源是主工程 `protocol/h743/v3/h743.proto`。它生成当前 Rust
`rust/proto` 消息、host C++/Python 元数据和 host nanopb codec。旧 MCU C typed-view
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
bit1 表示 collector-only，bit2（0x4）表示支持主机按需电压采样；新版本通常为 capabilities=7。
init_status=0 表示初始化成功，不授予 GNSS、轮速、时间或电压测量质量。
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


## 主机触发 12V 电压采样

`POWER_SAMPLE_REQ`（kind20）与 `POWER_SAMPLE`（kind21）均为标准 ProtoV3 消息，
沿用普通30B头、完整 MCU boot nonce、COBS 与 CRC32C；不使用串口文本、JSON或私有结构体。
主机须先取得新鲜且带 bit2 的 collector HELLO。旧 collector capabilities=3 与
APP_B capabilities=0 不支持该功能，应显示不可用，不能把串口无回应当作0V。
该准入独立于GNSS Fix、PPS、时钟映射或导航可用性。

请求仅带一个非零16字节 `request_nonce`，头中的 boot nonce 必须匹配当前MCU会话。
MCU只保留一个采样事务；相同待完成nonce不重启ADC，其他nonce在忙时得到BUSY。
最近完成nonce的重试返回原结果及原采样tick，不重新采样；只缓存最近一个结果，
更旧已淘汰nonce视为新的显式请求。主机不得复用nonce，只接纳当前inflight的boot/echo_nonce。
没有主机请求时，MCU不启动PC1转换，也不周期推送电压。

响应字段为 `echo_nonce/status/sample_tick_us/input_voltage_v/raw_pc1/raw_ref/vdda_mv/resolution_bits`。
只有status=OK时 `input_voltage_v` 为有效、有限且非负的还原电压；其余status必须为NaN，
不得显示为零。状态依次为：0OK、1BUSY、2TIMEOUT、3ADC_ERROR、4INVALID_REFERENCE、
5CALIBRATION_INVALID、6SATURATED、7CLOCK_ERROR、8UNAVAILABLE。ADC固定16bit。
`sample_tick_us` 是前台确认本次转换完成的单调tick，不是已验证的物理孔径时刻或UTC时间。
主机年龄包含 `response.clock_us - sample_tick_us` 与收到响应后的主机单调经过时间；
缓存重发不能续鲜，时序不一致或boot变化必须撤销资格。

PC1/J1.7由独占ADC3采样并同次读取VREFINT，避免使用轮速的ADC1 regular序列或DMA。
根据工厂VREFINT校准估计参考电压。100kΩ/10kΩ分压的理论还原倍率为11；
当前固件按用户确认使用22倍换算输入电压，这一倍率不代表已完成外部计量标定：
`input_voltage_v = raw_pc1/65535 × vdda_mv/1000 × 22`。
`vdda_mv` 是VREFINT推得的ADC参考估值，板上VREF+与VDDA同源时才等于VDDA。
R3/R4容差、R5及总测量误差尚无标定证明；原始ADC读数或小数位数不能当作精度保证。

网页可见时由主机聚合最多每秒一次请求，隐藏时暂停，重新可见立即申请一次新采样；
多个可见页面共用一个在途事务。12V还原读数与CAN反馈总电压分开显示，互不替代。
请求最大54B、响应最大86B，1Hz分别增加54B/s上行与86B/s下行；沿用原有限TX队列和预算，
不扩队列、不提高已有报告频率、不放宽RTCM或Boot维护期限。

## 双天线原始基线拒收

`DualGnss.reject_reason` 是位掩码，值 `4` 表示原始 RELPOS 基线超出编译期绑定的车辆长度包络。
构建从显式 profile 的 `vehicle_geometry.length_m`（单位 `m`）生成正整毫米车长 `L_mm`，
按 `floor(length_m * 1000 + 0.5)` 取整，允许闭区间
`[floor(L_mm/2), ceil(3*L_mm/2)]`；两端必须为正 int32 毫米。
范围外仍发布同一原始事件的 `raw_baseline_mm`、`raw_rel_heading_1e5deg`、接收机精度、flags、
raw counter、iTOW 与原接收时间，不丢包、不改写观测，不允许旧的有效事件续鲜。
负数或不能表达的 UBX 基线仍带数值域掩码 `2`；精度门限掩码 `8` 在 MCU 保留不用。
接收机有效位、Float/Fixed、CRC、重放、源恢复和时间边界保持；主机仍独立判断空间安装与导航资格。
协议字段、线格式与报告频率均不变，包络与配置 SHA256 记录在构建几何收据中。
