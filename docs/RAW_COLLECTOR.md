# Rust 原始采集转发合同

APP_A 的唯一实现位于 `rust/collector`、`rust/platform` 和 `rust/app_a`。
MCU 不执行空间融合、导航、CAN、DR 或 selected-wheel fallback。Jetson FAST-LIVO2 使用
雷达 IMU；H743 原观测保持独立，原安装转换与时间/质量语义不因迁移而提高。

| 报告 | 刷新率 | 源身份 |
|---|---|---|
| RAW_IMU17 | 100 Hz | 当前 YB-MRA02 新 RAW 包约 25 Hz，重复刷新保留原 source seq/tick |
| RAW_MAG19 | 10 Hz | 来自同一 RAW 包身份，原磁值和有效位保持 |
| RAW_WHEEL18 | 20 Hz | 100 kHz ADC 双通道批次；无运动事件时不授予方向有效性 |
| CLOCK_REF12 | 20 Hz | 独立 PPS/GNSS 时间证据，不依赖空间融合输出 |
| GNSS_PVT16 | A/B 各 5 Hz | 原接收器历元/质量与源恢复域 |

USART1 460800 8N1 每方向 46080B/s；周期最大 22903B/s，名义余量 50.30%。共享发送
信用 32256B/s、1024B burst，所有 ACK/维护/RTCM 都入同一账本。有限队列、150ms 排队
过期、200ms 在途截止、relay stop-and-wait/TTL 保持；不通过扩大队列或降低观测率掩盖压力。
实际 ACK 负载可能增加 admission/retry 计数，不等于原始观测丢失；须分别核对真实 TC、
源序列、主机原生出版 drop/expire 和 CRC。名义账本不能证明物理 UART、CPU 或 IRQ 的最坏界。

A 固定 USART2 PA2/PA3 moving base，B 固定 USART3 PB10/PB11 rover。UID 不选路或门禁。
GNSS 配置审计与 RTCM 共用各线路唯一 TX owner，RTCM CRC24Q、长度、顺序、nonce/epoch、
TTL 和真实 TC 不能删除。B 的一次性持久配置由专用主机/APP_B任务完成，正常循环不反复写配置。

业务代码无 unsafe；平台仅在硬件所有权边界使用必要 MMIO/DMA/Flash/跳转操作。
DMA 存储在对齐的 D2 SRAM1，ADC 只读已完成半区，跨界/丢半区使输入时间失效。
TIM2_CH1 捕获 PPS，overcapture 与 IRQ delay 保留；UTC/PPS/probe 是带明确资格的证据，
LOCKED/ESTIMATE 不冒充已知总物理误差。Boot 回程只消费实际 TC 成功回执。

验收关注实际源 seq/tick、ADC 连续性、有效位和 host 收到的同一时期数据，不能仅靠报告计数。
完整采样口径见 [imu_sampling.md](../rust/docs/imu_sampling.md)。
