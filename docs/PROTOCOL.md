# MCU 输出与调试接口

## 业务接口

USART1 保持 115200、8N1，LOCALIZATION 保持原有完整 23 字段和 20 Hz 标称周期。heading 为北零顺时针度数，speed 为带符号纵向 m/s；x/y 为启动时首次合格 GNSS 原点的 ENU 米坐标。内部 yaw 使用相同北零顺时针定义的弧度，速度向量为 ENU 东/北。

`valid=position_valid`。数值存在性与有效标志分开：首次取得一个量后，LOCALIZATION 在 DR 或失联时继续输出推算值或最后值；从未有来源的量才留空。经纬度可为 DR 推算、低质量原始 GNSS 或最后值，标准 GNSS FIX 仍必须检查 absolute_position_valid。alt 继续为 NAV-PVT hMSL（MSL 米），DR 保持最后高度。accuracy 是最后 GNSS hAcc：只有 absolute_position_valid=1 时才属于当前接受的 GNSS 观测，DR/保持时由 accuracy_current=0 明确标为非当前精度；它不代表 DR 或融合协方差。

静止初始化即提供 IMU provisional 航向，heading_valid 表示存在新鲜航向估计，不保证已绝对校准。NAV_DIAG 的 alignment_source=3、heading_reliable=0 明确说明临时参考。可靠双天线或稳定行驶 course 可改善对准。行驶对准要求速度≥3m/s、GNSS sAcc≤0.3m/s、轮速同幅、低转动、连续三次新观测符合 IMU 增量；倒车按轮速符号加 180°。行驶对准假设常规滚动且无明显侧滑，须实车验收。

GNSS/双天线新鲜度 1500ms，依据现有 1Hz 接收器周期加 500ms 余量；失效 fix/heading 帧到达时立即撤销有效性，不等待超时。IMU Euler/原始量各自 100ms 门控；CAN/融合轮速 500ms，物理 ADC DMA 健康 20ms、无脉冲最长 1000ms。重复 GNSS 历元不续期。原点、航向安装正向和轮速比例须标定。

### GNSS 历元重同步（2026-10-16）

MCU 的调度、接收时间戳、过期和恢复等待均以本地 `HAL_GetTick()` 单调计时为准；GNSS iTOW 仅标识观测历元，不设置 MCU 或主机时钟。ROS `boot_estimated` 继续将 MCU tick 映射到主机 ROS 时钟，`receipt` 使用主机接收时间；两者都不是使用 GNSS UTC 授时。本次不更改系统授时服务或 GNSS 配置。

接收器冷启动可先输出小 iTOW，再取得真实周内时间。旧实现的半周模比较会把周后半段的首次真实时间长期判为乱序。修复同时拦截与本地经过时间不相容的大幅向前跳变；正常周翻转和单调 tick 回绕仍按模差处理。

只有旧 PVT 已超过1500ms、新 PVT 定位及字段合法、validDate/validTime/fullyResolved 全部成立，才开始候选重同步。要求三个不同、前向的新 PVT，候选间隔不超过1500ms，历元增量与本地经过时间的逐段及累计差均不超过500ms。三个候选为固定容量状态；重复候选不计数、不续期，失效/未解析时间、间断、正常旧域恢复或 UART 流恢复均中止确认。按当前1Hz输入需在旧数据过期后再取得三个连续合格历元；不是固定时间内必定恢复的保证。

确认前候选不刷新任何已接纳观测；确认后清除该接收器旧 PVT/RELPOS/失效历元门控，以第三个 PVT 的本地接收 tick 重新建立位置观测。旧航向立即失效，必须收到新域的新鲜 RELPOS 才恢复；重同步后首个 RELPOS 须与该接收器最近 PVT 的周内历元距离不超过1500ms，后续依靠 RELPOS 自身的历元和本地接收时间检查异常大跳变；PVT 报文缺失不会撤销仍新鲜的双天线航向。STATUS 须接近最近 PVT 或 RELPOS 历元，旧域报文不能重新污染门控。重复/乱序、同历元失效后不能恢复、位置完整性拒绝和融合三历元恢复策略继续生效。A/B 独立处理，不重建 ENU 原点或清除已有航向安装标定。

`zed_f9p_stats_t.epoch_resyncs` 为每路累计重同步次数，可通过对应发布 ELF 的 SWD 符号读取；未扩展业务23字段或当前低频诊断字段。每路新增固定接收状态及一个计数器；无动态分配、等待、I/O、新循环或中断处理。上述500/1500ms是恢复判定策略，不是单次解码的执行耗时上界；单次处理的最坏耗时和整车负载仍须另行验收。

默认 DR 软件有效性预算为最后 GNSS 辅助后 30 秒或推算 300 米，超限继续输出推算数值并撤销 position_valid；输入缺口不跨缺失时段积分，后续有数据时可继续低质量估计，但不自动恢复连续可信标志。这些是配置策略，未经实测精度标定。普通恢复需要同源三个不同新样本；连续性断裂后的远距离恢复需要五个一致样本并增加 reanchors，原 ENU 原点保持。

WHEEL、HEADING_FUSION 改为 2 Hz；F9P_DIAG、RTK_DIAG、DUAL_GNSS、NAV_DIAG、RUNTIME_DIAG 各 1 Hz，并错开发送。低优先级诊断受带宽门控，可丢弃；LOCALIZATION 保留字节信用和队列槽。输出均是真实 CRLF；兼容接收器仍可接收历史字面 `\\r\\n`。

静止约束由新鲜轮速与 IMU 共同确认：低速/低角速度持续 2 秒后保持独立位置参考，GNSS 噪声不直接重锚。设 noise_gate=3×hypot(参考 hAcc, 当前 hAcc)，持续三次新观测超过 max(0.5m, noise_gate)，或单次超过 max(3m, 2×noise_gate) 时标记降级；2026-10-18版以最近接纳GNSS与期间轮速位移检查运动一致性，静止保持使用独立参考，不能把无限期累积DR当真值来否决漂移纠正。移动超过 0.08m/s 或角速度 0.08rad/s 持续 100ms 后退出；传感器失效立即退出静止判断。恢复观测仍按新历元确认。阈值是软件行为策略，不是已标定精度。空间参考可保持很久，dr_age 变大；正常持续 GNSS 辅助时 aiding_age 仍保持新鲜，避免误触发 DR 超期。

## 新诊断

`NAV_DIAG`：`source` 为 0 无位置/1 GNSS/2 DR；dr、continuous、aligned、origin_valid、origin_lat/lon、dr_age（空间锚点年龄，ms）、aiding_age（最后接受 GNSS 辅助年龄，ms）、dr_distance(m)、limit、recovery、gnss_reject、heading_reject、time_gap、reanchors，以及各输入年龄。`alignment_source` 为 0 未初始化、1 双天线、2 行驶 course、3 IMU provisional。`heading_reliable` 标记是否已用绝对参考对准；`estimate_flags` 位 1/2/4/8/16 分别表示已有地理坐标/本地坐标/航向/速度/最后 GNSS hAcc 数值，31 表示五类均有估计。2026-10-18正式固件的 `accuracy_current` 固定0，hAcc不作为融合误差；旧版该字段曾反映辅助是否新鲜。年龄 UINT32_MAX 表示该量当前不可用；原始输入健康与实际融合选中源分别查看，不能把驱动持续收字节当成有效观测。

`RUNTIME_DIAG`：protocol=2、build、debug_build、累计 tx_ok/full/stale/rate/invalid/error、tx_age_max(ms)、fusion/wheel/loc/report 跳周期、rx_budget、rx_overrun、loop_us_max、fusion_us_max。DWT 最大耗时包含中断抢占；SWD 连接可能重置 CYCCNT，和 SysTick 不一致的样本丢弃并累计 dwt_invalid；仅为运行样本统计，不是最坏时延证明。运行期 UART 为 IT 异步发送，启动标记仍可使用有超时的阻塞发送。

发送队列四槽，每槽最大 1280B，待发送超过 150ms 丢弃；发送超 200ms 中止。总字节准入限为 10368B/s（理论链路 90%），突发信用容量 2048B（独立于单帧1280B上限），诊断至少预留 512B 信用和一个槽给定位。软件优先权不代表硬件串口即时上线时间。

## 仅调试版的故障注入

使用 `EXTRA_DEFS=-DFUSION_FAULT_INJECTION_ENABLE=1` 构建。正式版没有可写的 `g_fusion_debug` 符号。调试版通过 SWD SRAM 邮箱注入，业务 UART 不增加命令解析负担。接口只屏蔽融合层观测，接收器仍运行；它不等价于天线断开，不配置/复位 GNSS 硬件。

mask 位：1 屏蔽 A 绝对位置/速度，2 屏蔽 B，4 屏蔽双天线航向；7 模拟整体 GNSS 丢失，0 取消。每次最多 60000ms，租期结束自动取消，复位清零，同序号不能续期。

`tools/debug_control.py` 从指定 ELF 解析邮箱地址，核对目标 Flash 前 1024 字节与相邻 BIN 一致后才写。需用可导入 pyocd 的 Python 环境，示例：

```
PYTHONPATH=/home/nvidia/h743_flash/pyocd_lib PYOCD_USB_BACKEND=hidapiusb \
python3 tools/debug_control.py --elf <debug.elf> --nm <arm-none-eabi-nm> --mask 7 --duration-ms 5000
```

省略 mask 只读邮箱。调试前须满足已建立的现场条件。测试后核对 active_mask=0，并烧录已验证的正式版；保留原板 Flash 备份与 SHA256。当前主机原解析器可接收 23 字段业务帧，新诊断是否进入 UI 取决于主机功能，不假定网页已支持。

## 2026-10-18扩展

业务仍23字段，NAV增加到46字段，格式化容量1024B。新增15字段及分级/移动恢复语义见[自适应导航记录](ADAPTIVE_NAVIGATION_20261018.md)。`source=1`与`absolute_position_valid=1`表示近期合格GNSS辅助；输出经纬度为经有界修正的车辆估计，不承诺等于PVT。弱辅助间隔可显示source=2。`accuracy`仍为最后GNSS hAcc，`accuracy_current=0`，主机不得据此建立融合协方差。双天线大误差可在运动中经5历元/4秒确认后渐进恢复；静止不是GNSS校正前提。

## 临时初始安装偏移与运行中双天线接管

2026-10-20用户授权将初始IMU粗参考由+128.771°修订为+124.722°；详见[航向粗偏移修订](ARROW_ALIGNMENT_20261020.md)。alignment_source=4表示人工粗参考，heading_reliable=0；源标签为IMU_MANUAL_COARSE。NAV增至48字段，新增imu_yaw_bias（当前有符号偏移、度）、manual_yaw_err（人工给定约±5°，不含随后漂移；其他参考阶段为空）。保持23字段业务与原周期。可信双天线经5个独立一致历元/4秒确认后，在运动与静止中有界接管；运行校准保留于RAM，原始IMU数据不改写。单接收器course不能抢占该初始参考，禁止强制每次启动朝北。

## 2026-10-20运动传播修正

保持23/48字段和既有发送频率。航向由新鲜原始gyro经Euler roll/pitch补偿的yaw角速度
在100Hz预测，sd9陀螺到compass符号-1；Euler yaw只提供初始人工粗参考。两类安装
符号独立，双天线仍只在驱动端加180°。gyro/Euler分别100ms过期，融合间隔最大50ms；
原始量非有限、yaw角速度超过500°/s、abs(cos(pitch))<0.5时撤销IMU导航有效性，
缺口不积分。Euler突跳计入imu_reject，但不会废弃独立的新鲜合法gyro预测。
imu_yaw_bias保持数值兼容，语义为融合compass与安装符号转换后原始Euler yaw的瞬时
有符号差值，不能解释为gyro零偏或固定安装标定。

静止进入保持0.025m/s与0.025rad/s持续2秒；退出改为超过上述运动门限持续100ms，
消除0.025..0.08间的低速死区。静止完整性坐标冻结在已接纳GNSS观测，而非有界校正
滞后的输出，且不随接纳噪声走动；输出位置仍保持，原漂移/基线/历元/质量门控保留。

## 2026-10-20历史长段粗参考修订

仅初始常数改为+124.722°，不在GNSS、ROS、网页另加角度。双天线仍在驱动加180°一次；
原始gyro传播和所有质量门控保持。manual_yaw_err=5.0继续作为旧人工参考量兼容输出，
不含本次拟合偏差、参考重复性或陀螺漂移，不是本次修正的误差上界；heading_reliable
仍为false，直到现有可信新双天线或允许的绝对参考条件实际满足。23/48字段不变。
