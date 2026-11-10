# B 接收机一次性 rover 初始化

接收机初始化是固定接线、有限执行的一次性维护任务，由主机工具或保留 Boot 回程的 Rust APP_B 完成。
正常 Rust APP_A 不重放持久配置；原 C 初始化器实现已退役，相关上线记录仅保留硬件配置依据。
当前APP_A仅采集转发原始观测，空间融合在Jetson；初始化不启用历史MCU导航模块。
A 是 USART2 PA2/PA3，B 是 USART3 PB10/PB11；两路 MCU 连接对应接收机 UART1。
B 的接收机 UART2 接收 A 的移动基站 RTCM。模块不根据接收机 UID 选择目标。
接线发生变化时必须重新审核这项映射，不能通过复制 A 配置把 B 也变成移动基站。

模块本身不选择启动镜像、不复位 MCU，也不提供任意 UBX 透传入口。调用方负责
执行时机、独占 GNSS 配置发送权及安全的硬件波特率切换。

## 当前通信约定（2026-11-10）

按本次最终要求，A/B 接收机 UART1 均为 **460800 8N1**；A UART2 TX → B UART2 RX
的单向 RTCM 链路也为 **460800 8N1**。H743 主机串口为 PB14/PB15、460800；
IMU 保持 PC7、115200。出厂 38400 仅用于本地 APP_B 初次接入，不作为正常采集速率。
H743 的串口设置、UART1 配置读回准入及 RTCM 占线时间计算使用同一 `GNSS_UART_BAUD`。

A 保持 moving base（TMODE0），UART2 输出4072.0、1074/1084/1094/1124、1230；
B 保持 rover，UART2 接收RTCM、UART1 输出PVT及RELPOSNED。两机导航周期一致。
配置通过被忽略的本地 APP_B 实验执行，写后三层目标与保护键均须读回；
没有天线时仍可验收通信/配置，不能将无Fix或无有效基线判作配置失败。
以下115200/38400方案与旧C初始化流程属于历史记录，不作为当前构建默认值。

## 2026-11-10：固定 B 的 UART1 最小恢复

本次恢复由本地 APP_B 有限实验执行，独立于历史 21 项初始化器。
实验源码、入口及其 feature 仅保存在 `app_b` 的忽略范围内，不进入 Git；
已跟踪的 APP_B 仅提供通用维护框架。该恢复只操作固定接线的 B：
USART3 PB10 TX / PB11 RX 对接接收机 UART1，不根据 UID 选路。
A 尚未取得通信证据，所以本次不复制 A 参数，也不宣称完成双天线初始化。

实验先在 115200 只读检查，首个 RAM 查询超时才切换一次到已实测的 38400。
下列 10 项在 RAM、BBR、Flash 全部一致时跳过写入；否则至多发送一条
version 0、layers 7（RAM+BBR+Flash）的 CFG-VALSET：

| 固定 key | 目标 |
|---|---|
| `0x40520001` UART1-BAUDRATE，U4 | 115200 |
| `0x10520005` UART1-ENABLED，L | 1 |
| `0x10730001` UART1INPROT-UBX，L | 1 |
| `0x10730004` UART1INPROT-RTCM3X，L | 1 |
| `0x10740001` UART1OUTPROT-UBX，L | 1 |
| `0x10740002` UART1OUTPROT-NMEA，L | 0 |
| `0x10740004` UART1OUTPROT-RTCM3X，L | 0 |
| `0x20910007` NAV-PVT UART1，U1 | 1，每导航历元 |
| `0x2091008e` NAV-RELPOSNED UART1，U1 | 1，每导航历元 |
| `0x20030001` TMODE-MODE，E1 | 0，关闭 fixed/survey-in |

UART1 帧格式保持已有可读的 8N1。不写 UART2、RATE、PPS、卫星信号或其他端口；
特别是不将尚未核实的 A/B UART2 波特率、导航周期或参考时系强行配成一致。
实验在写前后逐层读取固定 18 项 UART2/导航速率守护集，比较精确值和存在掩码。
RAM 必须完整；BBR/Flash 的原有缺项或对应 NAK 与存储零值分开记录，并须在写后保持。
目标 10 项写后三层都必须完整、精确一致。缺 ACK 不重写；明确 NAK、格式损坏、
RX 连续性丢失、读回不符或守护项改变均停止，不重置接收机、不自动恢复出厂。

`h743_app_b::run` 持续拥有主机 USART1 PB14/PB15、460800 和 BootEnter 服务。
每个恢复 hook 最多读取一个传感器字节、写一个字节、解析一个配置项；不忙等。
TX 必须在 100ms 内达到真实 TC，查询响应期限为 TC 后 500ms，换速 UE/ACK 总期限
100ms；VALSET 达到 TC 后等待 200ms，再将 MCU B 侧切到 115200。
总实验期限 20s，50us hook 门限不变。TX 未完成时终态保留缓冲与外设所有权。
这些有限工作量和 host harness 不能证明实板时限，仍需实机核对暂停位和维护回程。

HELLO 临时 build 后缀例如 `Brec DONE W1 A0 N0 L7 G7 E0 Qd`：
`W` 为持久写请求次数（0/1），`A/N` 为 VALSET ACK/NAK 诊断，`L` 和 `G`
分别为目标三层完整读回、守护三层不变的位掩码（bit0 RAM、bit1 BBR、bit2 Flash）。
`SKIP W0 L7 G7` 表示原配置已合格；`DONE W1 L7 G7` 才表示本次写后核对完成。
`E` 是十六进制原因：0正常、1换速超时、2TX/TC超时、3查询超时、4NAK、5格式、
6目标读回不符、7守护项改变、8RX中断、9时钟倒退、a总期限、bUART1读回线速矛盾。
`Q` 为查询位置，0..5 对应写前 RAM目标/守护、BBR目标/守护、Flash目标/守护，
8..d 对应相同顺序的写后查询。失败不保留 L/G 成功资格；不在现有 kind14 中塞入
不属于其 keygroup 的恢复字段。完成/失败后只持续维护和报告，不再发送模块命令。

本节依据 [u-blox F9 HPG1.32 接口说明 UBX-22008968 R01](https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.32_InterfaceDescription_UBX-22008968.pdf)
第 95–97、250、261–262、267、270–272 页。历史 21 项流程及其旧硬件结果保留如下。

## 2026-11-05上线结果

首次配对APP_A为`h743-collector-slots-v4-20261105`，之后已升级为删除CAN的
`h743-collector-no-can-v5-20261105`，B配置策略保持不变。A为HPG1.51，UART1=115200、
UART2=460800；更换的B为HPG1.32，初始两UART均38400。已修复实际发现的
DMA异步中止未完成、暂时BUSY被锁死及不支持的USART时钟查询API问题。

本次B的启动MON-COMMS单次探测仍超时，MCU初始化器实际持久写次数为0。
它在115200只查询一次，未收到MON便尝试38400，不能把正常PVT当作该检查成功；
这项策略限制保留，不将正常采集后的角色证明当作启动初始化完成。

按用户允许的主机一次性配置路径，经USB只读诊断与GPIO source11的实际UID
诊断映射确认目标后，主机只对B发送一次固定21键、layers7的CFG-VALSET。
收到ACK且RAM、BBR、FLASH三层全部精确匹配；UART2=460800，RATE=1000ms/NAV1，
其余范围见下表。UID仅用于这次USB目标诊断，运行准入仍由GPIO source10/11绑定。
A未被该工具打开或改写，未复位接收机、未擦写MCU Flash。

之后90秒只读窗口中A/B各新增89个PVT、B原始RELPOS新增90，串口错误/重启
均无新增，NTRIP向A物理发送完成新增468。原始hAcc、载波状态、基线和heading
仍是接收机观测，不能据此宣称已验证整车精度、安装方向或物理时间误差界。
证据保存在统一根目录`.runtime/evidence/deployment-20261105/gnss/`，
其中`b-persistent-attempt-01/receipt.json`为三层写回证据，
`after-host-persistent/host-commissioning.json`为现场验收聚合结果。

## 执行与持久化

1. 通过 A 的既有 115200 链路，只读查询 RATE-MEAS、RATE-NAV、RATE-TIMEREF
   及 UART2 波特率。仅接纳 MEAS=100..1000ms、NAV=1、TIMEREF=0..4，
   UART2 波特率为 38400/115200/230400/460800。超范围或无响应明确失败，不写 A。
2. 固定 B 链路先以 115200 轮询 MON-COMMS；无响应时只切换一次至新板默认
   38400，再查询一次。MON 结构、保留位、端口重复和 UART1 `0x0100` 存在性
   必须合格；新固件若明确报告 UART2 输出端口，则与接线矛盾而拒绝。
   这是物理接线约束配合通信检查，不把“表中含 UART1”冒充动态端口身份证明。
3. 分别读取 B 的 RAM、BBR、FLASH 固定 21 项配置。三层均完全一致时跳过写入。
   首次持久层缺项/无该 keyset 的 NAK 视为尚未初始化；异常 RAM 或格式损坏失败。
4. 必要时只发一次 CFG-VALSET（version0、layers=7，RAM+BBR+FLASH），保存下面
   的固定配置。物理 TC 完成后等待 200ms，然后把 MCU 侧 B 恢复为 115200。
   波特率改变可能丢失 ACK；缺 ACK 不重写 FLASH。有限窗口内 ACK 仅作诊断，
   NAK 明确失败。
5. 以 115200 逐项读回 RAM、BBR、FLASH。三层完整且一致才完成。写后 NAK、
   缺项或不一致均失败，不重复持久化、不复位接收机、不扩大权限或自动恢复出厂。

每次模块初始化最多一次持久化请求。成功后的重复 `service()` 不产生 I/O；
再次启动模块先检查三层，已持久化的合格接收机不会重复擦写 FLASH。
持续反复调用 `init()` 会重新开始检查，调用方不得将其作为失败重试循环。

## 固定配置范围

| 配置 | 结果 |
|---|---|
| UART1 波特率、使能 | 115200、使能 |
| UART1 UBX/RTCM3 输入、UBX 输出 | 开启 |
| UART1 NMEA/RTCM3 输出 | 关闭 |
| UART2 波特率 | 复制 A 的 UART2 实际读回 |
| UART2 使能、RTCM3 输入 | 开启 |
| UART2 RTCM3 输出 | 关闭 |
| TMODE-MODE | 0，关闭固定基站/测量定位模式 |
| NAV-PVT、NAV-RELPOSNED UART1 | 每导航历元输出 |
| 4072.0 与 4072.1 UART1/UART2 | 输出率为 0 |
| RATE-MEAS/NAV/TIMEREF | 复制 A 的实际读回 |

不写 A、不写 PPS/TP5、卫星信号、安装角或融合参数。仅配置 rover 不保证收到
有效的A→B RTCM，也不保证双天线Fixed、基线或航向质量；接收器原始质量按原样转发，由主机融合独立接纳。

## 所有权、预算和诊断

模块使用固定不超过 512B 状态、160B 持久 TX 缓冲；21 项 VALSET 为 125B，
38400/8N1 纯串行占线约 32.6ms，115200 约 10.9ms。RAM/BBR/FLASH 的每个
VALGET 请求 96B，典型完整响应 125B。每次 `service()` 最多发一条请求，
响应期限 500ms、TX 期限 100ms、整体执行期限 8s；迟到不追赶补发。
这些是软件期限和线速计算，不是 HAL、ISR、接收机内部保存或整车最坏时延保证。

初始化执行期间调用方必须暂停正常 relay/time-config 的发送和读回关联，仍维持
传感器输入、原始观测及独立时钟/健康报告。所有 GNSS TC/Abort 完成先交
`gnss_b_rover_tx_complete()`，返回 0 才交原 TX owner。ISR 只发布完成标量。
禁止在缓冲仍由硬件拥有时改写 TX 内容、切波特率或开始另一发送者。
接收错误/epoch 变化撤销本次配置快照，波特率切换则由回调显式中断并重建 B RX。

波特率回调为主循环异步三态接口，不得阻塞等 ACK、停止 A、调整 IRQ 或调用
有长等待的初始化流程。超时恢复也必须调用回调：软件记录的 115200 不代表
未完成的硬件切换已经恢复。失败保存 `baud_unresolved`；没有真实 TC/Abort
完成则保留 `tx_active`/STALLED。`blocked()` 为真时不得释放被锁定的物理源发送者。
生产集成用 `gnss_b_normal_source_available()` 独立判断A/B：失败终态只锁住B时，
A的授时配置、读回及TX guard继续运行；初始化仍占用A的物理TX时，A也必须等待真实完成。
外部RTCM只以GPIO固定的A为目标，A的配置证明、源/目标epoch、nonce及物理TX所有权
继续门控该路由；B的缺失、重启或rover配置读回未就绪只影响B诊断，不撤销健康A的改正转发。
这避免B临时故障反过来切断A绝对RTK；从不允许将外部RTCM改投B。

可读取模块状态中的 `state`、`reason`、`write_attempts`、`write_ack/write_nak`、
`skipped_write`、`ram_verified/bbr_verified/flash_verified`、`baud_unresolved`。
当前生产主程序的全局 `gnss_b_rover_initialization` 保留这些调试可读字段；
`gnss_b_uart_baud` 保存硬件切速适配状态。现有1Hz HELLO的 `capabilities` 高位
复用为动态诊断：bit8=本布局存在，bits16..19=初始化state，20..23=reason，
24..27=切速state，28..31=切速reason。bit0仍为原host RX-DMA能力，bit1保留collector-only声明。
APP_B临时维护程序不冒充collector，不因复用维护代码而报告bit1。
这些高位是会变化的运行状态，不能视作静态能力或会话身份；未新增消息种类或改变容量。
配套主机将其解码到 `hello.gnss_b_initialization`，原整数仍保留。

| 终态 | 含义 |
|---|---|
| DONE=12 | 三层配置已读回一致，或原有三层已合格而跳过写入 |
| FAILED=13 | 本次失败，无自动重试；检查 reason 与 blocked |
| STALLED=14 | TX/Abort 未完成，保持缓冲所有权并阻断后续 TX |

`reason`：0 成功，1 超时，2 NAK，3 格式错误，4 读回不符，5 A 配置超出支持范围，
6 TX 失败，7 波特率未确认，8 时钟倒退，9 输入 epoch 中断，10 接收机端口与接线矛盾。
切速state：0 IDLE，1 RX_WAIT，2 DISABLED_WAIT，3 ENABLED_WAIT，4 FAILED；
切速reason：0 正常，1 100ms总期限超时，2 时钟倒退，3 RX abort失败，4 BRR配置失败，
5 RX DMA重启失败，6 非法参数。普通缺B或配置读回失败会恢复115200再放行正常发现；
硬件DMA/UE ACK等未确认时明确保留FAILED/blocked，禁止猜测硬件已空闲。
未通过实际调用和读回时，不得把编译成功或离线回归称为已初始化实机。

## 离线验证与资料

生产 C 回归 `test_gnss_b_rover_init` 覆盖已有配置不写、新板 38400 引导、
ACK 丢失/TC 后迟到 ACK/NAK、RAM/BBR/FLASH 不一致、缺设备、错误源/端口、
损坏 MON、epoch 中断、时钟倒退、TX/Abort 停滞及异步波特率失败。
普通构建和 ASan/UBSan 构建均通过；硬件引导、持久化掉电复验和目标板时序未验证。

依据：[u-blox F9 HPG1.32 接口说明 UBX-22008968 R01](https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.32_InterfaceDescription_UBX-22008968.pdf)
的 CFG-VALGET/VALSET、MON-COMMS 与配置 key 表。HPG1.32 的 MON-COMMS
只文档化 `txErrors` 低两位，不能强制要求新版固件的 `outputPort` 位存在；
UART1/UART2 默认波特率均为 38400。两机导航速率相同的要求见
[ZED-F9P 集成手册](https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf)
的 moving-base 章节。
