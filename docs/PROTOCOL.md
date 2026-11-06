# MCU 输出与调试接口

## 当前生产源码：采集转发（2026-11-05已部署无CAN的v5）

当前H743只采集转发：GNSS_PVT kind16（A/B各5Hz）、RAW_IMU kind17（100Hz）、
物理RAW_WHEEL kind18（20Hz）和独立CLOCK_REF kind12（20Hz），另保留健康诊断与
配置/NTRIP/时钟事务。导航pipeline、gyro observer、DR、轮速选择及融合输出均不运行。
kind2/3/4/5/13/15/POSE不再生产，也没有融合CAN或失败fallback。
当前collector的HELLO `init_status=0`：H743 CAN已移除，不再报告旧CAN启动1/2。该字段不作为
GNSS、IMU、物理ADC轮速或时间资格，原始健康与B初始化诊断仍各自报告；APP_B沿用其独立维护位语义。

完整当前契约以[RAW_COLLECTOR.md](RAW_COLLECTOR.md)为准；下文按日期保留的融合任务、
LOC配对、历史发布与旧预算说明只适用于此前版本，不能据此恢复当前已停的生产路径。

## Google Protobuf v3外层与历史接口

唯一公共协议源是主仓库 `protocol/h743/v3/h743.proto`。从本独立工程到主仓库的
当前可访问路径为 `/home/nvidia/Intelligent-Autonomous-Vehicle/yinxicar-tree-support-main/protocol/h743/v3/h743.proto`。
该文件定义标准 proto2 required 字段、枚举和四类 InputTime；不再以 schema.json 或 C struct 为权威。
生成的 `App/protocol/{wire_schema_generated.h,wire_pb_codec.h,c,h743.pb.h,c}` 和
原版 nanopb0.4.9.1 runtime 随源码交付，正式构建不依赖外部工作区或在线生成。
相关 producer 在 `Core/Src/main.c`、`App/runtime/telemetry_v3.c`，外层编解码在
`App/protocol/wire_v3.c`，串口单一接收者与会话在 main.c/wire_session.c。
USART1 只使用 v3 Google Protobuf payload，不识别历史文本或固定布局 payload，不做 fallback。
GNSS USART2/3正常采集使用接收器UBX/115200，IMU USART6保持厂商二进制/115200。
B的一次性初始化允许在固定USART3线上暂时探测38400，配置和读回后恢复115200，详见B初始化文档。

普通帧头30B，依次是 version u8=3、kind u8、完整 boot/session nonce[16]、
per-kind generation-attempt sequence u32、extended TIM2 report-created clock_us u64。
事务kind240..246、248..250头22B，共享前四项并省略 clock_us；普通 kind247 STATUS 仍30B。
probe request/reply 的 seq 都是 request ID，relay初始OPEN/CLOSE为0、OPEN heartbeat使用非零单调ID、RTCM frameID从1起。
帧长由 COBS 分隔符决定，未携带重复 length；头和 Google Protobuf payload 后追加
CRC32C(4B LE)，整体COBS并以零分隔。raw容量768B、wire容量774B，所有字段逐项编码。
原始浮点精度保留，NaN表示无数值；明确valid位、required presence、允许范围分别校验。
未知/重复字段、缺required、非规范varint、无穷值、非法枚举、错误bytes长度等失败拒绝。

当前观测周期与相位见上述采集契约；CLOCK_REF已独立20Hz，不再依赖融合pose或LOC。
HELLO及真实接收器/运行时健康诊断1Hz；旧融合kind仅保留schema用于历史解码。
所有报告序列在编码/准入前消耗，队满也可被对端识别为缺失。POSE kind11未启用。

HELLO含UID、build、线速和时钟来源。
HELLO capabilities bit0=主机RX DMA、bit1=collector-only；当前固件低两位为3或2，
完整uint32还含B初始化动态诊断高位。主机必须按bit1掩码
核对bit1，不能把旧融合固件仅因桥接进程处于raw-only模式就声明为collector-only。
完整128bit随机nonce来自最多10ms、带轮询次数上限的硬件RNG；失败boot_valid=0，
不使用UID/tick伪造随机值，也不停止采集。counter epoch改变时
nonce旋转、待发帧清除，保留已经物理在途的一帧；旧完成不能满足新会话门控。
新HELLO随后CLOCK_REF都必须HAL物理发送完成，才接纳probe。重复nonce/旧seq不续期。
2026-11-04起HELLO.capabilities bit8声明B初始化动态诊断布局：bits16..19为
initializer state，20..23为initializer reason，24..27为baud adapter state，28..31为
baud reason；bit0保持host RX-DMA能力，bit1保留collector-only。这些高位随运行变化，不作session/boot变化依据。
主机解码为hello.gnss_b_initialization；枚举与失败所有权见[B初始化](GNSS_B_ROVER_INIT.md)。

PROBE_REQ kind240无payload，host nonce在头中，固定28B wire；其余主机输入仅限下述授时/改正及BOOT_ENTER维护事务，
不提供车辆控制或任意GNSS命令转发。
PROBE_REPLY kind241头携MCU nonce和原request ID；标准PB required字段为 echo_nonce[16]、
fixed64 m2_tick_us、uint32 m3_delta_us(0..200000)。m2是完整合法请求主循环解析完成时刻；
m3在队首读取TIM2，reply以m3-m2表示，解码加法须检查溢出。reply最大59B，回合最大87B。
初次准入预留delta最大值的59B信用，队首重算真实delta、PB、CRC、COBS后才HAL TX IT。
这不是物理首bit的时间戳：编码、HAL、中断、USB、调度和链路不对称误差仍在预算内；
不因短帧或半RTT声称已验证亚毫秒同步。回复内部attempt计数保留，不把request ID当普通流seq。

USART1 RX为1024B循环DMA，单主循环最多64B；输入至多126个非分隔符字节（最大127B fragment），
超限丢弃至零。健康1ms poll可分两三轮消费一帧，帧处理总跨度不是UART idle timeout。
8ms及以上真实poll缺口、覆写、错误都丢弃歧义DMA并重同步；不能把容量当作任意停顿无丢失证明。
同host nonce probe请求号必须前进，准入至少450ms；relay单fragment信用stop-and-wait，超时不算完成。
仅异步RX abort/restart，恢复尝试100ms，不阻断TX，不在ISR解析或编码。
TX维持4×1280B、2048B信用、90000B/s准入及既有961B预留；150ms队列过期、200ms在途超时。
probe只插在实际inflight之后，不抢占、不扩大队列。full/stale/rate/error各有累计计数。
错相/正常负载的仿真无drop不代表所有相位无drop；ClockRef/probe碰撞、CPU停顿可丢帧，
资格不能因失败重试或重复帧延长。真正软件/IRQ/链路WCET与在线负载仍待目标硬件验收。

## GNSS PPS、融合事件和资格

同源前接收机A（MCU USART2 PA02/PA03）PPS接PA15，TIM2 1MHz扩展64位自由运行。
HAL tick只管既有控制/接收过期，绝不被GNSS/UTC调整；两域初始原点不同，不互代。
CLOCK_REF与TIMED_STATE分别表达时钟映射和确切融合评估事件/已消费输入身份。
CLOCK_REF的state变化（包括同epoch的FAULT→ACQUIRING）及真实source/映射语义变化须推进map_sequence；
相同state的PPS计数、reason字段等纯诊断刷新不推进序号、不续旧映射期限；显式invalidate仍按原因及
保留证据的原撤销规则推进epoch与序号。序号递增跳过0；uint64耗尽后的本地回绕
不构成同boot/counter下的主机恢复合同，主机仍拒绝序号倒退，须建立新域，不放宽source/state/anchor校验。
真实整秒seed建立TAI/UTC映射后，当前生产投影输出ESTIMATE(1)，总误差与rate未知标志仍保持未知；
无合格映射输出UNKNOWN(0)。PPS、整数锁定、qErr或名义TP5不构成物理总误差证据；当前投影无已审计
总误差证明输入，故不输出TOTAL_BOUND(3)，也不伪造uncertainty/rate bound标志。
TIM-TP flags的bit4 qErrInvalid只撤销qErr数值资格，与bit5 TpNotLocked独立；
qErr未知不撤同源UTC/lock cohort的整数秒支持，TpNotLocked仍立即拒绝并撤销授时资格。
依据为[u-blox F9 HPG1.50接口说明](https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.50_InterfaceDescription_UBXDOC-963802114-12815.pdf)
UBXDOC-963802114-12815 R01 §3.19.2 p209；TIMEPULSE0的同源A/1Hz/TP5证据仍须合格，
raw_qerr保留但qerr_valid=false，总物理误差界仍未知。
IMU只有packet-validation时间；ADC为采样区间估算；CAN为合法报文接收；均不冒充已验证原始采样。
ADC样本计数64位并跨uint32回绕；区间末端不超过真实DMA接收；时间域断裂立即撤旧引用。
已知GNSS测量历元用64条/最大500ms运动历史补偿，越界、未来和未观测缺口拒绝，
不把已知旧事件重新解释为当前接收；重复观测不刷新已消费引用。

GNSS配置使用原sole UBX reader与USART2非阻塞TX IT，192B持久buffer、一次在途、ACK+精确RAM读回。
默认先发送8B MON-COMMS poll，在同A/同source epoch/500ms内严格校验version0、完整8+nPorts×40长度
和outputPort：2=receiver UART1、3=UART2，再执行对应端口VALGET→必要RAM VALSET→ACK→全表读回。
HPG1.32未定义outputPort；高位为0时，须在MON列表见到UART1 portId=0x0100，
再依据PA2/PA3至receiver UART1的固定接线选择UART1，port_evidence_kind=GPIO_UART1(3)，
不把该接线依据伪装成MON输出端口见证；后继精确RAM读回仍独立验证TX事务。
MON只见证端口，后继exact-keyset CFG读回才证TX路径；不以MCU USART2推receiver UART2。
不支持/非法/超时均不猜端口。MON/VALGET/VALSET ACK响应超时撤销资格，等待至少2s且旧TX真实完成后，
每轮最多启动一个新MON，再完整执行端口证明与exact RAM审计；重复丢失按响应期限加退避分轮恢复，
不在单次热路径内循环等待或重发，不接受退避期间的旧MON/ACK来恢复资格。响应期限仍为500ms，
旧ACK隔离仍不少于2s。明确NAK、readback/rate/clock故障及不支持的端口不自动忙重试，保持资格无效；
须由后续新source epoch、外部明确端口证据或重新初始化触发相应状态恢复，仍须重新通过完整读回。
stream epoch改变撤port与D，稳定2s且旧TX完成后在新epoch发现；其响应超时遵循同一有限退避流程。
192B TX buffer始终保持到真实完成，时限到达不能直接复用。
不改导航频率/baud，不写Flash；GNSS TIMEGPS/TIMELS/TIMTP同源完整性独立校验。
配置READY与授时READY分开。5s低频RAM读回后追加只读CFG-TP5 idx0，交叉验证同source/configepoch的
GPS grid、1Hz、极性及USER/ANT/RF signed delay，绝对值和≤1ms才给名义phase proof；两份读回均6s新鲜，
正常审计刷新不撤旧一致proof，明确变化/NAK/timeout立即撤并推进configepoch。名义配置不代表物理误差界。

COARSE_UTC_SEED kind242最大61B，PB为echo_host_nonce[16]、UTC下界sfixed64纳秒、width<1s；
数学floor(L)==floor(L+width)，端点不溢出，UTC不得早于GPSepoch。头携当前完整MCU bootnonce及成功probe ID。
主机依独立新鲜NTP因果包络构造UTC(m2)闭区间；MCU仅使用真实HAL已完成reply的单槽账本，绑定m2、
hostnonce、counter/source/configepoch。一次消费，m2起1.5s过期；新probe不覆盖核心pending seed，重复不续期。

核心保存三个连续PA15硬捕获，要求两个实际周期各900000..1100000us、无缺计数/overcapture；m2严格位于
后两个capture之间且在实际周期1/4..3/4中段。same-source TIMEGPS/PVT/TIMELS/TIMTP完整UTC/lock cohort
与phase proof均新鲜且正常leap，才把前沿标UTC=N、后沿标N+1；seed成功严格推进reference/mapping epoch。
此后连续PPS独立逐秒计数，迟到TIMTP只按绝对标签核验，不再凭到达时机猜下一个PPS或虚构交付D。
旧/重复GPS、TIMTP、TIMELS不续期；健康GPS/PVT交错保留上个完整cohort至其原期限，显式无效立即撤。
失锁、leap、配置/source/counter变化或支持过期都撤资格。NTP仅用于整秒消歧，不当PPS微秒精度或总误差界。
未取得合格seed时保持ACQUIRING/INTEGER_AMBIGUOUS、TAI/UTC/integer false；原有导航仍按降级策略运行。
从未见PPS时保持UNSYNCED，不把未获取信号误报成已丢失的授时锁定。
失锁在MCU立即撤tai/utc、推进reference/mapping epoch；下一个新评估状态携新epoch/无效位，
不等1Hz诊断才失效。主机未收到新信息前只能依已有valid_until到期，不声称远端故障零延迟传播。
时钟/输入的总误差界仍未知时，采集可保留原数据，融合资格须明确未知/不可用。

## GNSS改正中继

Jetson不直连接收器；主机NTRIP仅通过H743唯一USART1 owner递交完整RTCM。kind243 OPEN含完整relaynonce、
expected UID、target_epoch；244为≤64B分片/整帧≤1029B，245 ACK，246原始接收器GGA，247 STATUS，248 CLOSE。
全部帧头保留完整MCU bootnonce，relaynonce位于PB，不能与主机probe nonce或接收器UID混用。
双方只用公开source_id10=A/USART2、11=B/USART3；receiver_uart1/2是接收器自身端口的独立命名空间。
2026-11-04起A/B由GPIO线路绑定：A=PA2 TX/PA3 RX、USART2、source10，固定moving base/NTRIP目标；
B=PB10 TX/PB11 RX、USART3、source11，固定rover。两板host接线均为receiver UART1，
receiver UART2承担A至B的moving RTCM链路。MON-COMMS/exact VALGET只读证明通信配置；
SEC-UNIQID为可选诊断，超时、格式不支持、全零、重复、更换均不阻断配置证明。
不按UID分配角色，也不允许因输出角色调换而把NTRIP转发至B。两路host端必须115200/UBX输入输出，
A还须RTCM输入、UART2 RTCM输出及4072.0 rate>0，B的4072.0 rate必须为0。
MON必须含UART1条目且无TX错误、重复条目或非法长度；outputPort为0或2可接纳，
显式UART2输出与固定接线冲突时拒绝；随后精确读取UART1配置。
STATUS总2Hz轮询两源，每源1Hz；GGA1Hz。receiver_uid/target_uid保留诊断，允许全零；
proof_flags bit0只表示非零UID存在，bit1独立表示配置证明，role按新鲜GPIO配置证明取1(A)或2(B)。
OPEN/heartbeat中的expected_uid仍为必需5字节兼容字段，内容不参与准入；路由由source/epoch/session决定。
只读证明审计每3s启动，单poll响应期限500ms；响应超时后至少250ms退避再从SEC-UNIQID开始，
每次service最多启动一个TX。单次poll丢失只保留原exact proof至原verified_us起6s截止，
超时、重试及重复帧均不更新该时间；持续无新证明必撤ready。非法MON/CFG回应、端口变化、stream变化或TX故障
仍立即撤销，不能靠退避保留；恢复须重新完整证明双源端口/角色，不以PVT、RTK或定位有效为前提。
可选SEC轮询超时后推进至MON/CFG；不会因SEC缺失永久重新从SEC开始。
GGA取目标原始PVT及其iTOW/接收时刻/source/configuration_sequence；无效使用false+empty原子撤销，绝不取融合LOC。

64B单片stop-and-wait信用，单1029B槽、增量CRC24Q；完整长度/CRC合格才开始GNSS UART IT，不插入UBX拆断RTCM。
GNSS配置、发现、RTCM共用单TX writer；已有在途RTCM串行化1029B@115200名义89.323ms（不含IRQ暂停），
配置仅等待其结束后才开始计TX期限，融合/传感器读入不等待。
只读discovery poll真实TC后，等待其RX响应期间允许独立完整RTCM使用TX；
下一UBX query仍等待当前响应结束，且已有真实TX/config_busy/stalled门控保留。
无响应时不占用空闲TX，不改变500ms响应、原1s RTCM TTL、3s审计和6s proof截止；
审计query仍先于下一RTCM，不能用连续改正流量饿死身份审计。RX错误不等于TX终止，不能释放HAL仍读的buffer；
超时仅有界请求非阻塞abort，真实TC/AbortTransmitCplt才释放，纯IT同步abort回调亦受pending门控。
ACK UART_COMPLETE仅真实TC，不等同接收器已接受改正、Fixed或融合采纳；保留首fragment不可变nonce/epoch/id，
counter/boot变化不得把旧TC重贴新boot。ACK走普通队列，probe是唯一urgent，队满保持一条latest ACK有界重试。

OPEN必须匹配当前target_epoch；关闭/故障退休推进epoch，旧OPEN不能重开；same OPEN/fragment重复幂等不延帧TTL。
会话3s无有效前进片段、同会话TC或新序号heartbeat则关闭。host在空闲时每1s发送同nonce/targetepoch的OPEN heartbeat（非零单调ID），严格更新的ID才续租；重复只ACK不续租，旧ID/退休nonce拒绝，ID不回绕。它证明host活性，不证明RTCM接收或采用，不改变帧1sTTL/6s配置proof。重复/错包不续租，避免主机崩溃后永久BUSY；新客户端读取新STATUS，
用全新relaynonce重开。在途关闭不提前释放buffer，后续TC只属于原会话。STATUS累计TX诊断属于整个relay路径，
两源行不能相加或代替exact frame TC ACK；configuration_sequence正常审计刷新不重开会话。

离线与发布工件在主工作区 `project_workspace/time_alignment_20261023/firmware-timecore/resume/`。
最终生产C正常/ASan/UBSan、Google PB跨语言golden、真实四槽碰撞、127B生产RX分批/歧义丢弃、TX生命周期、
ARM map/stack/hash分别保留，以最终HANDOFF与manifest为准；本源码包未自行执行烧录或车辆服务动作。
业务数值/坐标的下述说明继续适用；旧文本拼接/兼容说明仅为历史记录，不是v3接收路径。

## 业务接口

USART1 使用 1000000 baud、8N1（2026-10-23用户授权，只调整主机输出端；GNSS/IMU仍115200），LOCALIZATION 保持原有完整 23 字段和 20 Hz 标称周期。heading 为北零顺时针度数，speed 为带符号纵向 m/s；x/y 为启动时首次合格 GNSS 原点的 ENU 米坐标。内部 yaw 使用相同北零顺时针定义的弧度，速度向量为 ENU 东/北。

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

WHEEL、HEADING_FUSION 为 20 Hz（2026-10-23用户授权）；F9P_DIAG、RTK_DIAG、DUAL_GNSS、NAV_DIAG、RUNTIME_DIAG 各 1 Hz，并错开发送。低优先级诊断受带宽门控，可丢弃；LOCALIZATION 保留字节信用和队列槽。输出均是真实 CRLF；兼容接收器仍可接收历史字面 `\\r\\n`。

静止约束由新鲜轮速与 IMU 共同确认：低速/低角速度持续 2 秒后保持独立位置参考，GNSS 噪声不直接重锚。设 noise_gate=3×hypot(参考 hAcc, 当前 hAcc)，持续三次新观测超过 max(0.5m, noise_gate)，或单次超过 max(3m, 2×noise_gate) 时标记降级；2026-10-18版以最近接纳GNSS与期间轮速位移检查运动一致性，静止保持使用独立参考，不能把无限期累积DR当真值来否决漂移纠正。移动超过 0.08m/s 或角速度 0.08rad/s 持续 100ms 后退出；传感器失效立即退出静止判断。恢复观测仍按新历元确认。阈值是软件行为策略，不是已标定精度。空间参考可保持很久，dr_age 变大；正常持续 GNSS 辅助时 aiding_age 仍保持新鲜，避免误触发 DR 超期。

## 新诊断

`NAV_DIAG`：`source` 为 0 无位置/1 GNSS/2 DR；dr、continuous、aligned、origin_valid、origin_lat/lon、dr_age（空间锚点年龄，ms）、aiding_age（最后接受 GNSS 辅助年龄，ms）、dr_distance(m)、limit、recovery、gnss_reject、heading_reject、time_gap、reanchors，以及各输入年龄。`alignment_source` 为 0 未初始化、1 双天线、2 行驶 course、3 IMU provisional。`heading_reliable` 标记是否已用绝对参考对准；`estimate_flags` 位 1/2/4/8/16 分别表示已有地理坐标/本地坐标/航向/速度/最后 GNSS hAcc 数值，31 表示五类均有估计。2026-10-18正式固件的 `accuracy_current` 固定0，hAcc不作为融合误差；旧版该字段曾反映辅助是否新鲜。年龄 UINT32_MAX 表示该量当前不可用；原始输入健康与实际融合选中源分别查看，不能把驱动持续收字节当成有效观测。

`RUNTIME_DIAG`：protocol=2、build、debug_build、累计 tx_ok/full/stale/rate/invalid/error、tx_age_max(ms)、fusion/wheel/loc/report 跳周期、rx_budget、rx_overrun、loop_us_max、fusion_us_max。DWT 最大耗时包含中断抢占；SWD 连接可能重置 CYCCNT，和 SysTick 不一致的样本丢弃并累计 dwt_invalid；仅为运行样本统计，不是最坏时延证明。运行期 UART 为 IT 异步发送，启动标记仍可使用有超时的阻塞发送。

发送队列四槽，每槽最大 1280B，待发送超过 150ms 丢弃；发送超 200ms 中止。总字节准入限为 90000B/s（1000000/8N1理论链路100000B/s的90%，由RUNTIME_UART_BAUD单常量派生），突发信用容量 2048B（独立于单帧1280B上限），诊断至少预留 512B 信用和一个槽给定位。软件优先权不代表硬件串口即时上线时间。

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

## 2026-10-23 PA15 GPS PPS捕获诊断（TIME_DIAG protocol=1）

现场用户确认GPS模块PPS输出接PA15。PA15使用AF1/TIM2_CH1上升沿输入捕获；
TIM2由当前APB1定时器时钟整分频至1MHz，自由运行32位CNT，不调整SysTick、
GNSS配置或任一时钟。初始化失败时timer_ready=0并继续既有导航输出。
source=gps_pps只表示现场声明的物理来源，不证明GPS锁定、UTC秒号或授时质量。
utc_valid固定0；本版本没有PPS与GNSS秒号映射，也没有MCU至Jetson精确授时。

TIME_DIAG每秒一次，固定21个key，逗号分隔、CRLF结束，最大宽度回归410B，
格式缓冲512B，沿用低优先队列/90000B/s门控、512B定位预留及150ms过期。
本帧本身可因队满/带宽丢弃，不能据未到帧推断PPS物理消失。
USART1按用户授权使用1000000baud/8N1，GNSS与IMU仍115200；主机须配套同步更新。

|字段|含义/单位|
|---|---|
|protocol|固定1|
|ts|快照时HAL_GetTick，uint32毫秒，约49.7天回绕|
|pps_count|本次模块初始化后已服务捕获次数，uint32模计数；overcapture时不能称完整物理边沿数|
|pps_tick_ms|最新捕获ISR读取HAL tick，毫秒；这是ISR时刻，不是硬件边沿锁存值|
|pps_capture_us|最新TIM2 CCR1锁存CNT，uint32微秒，约71.58分钟回绕；不是Unix/UTC|
|timer_now_us|同一快照的TIM2 CNT微秒，可与pps_capture_us作uint32模差|
|timer_hz|固定1000000；timer_ready=1时有效|
|pps_irq_delay_us|ISR读取CNT减CCR1的模差，微秒；不包含读取后开销，不是最坏延迟证明|
|pps_age_ms|快照HAL tick减pps_tick_ms；未见事件为UINT32_MAX，不含IRQ延迟，需同时检查硬件CNT年龄|
|period_ms/period_us|相邻已服务捕获的HAL tick差/CCR1差；首事件为0|
|period_valid|当前新鲜、timer_ready、相邻ms在900..1100且us在900000..1100000、无本次overcapture、前后IRQ延迟均不超过1500us|
|pps_seen|初始化后是否曾见捕获，与count回绕及新鲜度分开|
|pps_fresh|最新ISR年龄及硬件CNT年龄均不超过1500ms且timer_ready；超时锁存为0直到新捕获，计时回绕不能复活旧事件|
|overcapture|观察到CC1OF的服务次数，不能计数全部丢失边沿|
|period_reject|首次之后未通过周期判定的次数|
|timer_ready|捕获初始化/启动成功，不表示线缆信号存在|
|init_count|模块RAM初始化次数；MCU重启重新从1开始，不是全局唯一boot ID|
|capture_mode/source/utc_valid|固定tim2_ch1/gps_pps/0|

启动/模块重初始化清除旧事件和周期。首个事件可以fresh但period_valid=0，
后续一个正常间隔才建立period_valid。消失后首个事件恢复fresh，跨缺口周期拒绝；
下一正常间隔可恢复周期有效。H743_ALIVE、ts/count倒退及连接重建应撤销主机旧关联；
模计时正常回绕不等于重启，init_count不能独自辨识断电。没有采样的无限长时域
无法唯一辨识回绕与多次重启，主机不得在断线后沿用旧映射。

中断固定读取状态/CCR1/CNT/HAL tick并更新标量，无循环、格式化、I/O、堆、Flash写；
新TIM2 IRQ优先级6，原有IRQ优先级不改。主循环仅在固定标量快照期间屏蔽中断，
恢复后格式化，1Hz调度迟到跳周期、不追赶。IRQ与屏蔽窗口的真实WCET、超负载输入
及目标板电气捕获仍需实测。旧zed_f9p_pps_capture是无硬件调用的历史统计API；
新接线以TIME_DIAG为准。

## 2026-10-23 航向与轮速20Hz诊断快照

LOCALIZATION仍23字段/20Hz，融合及轮速选择算法仍100Hz。HEADING_FUSION每次
LOCALIZATION生成尝试产生一次，即20Hz；二者共用同一FusionPose，HEAD的ts严格等于
该次LOC的p.timestamp_ms。HEAD新增ts/seq，其他旧字段/方向/有效性含义保持。
WHEEL为20Hz，主循环50ms周期内15ms相位，和LOC/HEAD的0ms相位错开。
HEAD与WHEEL的seq均为uint32，初始0、按生成尝试递增（格式化失败或队列丢弃也消耗），
自然模回绕；MCU重启归0。WHEEL模块重新Init也归0；不能靠单字段判断全局唯一开机。

WHEEL新增五字段：ts为报告时HAL snapshot tick，seq为生成序号；selected_valid表示
既有轮速选择状态有效；有效时selected_ts=data.timestamp_ms，selected_age=(ts-selected_ts)
作uint32模差。selected_ts可能是物理轮速状态快照或CAN接收状态时标，不能冒称原始
轮脉冲/硬件采样时刻。无有效选中源时selected_ts/selected_age为UINT32_MAX且selected_valid=0；
若selected_valid=1，恰为UINT32_MAX的真实时标仍是合法回绕值。所有旧轮速/打滑门控保持。
两帧均不因升频创造新GNSS观测，原dual_age、有效位与GNSS真实更新频率保持。

沿用4×1280B队列、2048B突发信用、512B定位信用/槽位预留、150ms队列过期和200ms
在途超时，不扩大缓存、不改IRQ/主机调度。HOST必须逐原始诊断帧录制ts/seq，不能把
25Hz重复发布缓存当成MCU真实20Hz新事件。NAV_DIAG仍独立1Hz，其质量变化报告延迟
是另一个改进项，不能把HEAD/WHEEL升频视为已经解决。

HEADING/WHEEL格式化在主循环中运行，单次工作量有界；DWT loop_us_max覆盖诊断及
ISR抢占，fusion_us_max只覆盖融合调用，当前无每种formatter的独立WCET证据。1M历史
20秒链路测试不是本版本在线验收；联合相机/雷达/磁盘负载下需复核100Hz跳周期、
20Hz最大间隔、诊断seq、IRQ负载及实际串口收帧。格式化与HAL单次不可被软件预算
检查中断，不得用平均字节率或离线串口模型代替目标板时序验收。

CLOSE对最近退休nonce幂等，ACK保留原session targetepoch；重试不再次推进epoch，也不影响新nonce。host遇SESSION拒绝直接等新epoch，不向已退休会话再CLOSE。heartbeat正常1Hz最多59B请求+60B ACK=119B/s；沿既有普通事务队列与固定重试，不新增queue/buffer或阻塞。


只读配置审计 kind14（GNSS_CONFIG_AUDIT，公共源码 `yinxicar-tree-support-main/protocol/h743/v3/h743.proto`）按总1Hz轮转source10/11 × group0..7。各组独立source_epoch、status、age_ms、valid_mask和六个原始u32值；组5第六值为0。状态0 UNKNOWN、1 WAITING、2 READBACK、3 TIMEOUT、4 MALFORMED、5 TX_ERROR；仅READBACK有效位可用，未知age为UINT32_MAX。轮转16s不是接收机超时，host须同时保留readback age和报告到达age。无响应不推断unsupported。

查询只用RAM CFG-VALGET，一次一组，共享relay原CONTROL buffer/physical TC所有权；queued RTCM先于optional audit，等待audit RX不占TX。失败不改变ready proof、3s host lease或1s frame TTL。receiver UART2的组0与ready CFG同keyset，复用其原raw_cfg及原verified_us，防止无事务ID的重复VALGET被误当proof续期；其余迟到exact audit keyset也不续期。

kind14上限92 B/frame、1Hz即92 B/s；source10/epoch1/group0/READBACK/age20ms/values{115200,1,1,1,1,1}实测编码62 B/frame（PB payload26B）。这些是新增预算，不减少现有诊断频率。GNSS_RELAY_STATUS/GGA普通队列拒绝时保留当前period due，每5ms重试；周期被新周期替代计入status_skipped/gga_skipped，失败尝试计status_deferred/gga_deferred；source轮换与GGA有效状态仅在admit成功后更新。

## 2026-10-26 exact CLOCK_REF 与定位发送顺序

公共 UART 协议路径（工作区根目录）为
`yinxicar-tree-support-main/protocol/h743/v3/h743.proto`。本次不改变该协议或任何
Protobuf 字段：每代先输出完整标准 `CLOCK_REF` COBS 帧，再输出独立完整
`LOCALIZATION` 帧，随后是原 `TIMED_STATE`、`HEADING_FUSION` 帧。

100Hz 融合求值时同时冻结该 pose 引用的 CLOCK_REF 标量；20Hz 输出使用同一
求值 tick、counter/reference/mapping epoch 和 map_sequence 的精确副本。
不能用稍后的 live 映射替换旧 pose 引用，也不能仅以独立最新映射报告的成功入队
作为主机已有映射的证明。删除独立 live CLOCK_REF 报告，避免先推进主机映射序号
再发送旧 pose。冻结副本与当前来源/参考 epoch 不符或资格已撤销时，明确撤销该
sidecar 的 TAI/UTC，LOC 仍按原周期输出；下一融合求值可正常接管新参考。

CLOCK_REF 与 LOC 在同一物理 TX 槽中包含两个以 0 分隔的标准线帧，最大分别
231/133B、合计 364B。TIMED/HEAD 仍各占一个槽，整代固定最大 961B；四槽队列
和 2048B 突发信用不变，第 4 槽保留 urgent probe 的插入能力。定位信用预留为
961B，准入不足沿原有限待发/50ms 淘汰策略，不忙等、不积累历史代、不降低周期。
硬件发送失败不能发送该代孤立的 TIMED/HEAD 尾部。前缀槽 TC 成功后分别向 session
报告 CLOCK_REF 与 LOC 完成，不能把失败或未资格参考声明为已资格。

20Hz 最坏 schema 字节预算为 19,220B/s，比原三帧增加 4,620B/s；USART1 保持
1M/8N1、90,000B/s 准入。首槽最大物理占线 3.64ms，未超过既有 TIMED 最大
5.16ms 的单槽不可抢占占线；REF+LOC+TIMED 最大 8.8ms，仍须另计调度/IRQ/驱动
延迟与 probe 插入，不能当作实机最坏时延保证。RUNTIME tx_ok/错误/丢弃统计仍按
物理发送槽计数，首槽含两个线帧，不能据此推导线帧总数或录制无丢失。

冷启动无有效 IMU/GNSS/位置时，100Hz 管线仍发布带求值快照的 NO_SENSORS pose，
20Hz 仍携带未资格 CLOCK_REF；HELLO 与首个前缀 TC 可打开 probe/seed barrier，
不以 UTC 或位置先有效作为发送参考的前提。counter 重建仍清待发/排队旧代，
清冻结参考并轮换 boot 身份。离线与实板证据以对应 sync9 发布 HANDOFF 为准。


2026-10-26只读审计扩展保留原kind14的12个字段、总1Hz和92B最大帧。
新增group6值序为RATE-MEAS(ms)、RATE-NAV、RATE-TIMEREF、RTCM-DF003-OUT、
DF003-IN、DF003-IN-FILTER；对应U2/U2/E1/U2/U2/E1，读回后零扩展至既有u32。
新增group7值序为NAV-PVT UART1/UART2、NAV-RELPOSNED UART1/UART2、
RXM-RTCM UART1/UART2的现有输出率（六个U1），不修改任何接收机配置。
固定VALGET仍最多36B请求，新group6最多46B含UBX头校验的响应；既有单查询、
500ms响应期限、500ms组间/5s轮间调度和queued RTCM优先规则保持。
每接收机多两个固定RAM槽；共16个source/group报告槽按16秒轮转，主机最多缓存19秒，
readback新鲜门仍15秒，延长缓存不恢复过期读回资格。不启用RXM-RTCM输出；
输出率读回不能证明接收机已使用每条改正消息，也不能证明两机逐历元匹配。
官方key/类型依据为u-blox F9 HPG1.51接口说明UBXDOC-963802114-13124 R01
§6.9.11、§6.9.18与§6.9.20；moving-base相同measurement/navigation rate要求见
ZED-F9P Integration Manual UBX-18010802 R16 §3.1.5.6。


## 2026-10-26 固定1Hz航向原始观测

`HEADING_DIAG` kind15为独立1Hz普通诊断，28个required字段，不改变20Hz
HEADING_FUSION、LOCALIZATION或其它报告周期。固定相位为启动后125ms+1000n；
原报告225/325/425/525/625/725/825/925ms相位不变，轮速15+50n及LOC50n保持。
迟到沿runtime_due跳过过期期限，不追赶；仍每main循环最多一条普通诊断，
仅当原queue/credit/961B业务预留可接纳时生成，无新增线程/队列或DMA容量。

正常header保留boot、每kind报告seq及TIM2报告clock。payload的ts/raw_ts/euler_ts
独立HAL毫秒，不能与TIM2互代；pose_sequence和counter_epoch绑定真实融合评估，
imu_source_epoch/raw_sequence/euler_sequence保留原解析器身份。三个age_us仅在
对应flags下可从本帧header.clock_us精确还原TIM2验证/评估tick，UINT32_MAX未知；
报告时计数域已变、未来tick或age溢出时清对应时间位，不提升当前输入资格。
flags位0/1/2/3/4/5/6依次为评估时标有效、raw有效、Euler有效、raw接收时标有效、
Euler接收时标有效、静止航向保持、observer已校准；高位当前产生为0。

gyro XYZ为未经过静止策略/observer处理的rad/s，roll/pitch为原解码rad；
raw/applied_yaw_rate为北零顺时针正方向deg/s，turn_step为实际送heading传播的deg，
静止保持时可为0而rawgyro仍非0。raw/applied_turn两个double累计有效区间的原始/
observer校正后转角，是静止保持前积分，不跨输入gap、不含GNSS航向纠偏。
1Hz瞬时快照不等于完整100Hz原始采样；两个累计量可检验窗口实际积分。
scale/bias/updates/rejected/window_count/stable_intervals及calibrated是该评估末状态，
用于下一评估；与本评估实际applied rate/step分开。诊断不授予航向/时间/物理精度。

内部固定视图124B，标准Protobuf最大184B，normal header30+CRC4+COBS/delimiter
后最大220B，1Hz增量最多220B/s；真实小数/中等计数例约172B/frame。1M8N1新帧
物理占线最多2.20ms，已在途不能被probe抢占。MCU无预告probe预约门，host仅按LOC
接收age2..12ms选request；125ms正常位于相邻LOC相位中间，但迟到/IRQ可碰撞。
新帧低于原TIMED516B/5.16ms单帧上界，不增加原全局最大单在途字节界；确实增加
一次可能阻塞probe的事件。urgent仍排已在途之后，保持业务generation和原20ms
配对检查。实际HAL/IRQ/调度端到端上界不能由线速或软件模型推定。

主机仅保留一条latest heading_diag快照，且原始COBS经已有h743/time_frame队列
录制（容量32/500ms/每轮16条预算不增）；每帧保留完整boot/报告seq/tick与原始字节。
网页仅显示1Hz观测，不以新state_json接收时间给旧诊断续期；raw/Euler有效位表示
捕获评估时状态，不证明用户查看时100Hz输入仍新鲜。

GNSS观测接纳/position_corrections不等于输出空间估计已收敛。相对已接纳且经连续
运动传送参考的残差超过既有5m软件创新下限时，position_valid与absolute_position_valid
撤销，mode/source不标GNSS/FULL；最佳数值、接收机RTK、真实GNSS接纳和continuous
另行保留。5m不是测量精度或总物理误差界。位置target按100Hz以原strong/normal/weak
2/.5/.1m/s限速消费，每次最多10ms预算（.02/.005/.001m）、不追赶；原1500ms/
weak10s租期从真实接纳起，不因积分或缓存续命，断续/源epoch失效撤target。


## 原始 GNSS PVT（kind16，Jetson 显示融合）

新增独立A/B原始PVT快照，不复用MCU融合位置。每路5Hz快照，原历元seq不因重复报告推进；
椭球高、ENU速度、精度估计、解状态与失效撤销分别传输。总最大1680B/s，沿用原有界预算。
时间明确为软件报文验证事件，物理采样总误差界未知，不提升既有融合时间资格。
完整契约、恢复语义及实车配合项见 [原始GNSS主机融合](RAW_GNSS_HOST_FUSION.md)。

## 当前采集固件（2026-11-04）

正常main仅生产原始观测及独立时钟/健康诊断：RAW_IMU kind17为100Hz，RAW_WHEEL
kind18为20Hz，CLOCK_REF独立20Hz。已停止融合LOCALIZATION、HEADING_FUSION、
TIMED_STATE、NAV_DIAG、HEADING_DIAG及旧selected WHEEL生产；旧schema仅供历史解码。
原始字段、身份、超时和有界预算见[采集转发契约](RAW_COLLECTOR.md)。

## 2026-11-04 运行时返回分区 Bootloader

新增按需事务 kind249 `BOOT_ENTER_REQ` / kind250 `BOOT_ENTER_ACK`，使用现有
22B事务头、当前boot nonce、Protobuf required request_nonce16及真实ACK TC门控。
最大请求46B/回复48B，均小于既有127B主机输入上限，无新增DMA/队列。
返回通过一次性marker与系统复位完成；主机CLI经唯一串口owner的受限维护租约
接管并归还串口。完整会话、500ms期限、APP_B持续服务及预算见
[APP返回Bootloader](APP_BOOT_ENTRY.md)。旧固件不识别这两个kind，需要配套部署。
