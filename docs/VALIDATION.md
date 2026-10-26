> 2026-10-26当前源码已移除第二路 IMU 软件串口及专用测试；下表及12/12测试数仅记录2026-10-15历史实现，不表示当前仍保留该资源。
>
> 本页主体为2026-10-15历史烧录记录。2026-10-18正式版ins-764c4f056ab9已烧录读回并完成配套桥接切换，见[本轮实现、部署与验证](ADAPTIVE_NAVIGATION_20261018.md)，不得沿用历史在线结论。

# 2026-10-15 惯导修复与验证记录

本轮目标由用户明确为 MCU 内完成 GPS/惯导计算、降低主机计算负担；进一步要求停车初始化有航向，数据质量不足时仍尽力提供各项估计。用户已授权离线后烧录和调试故障注入，并确认车辆静止、驱动禁用、允许定位中断。

## 修复内容

| 路径 | 已实现行为 | 证据 |
|---|---|---|
| MCU 融合 | ENU 单次投影，北零顺时针航向，带符号轮速；100Hz 实际时间预测，不被重复 GNSS 缓存覆盖；双天线失锁保留对准偏置 | 四方向、转弯、倒车、角度周界与低频 GNSS 回归 |
| 初始化/退化 | 无双天线时以 IMU provisional 航向初始化；可靠行驶 course 可改善对准；保留已有推算/最后数值，独立报告质量，不把失锁标为 GNSS FIX | 静止全字段、弱/无 fix、有锚/无锚、超预算、数据缺口测试 |
| 静止约束 | 轮速/IMU 联合静止确认与退出滞回、独立参考点、GNSS 漂移/跳点检查；门限结合 hAcc，避免室内普通噪声反复触发亚米级误判 | 长时合成静止、慢漂、跳点、起步/倒车/转弯、8m hAcc 室内噪声 |
| 恢复 | 普通失锁三次同源新观测；断链远距离移动五次一致观测重锚；重复历元不累计；静止失锁也能恢复；原点保持 | 1km 断链、离群值、A/B 替代、静止恢复 |
| 时间 | tick=0、32位回绕、固定相位跳过旧期限；分别跟踪空间参考年龄 dr_age 与最后 GNSS 辅助年龄 aiding_age | 零时刻、回绕、过载无追赶、600s 静止辅助新鲜度 |
| GNSS | UBX 长度/CRC/合法性检查、有符号速度、RELPOS 0.1mm HP 缩放与溢出防护、失效立即门控、重复/乱序 iTOW 拒绝、255卫星 NAV-SAT 支持 | 实际帧构造、随机 200000 字节、GPS 周回卷、截断/非法恢复 |
| IMU | 各量独立新鲜度，NaN/异常四元数/Euler拒绝，部分帧过期恢复 | 生产驱动字节帧测试 |
| 轮速/CAN | 修正额外 2π 比例、倒车打滑差值与切换计数；DMA停止失效、脉冲停止后衰减估计；CAN 快照、中断屏蔽恢复、DLC边界、bus-off、新帧恢复、16帧中断预算 | 实际脉冲解码、完整 CAN 驱动 HAL mock、正反转/过期测试 |
| 硬件时钟 | PLL2统一配置 ADC 40MHz源/20MHz ADC、FDCAN 80MHz；CAN不重配运行中的ADC源；TIM3按实际APB时钟计算100kHz | 交叉构建与板上接收/运行；实际波形和ADC频率仍需仪器验收 |
| DMA/UART | NDTR=0回卷、pending TC快照、环溢出/长停顿失效、先复制后复查再解析；错误ISR只置位，主循环有限重试；发送异步、有界、过期/限带宽、定位预留槽和信用 | 队列/调度测试、源码审查、板上统计 |
| IMU2软串口 | 正确1.5/1bit采样、首位为1不挂死、错误/FIFO统计；其不参与融合，默认关闭以免约10万次/秒定时中断 | 全256字节、停止位错误、FIFO满/恢复、时钟分频组合测试 |
| 可追溯/调试 | 业务23字段保留；构建号、NAV/RUNTIME诊断；正式版无可写调试邮箱；调试版GNSS屏蔽最长60秒自动到期 | ELF符号、实际Flash读回、板上限时屏蔽 |

## 离线验证

- GNU ARM GCC 10.3.1、`-O2 -Wall -Wextra -Werror` 构建 ELF/HEX/BIN 成功；工具链只解包到 `/home/nvidia/h743_flash/toolchain/`，未安装替换系统工具。
- 主机 CMake/CTest：12/12 通过。正/反 IMU yaw 方向各65组融合场景；调试构建70组；包含静止稳定性与生产驱动串联回放。
- ASan/UBSan：12/12通过；最后调整 hAcc 静止门限后，相关融合/静止/回放5/5再次通过，其余未受影响模块已有通过证据。
- 实际 GNSS/IMU 字节→轮速→生产融合→生产文本回放：4212个姿态/协议行；现有主机真实 parser检查868条输出（535条DR、160条倒车）。低质量/DR 数值存在时，主机仍按 absolute_position_valid 拒绝提升为标准 GNSS FIX。
- 构建、测试与板上证据目录：`/home/nvidia/h743_flash/validation/20261015/`；`source-release-sha256.json` 对应源码和测试摘要，`release-build-id.txt` 为发布构建号。

命令示例：

```
make test BUILD=/home/nvidia/h743_flash/validation/20261015
make test-sanitize BUILD=/home/nvidia/h743_flash/validation/20261015
make TOOLBIN=/home/nvidia/h743_flash/toolchain/usr/bin BUILD=<独立固件目录> BUILD_ID=<发布号>
```

## 在线验证与回滚

原板完整2MiB Flash备份为 `board-before.bin`，SHA256：`c52033ee92d254a193067dbf9078ccfd49c566f367adef28308e7802e508a1ff`。启动向量/长度已检查。备份支持按0x08000000恢复，恢复仍须满足现场条件。

DAP UID：`07000001323476a7000331333937354ea5a5a5a597969908`，显式 target `stm32h743xx`。探针自动标签是NUCLEO-F103RB，不能据此选择F103；实际SWD读取确认H743。pyocd attach会报告一个非必要CoreSight组件探测FAULT，实际Flash读取/编程和运行可用。初次默认连接/不存在的verify子命令失败未被当作验证成功；后续使用attach及完整镜像读回比较。

最终发布构建号为 `ins-08a71619b497`。已统一整合另一会话的静止约束与测试；发布前后源码摘要核对一致。最终调试版和正式版均已烧录并完整读回 BIN 范围逐字节一致，最终留在板上的是正式版（debug_build=0），无可写故障注入邮箱。车辆服务保持 inactive，未发送底盘动作。

| 项目 | 最终实测结果 |
|---|---|
| 调试版静态记录 | 30秒、600帧 LOCALIZATION，设备间隔599个均为50ms；全部600帧有航向/速度，全部业务帧23字段完整 |
| 5秒软件屏蔽两路GNSS及双天线航向 | 中间96帧全部经纬度、本地坐标、高度、航向、速度和最后hAcc数值齐全；全部为有效DR、绝对定位标志为0；到期自动取消，GNSS经过恢复确认后重新接入 |
| 调试运行统计 | rx_overrun、tx_full/stale/rate/invalid/error及各任务skip均0；最大排队年龄36ms、主循环754µs、融合304µs |
| 正式版静态记录 | 30秒、600帧 LOCALIZATION，设备间隔599个均为50ms；600帧为GNSS辅助，航向/速度均有值；alignment_source=3、heading_reliable=0、estimate_flags=31，明确标记IMU临时航向 |
| 正式运行统计 | rx_overrun、tx_full/stale/rate/invalid/error及各任务skip均0；最大排队年龄34ms、主循环730µs、融合50µs |
| 主机USB完整定位行接收间隔 | 正式版599个样本：p50=49.069ms、p99=80.879ms、p99.9=81.008ms、max=81.025ms；调试版max=80.777ms。这是USB/软件接收时间，不是MCU采集到输出的纯延迟 |

完整原始记录为 `serial-debug-final.log`、`serial-production.log`，接收时间为同名 `.timing.jsonl`；分析在 `debug-final-summary.json`、`production-summary.json`；失锁断言在 `injection-final-result.json`。DWT与SysTick不一致样本丢弃计数调试版5次、正式版3次，与SWD调试连接相关，不纳入最大耗时。早期变体及受SWD计数重置影响的旧结果不作为最终验收。

| 镜像 | BIN字节数 | SHA256（已读回一致） |
|---|---:|---|
| 正式版 | 99100 | `b277095dd7924b6f1673bc46c68c7d18ced09593622d7bec8072caeff7d0d942` |
| 调试版 | 99268 | `a627597a26c44765c95f98ad67faa295951a264b7c76c5f6bdc18249c545921f` |

交付目录包含 `firmware/`、`firmware-debug/` 的 ELF/HEX/BIN/MAP、`source-release.tar.gz` 完整源码、`firmware-repair.patch` 修改差异和 `online-final-summary.json` 校验清单。镜像读回证明烧录范围一致，不包含对未写入Flash区的修改声明。

## 实时性与未验证范围

影响路径为MCU传感器解码、ADC/CAN ISR、融合、格式化与UART链路。无主机二次融合积分、无新增车辆动作发送源，未重启车辆服务或修改主机IRQ/调度配置。MCU轮询每路接收同时限数量/时间；单字节完成NAV-SAT时最多解码255项，ADC批次最多512对样本，CAN ISR最多16帧；单次HAL、浮点/三角函数、格式化和中断抢占不能由软件时间检查中断，因此最坏执行时间仍未建立。

发送四槽，每槽1280B，150ms待发送过期、200ms在途超时；准入10368B/s、1280B突发，定位预留512B信用与一个槽。诊断2Hz/1Hz并错相，过载丢弃计数可见。内存均静态/固定栈，无融合热路径堆分配、锁、阻塞日志或运行时编译。

当前板测为静态、整车服务停止条件下的短时功能与软件统计；不能等同代表性相机/LiDAR/网络/磁盘/温控负载下的控制链验收、串口硬件上线时刻或硬实时保证。未验证行驶失锁误差、IMU yaw安装正向、双天线安装角/间距、轮速每脉冲距离、ADC实际波形/最坏中断耗时。ADC错误停流后走失效/轮速回退，若HAL已停止采集仍需受控重新初始化，尚无非阻塞自动硬件重启流程。

算法为车辆约束GNSS/IMU/轮速组合导航，未实现标定后的六轴捷联惯导/EKF、IMU偏置/温漂估计、可信融合协方差或垂向惯推。`position_valid`/`heading_valid`和完整数值不代表满足某个尚未确定的实车精度指标。

## 持续拒绝 GNSS 的后续修复（ins-719c10b19b77）

2026-10-15 晚间在线只读状态：两路PVT持续增长、UART错误为0、RTK_DIAG均有3D解，但融合静止退化并持续拒绝GNSS。SWD只读证实静止参考已修正到约(-49.498,-68.383)m，运动完整性参考仍为(0,0)。输入间断后的合法近距离修正未同步完整性参考，随后静止恢复又被旧运动参考拦截，不能简单归因于搜不到星。USB独立读取一台hAcc约8.849m、另一台约35.538m，后一台也超过配置20m位置观测门限；不能因此取消全部完整性检查。

新增G13先在修复前生产代码复现失败，修复后通过：间断、合法10m修正、再次静止失锁、三个独立历元恢复。G14覆盖一台位置跳点时使用另一台与保持位置相容的观测恢复，以及另一台同样跳点时仍拒绝。普通12/12测试、ASan/UBSan 12/12测试通过；生产C回放4212条，真实主机解析868条契约通过。源码摘要、修复前失败日志和交叉编译证据位于 `/home/nvidia/yinxicar_zla_validation_ws/project_workspace/h743_gnss_rejection_20261015_202751/`。在线烧录与复验结果以该目录最终报告为准。

实时性影响：100Hz融合分支每次最多额外检查一个接收器，无新循环等待/堆分配/锁；1Hz F9P行缓冲320增到400B，追加两路hAcc/SV，NAV追加一个配置门限，仍受原有发送预算/丢弃策略约束。业务23字段与20Hz频率、主机原生桥、CAN发送周期不变。新增诊断最多16字段、NAV31字段，未超过主机32字段上限；网页沿用现有状态轮询与有界轨迹，不增加主机融合或高带宽订阅。短时板测不能建立最坏执行时间或实车长期精度保证；天线外参、室外相对航向和行驶失锁误差仍未验收。


## 2026-10-16 GNSS 历元重同步修复

正式版ins-79ec472758d2：修复冷启动小iTOW到真实周内时间的永久拒收，过期后需三个有效已解析PVT且与本地单调计时推进一致；重复/乱序不续期，新域RELPOS独立恢复。恢复行为、边界与500/1500ms软件门控见PROTOCOL.md和INS-17。新增固定48字节RAM，无阻塞/动态分配/新增循环或IRQ处理，不改主机CAN/调度和23字段接口。

普通回归12/12、ASan/UBSan12/12、真实室外UBX恢复回放和868帧主机契约通过，旧驱动在新恢复断言处失败。通过后在线强制擦写并完整读回100912字节，SHA256 ac5001e27e264a37f3d7fe72b5658adabae50480dd43c2becc8b594bcb3cc137。65秒静态1303帧定位的1302个设备间隔均50ms，航向持续有效；dual_valid1263帧，当前主要Float。SWD确认B路实际触发过1次自动重同步并已恢复，随后计数稳定；启动日志PVT年龄上升后设备tick6955ms恢复新鲜。不知道本次跳变的逐帧原始iTOW，不把它当整机断电冷启动试验。未验收Fixed精度、物理朝向或长期负载最坏时延。未重启车辆服务或新增业务串口读取者。证据：/home/nvidia/yinxicar_zla_validation_ws/project_workspace/h743_epoch_fix_20261016_102101；主项目docs/H743_GNSS_TIME_RECOVERY_20261016.md。

## 2026-10-23 PA15 PPS、1M串口及20Hz诊断（源码/离线验证）

用户确认GPS模块PPS输出接PA15，并授权USART1主机输出最高1M及诊断优化。
PA15 AF1/TIM2_CH1使用1MHz/32bit自由计数硬件捕获，低优先TIM2 IRQ仅更新固定标量；
TIME_DIAG为21字段明文protocol1、1Hz、最大410B，区分ISR tick与CCR1边沿时标，
报告周期/新鲜度/overcapture；source=gps_pps、utc_valid=0，不声称GPS秒号或Jetson精确授时。
USART1改1000000/8N1，发送准入由同一常量派生90000B/s，GNSS/IMU及其接收预算115200不改。
四槽/1280B、2048B突发信用、512B定位预留、150ms过期及200ms在途超时保持。

HEADING_FUSION与WHEEL均20Hz：HEAD共用该次LOCALIZATION的FusionPose ts并附seq；
WHEEL错峰至50ms周期内15ms，附快照ts、生成seq与selected_ts/selected_age/selected_valid。
选中源时标只表示既有物理轮速状态快照/CAN接收状态；不称原始脉冲采样时刻。
序号按生成尝试递增，格式化或队列失败可见缺口；启动/对应模块初始化归0、uint32模回绕。
LOC23字段/20Hz、融合/轮速选择100Hz、航向/定位质量及安装参数保持。NAV1Hz的独立
质量报告延迟仍存在。详细字段与中断/时序边界见PROTOCOL.md。

正式构建`ins-pps-1m-20hz-20261023`使用sd9轮径profile；`make test`20/20、
`make test-sanitize`20/20（102.21秒）、生产C到既有主机23字段契约868帧通过；
正式ELF无g_fusion_debug。新增回归覆盖PPS首事件/过期/恢复/双计时回绕/重init/
抖动/overcapture/IRQ延迟、文本容量及字段、HEAD缺失值/同源ts、WHEEL快照时标/
选中源失效/格式化失败仍消耗seq等。跨主机解析由对应主机任务保存真实生产formatter fixture。

60秒生产队列+UART排空模型：定位1199、HEAD1199、WHEEL1200、各1Hz帧60全部准入/
完成，代表长度与各formatter容量上界两种负载的full/rate/stale均0。最大起发年龄
保守负载6ms；LOC/HEAD/WHEEL完成间隔最大50ms、NAV1000ms。容量持续上界33893B/s。
模型不含格式化和真实IRQ/USB耗时；loop_us_max含诊断和抢占，fusion_us_max只含融合。
这些证据不能替代目标板联合相机/雷达/磁盘负载、100Hz跳周期及20Hz最大间隔验收。

证据：`/home/nvidia/yinxicar_zla_validation_ws/project_workspace/h743_pa15_pps_20261023/`，
最终镜像`release-v3/`，BIN SHA256
`fa0a82847f9ac8e58d69659adce4a736697fe2cb40853af0bcd23e5cf8abcdd0`。
本固件任务未烧录、复位或停止/重启任何实车服务；线上生效与实车时序仍待统一部署核验。
