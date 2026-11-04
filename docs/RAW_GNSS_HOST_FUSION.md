# H743 原始 GNSS 观测与主机定位接口（离线实现）

当前H743为collector-only，车辆fusion pipeline、gyro observer、DR、轮速选择融合和融合CAN已停；旧融合发布不是当前兼容接口。Jetson承担FAST-LIVO2/GNSS定位、完整安装变换和原子`localization/navigation_state`，示教不回退MCU。原始IMU/物理轮速及完整预算见[当前采集转发契约](RAW_COLLECTOR.md)。
车辆已下线，本次不烧录、不重启车辆服务、不做实车验收。

## 生产路径与身份

唯一协议源为 `yinxicar-tree-support-main/protocol/h743/v3/h743.proto`。
新增普通帧 `GNSS_PVT`（kind16），生产路径为原有 NAV-PVT 字节解析器
→ `gnss_sample_t` → `telemetry_v3_gnss_pvt` → USART1 有界报告队列
→ `h743_localization_native` → `h743/gnss_observation_raw`（`GnssObservation`）。
原 `h743/gnss_observation` JSON 诊断仍保留。必须配套发布协议、固件和 ROS 消息/原生桥接；
旧固件不会凭空产生此话题，主机必须显示无原始 GNSS，不能以 LOCALIZATION 替代。

每个接收器分别携带 source_id（A=10，B=11）、MCU boot nonce、counter_epoch、
source_epoch、原始 PVT source_sequence、iTOW。`wire_sequence` 只是报告次数。
每100ms报告一个接收器，A/B轮换，每路5Hz快照；目前接收器原PVT为1Hz，
因此重复快照不构成新测量。源流中断或经独立历元确认的 iTOW 重同步推进 source_epoch，
source_sequence重新开始；MCU重启改变boot，计数器域变化依既有机制旋转会话。
新鲜、独立PVT恢复后可重新使用，无需人工清除永久故障。

快照来自通过原解析器历元排序门控的PVT；不传输每一条原始UBX字节报文，
重复/乱序PVT不会成为新观测，同历元失效仍能撤销旧观测。
`position_valid`、`velocity_valid` 是接收器报文/解析器当前有效性，**不是 MCU 导航融合接纳**，
更不是 Jetson 接纳或实测准确性。失锁、同历元失效、流断开、超过1500ms不再有新PVT时，
下次报告撤销有效位，source_sequence不被报告或失效操作推进；主机断链须再按超时撤销。
失效时保留的数值和fix字段只供诊断，消费者必须以独立有效位门控。
双接收器共享卫星/改正/环境误差，不能当成两个独立多数票。

## 空间与时间语义

- 经纬度为原 NAV-PVT WGS84度。`ellipsoid_height_m`来自height字段；历史已停用
  LOCALIZATION alt为hMSL，两者不同。速度为原NED转换到ENU（east,north,-down），
  不是车头航向或有符号轮速。
- hAcc/vAcc/sAcc按接收器原估计换算米/米每秒，未经独立整车误差验证；
  RTK状态0/1/2/3为无解/GNSS/Float/Fixed，Fixed不能跳过异常创新检查。
- `itow_ms`为周内GNSS测量历元，仅用于源内排序去重，未伪造周数或UTC关联。
- `received_tick_us`为完整PVT校验解析时的软件TIM2 tick；`receive_age_ms`是报告
  时刻距该原PVT解析的HAL毫秒年龄。`received_monotonic_ns`是主机read批次时间，
  header.stamp是ROS发布准备时刻，均非物理采样时刻。串口/接收器延迟尚未实测界定。
- `measurement_time`明确事件为PACKET_VALIDATED，physical_event_verified=false，
  relative_fusion_eligible=false，absolute_alignment_eligible=false；不因为新增融合
  就降低现有时间资格要求。Jetson可将此作为有时延不确定性的显示估计输入，不能
  声称严格同步控制或已验证时间精度。重复快照不得给旧测量续期。
- 天线杆臂、双天线安装角、雷达车体外参均须现场测量；天线坐标不能自动宣称为车体中心。

## 有界资源与带宽

kind16内部固定视图90B，标准Protobuf最大132B，带normal header/CRC/COBS最大168B。
总10Hz最多1680B/s（1M8N1最多1.68%线速，每帧1.68ms）。
仍受每main循环最多一条普通报告、credit、队列和过期策略约束；迟到跳过不追赶，
不扩UART队列。probe改以独立20Hz CLOCK_REF相位协调，不依赖已停用LOC。
接收端通过原会话/报告序列/计数器门控，再由独立原PVT身份去重。
原始COBS继续走既有原生日志；小型typed数据走原生有限发布队列。
上述字节账本不能证明真实HAL/IRQ/DDS最坏时延。

## 实车恢复后的配合项目

1. 配套构建烧录固件/安装ROS，记录构建ID及镜像哈希，核对两路真实接收器身份。
   验证A/B均有原始PVT；检查椭球高与hMSL不同、ENU速度正负正确。
2. 测量天线至雷达/车体中心杆臂及安装角、实际轮径；测量PVT输出到主机的延迟、
   抖动、PPS与iTOW关联、设备重启行为，未验证前继续保留时间不合格标识。
3. 逐路中断/失锁、重复/乱序、接收器重新获取时间、UART恢复、MCU重启和主机
   重启；确认有效位撤销、旧seq不续期、epoch切换、另一健康接收器不被污染，
   新独立历元按Jetson恢复迟滞重新入组。
4. 行驶中遮挡/多路径/误报Fixed、轮滑、长直路/隧道/稀疏点云、倒车转弯及负载
   同时发生；核对接收器原解、MCU解析/有效位、Jetson接纳和地图估计的不同状态。
5. 百公里代表性道路录制、独立真值/抽查点和失联区间，量化全程误差、恢复时间、
   轨迹连续性和误差模型覆盖率；不能用hAcc或静态平均频率代替验收。

离线回归覆盖生产解析、椭球高、NED→ENU、64位seq无损、计时回绕、过期撤销、
source epoch重置/恢复及严格Protobuf编解码。构建和测试结果另由提交记录说明；
源码通过不表示固件已写入或车辆已验收。

## 原始GNSS首阶段离线检查（collector扩展前）

2026-11-04：公共协议`test_contract.py`共11项通过；生产模块的`test_gnss`、
`test_binary_telemetry`、`test_fusion`、`test_navigation_replay`、`test_mcu_time_ref`、
`test_gnss_time_decode`、`test_delayed_navigation`、`test_gnss_time_config`、
`test_time_queue`、`test_gnss_epoch_confirmation`，按仓库CMake源文件集合直接GCC编译，
普通和AddressSanitizer/UndefinedBehaviorSanitizer各10项通过。新增PVT字段、
椭球高、64位身份、超时撤销、回绕、源重同步和恢复进入这些生产测试。
生成的固件/C++/Python副本与公共生成目录逐字一致，`git diff --check`通过。

当前环境缺少cmake、ROS/colcon、ARM工具链，且checkout没有STM32 HAL SDK目录，
因此`make test`在缺cmake处停止，未完成全套make/固件或ROS构建；上述直接编译是
所列模块的离线证据。完整生产构建、UART HAL抽取测试、在线生效和实车验收均未宣称完成。
