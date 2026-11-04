# H743原始观测采集转发契约

2026-11-04用户要求：H743只采集转发，Jetson执行空间融合。当前正常main没有导航
pipeline、gyro observer、DR、轮速选择或融合位置/航向输出。旧算法源码可用于离线回归，
不会在原始观测缺失或Jetson故障时启动。源码未烧录，未作车辆或代表性负载验收。

唯一协议源仍为主工程`protocol/h743/v3/h743.proto`；全部C/C++/Python副本由其生成。
HELLO capabilities bit1（0x2）明确声明固件为collector-only，bit0（0x1）仍表示主机RX DMA
可用；本固件分别报告3或2。接收方不能仅凭自身桥接模式推断旧固件角色，缺bit1时须
拒绝原始观测/relay资格并报告需要配套collector固件，保留HELLO诊断，不自动回退。
kind16 GNSS_PVT的含义保持不变，不把MCU融合位置重复输入Jetson。GNSS配置、RTCM/NTRIP
中继、接收器健康诊断、PPS/probe/coarse seed保留。CAN接收硬件及IRQ配置不变，main不再
轮询转换CAN车速，不输出selected速度或融合CAN状态。

| 报告 | source_id | 生产周期/相位（相对main start） | 内部视图/PB最大/线帧最大 |
| --- | --- | --- | --- |
| GNSS_PVT kind16 | A=10、B=11 | 总100ms、35ms；交替每路5Hz | 90/132/168 B |
| RAW_IMU kind17 | 20 | 10ms、12ms | 56/76/112 B |
| RAW_WHEEL kind18 | 30 | 50ms、15ms | 75/112/148 B |
| CLOCK_REF kind12 | reference=10 | 50ms、25ms | 125/195/231 B |

RAW_IMU与RAW_WHEEL均带`source_id,counter_epoch,source_epoch,source_sequence,
received_tick_us,receive_age_ms`。envelope含MCU boot nonce及独立报告sequence；ROS typed
ImuObservation/WheelObservation再保留`mcu_boot_id,wire_sequence,received_monotonic_ns,
header,measurement_time`。报告次数与发布时刻均不能替代原观测身份或给重复快照续期。

RAW_IMU字段为`accel_x_mps2,accel_y_mps2,accel_z_mps2,gyro_x_rps,gyro_y_rps,gyro_z_rps,
raw_valid,receive_time_valid`。来自同一校验通过的YB RAW报文，在传感器原轴仅做固定SI
换算，不做姿态旋转、磁航向、车头校正、静止归零或gyro observer补偿。source_sequence
是解析器raw_sequence，received_tick是原RAW完整验证的软件TIM2 tick，年龄从原RAW
HAL毫秒计起；100ms后撤销raw_valid，保留原值/身份。未见RAW时seq=0、年龄UINT32_MAX、
数值NaN。UART恢复操作/计数域变化清解析上下文并推进source epoch，新原包才能恢复有效。

RAW_WHEEL附加字段为`interval_start_tick_us,interval_end_tick_us,left_mps,right_mps,
left_pulse_count,right_pulse_count,left_age_ms,right_age_ms,left_valid,right_valid,
direction_mismatch,event_time_valid,receive_time_valid`。数值仅来自两路物理ADC脉冲解码；
前进正、倒车负，沿用160运动事件/圈和编译轮径，不混入CAN、GNSS或平均selected速度。
pulse_count是每路uint32累计运动脉冲，回绕按模2^32处理；source_sequence为64位ADC每路
样本累计计数，DMA断续/错误重建推进source epoch，跨epoch不能拼接脉冲差。
received_tick是DMA软件接收事件；interval由原触发时间线重建，physical_event_verified
始终不能因此置真。左右pulse age相对同一DMA snapshot，使用者只加一次receive_age。
DMA超过20ms或单轮脉冲超过1000ms分别撤销资格；重复/过期报告不更改原identity/time。
GetObservation保留原快照数值，年龄与有效位独立；DMA错误立即让待报告身份归零，
下一次真实DMA观测可恢复。无脉冲不能伪造有效静止轮速。

IMU测量事件是PACKET_VALIDATED；轮interval时间是未验证物理精度的软件重建。所有
新typed观测继续声明physical_event_verified=false、relative_fusion_eligible=false、
absolute_alignment_eligible=false及未知物理总误差，不因显示融合降低现有同步门槛。
主机read接收时间与ROS发布时间也不是采样时间。

CLOCK_REF从实时mcu_reference独立编码，不再依赖pose或LOC。HELLO及CLOCK_REF的
真实UART TC完成继续打开session/probe barrier；入队成功不能代替发送完成。计数器
跳变仍清待发旧会话、轮换boot、重置传感器源并要求新原观测；会话恢复不需人工清锁。

四路原观测/时钟最坏共20460B/s：11200+2960+4620+1680。六类1Hz健康报告
HELLO/RUNTIME/F9P/RTK/DUAL/TIME及1Hz配置审计另计931B/s，合计21391B/s；
RTCM上行、GGA/relay状态与probe另依原有界准入竞争。USART1仍1M8N1、90000B/s准入，
4槽/2048B信用/961B预留及150ms队列过期不增。每main循环最多生成一条普通报告，
固定相位迟到跳过，不积累旧观测或追赶补发。IMU单帧最多1.12ms、wheel1.48ms、
CLOCK_REF2.31ms物理占线，单在途不可抢占；HAL/IRQ/调度端到端最坏时延仍未证明。

离线检查覆盖实际YB解析→raw telemetry→严格PB、原轴符号/SI值、64位身份、毫秒回绕、
重复不续期、超时撤销、源重启恢复、物理脉冲计数和DMA故障恢复；协议回归还固定检查
main无融合入口及独立CLOCK_REF生产。未安装CMake、ARM/ROS工具链且HAL SDK缺失时，
直接GCC普通/ASan+UBSan生产模块回归仅证明这些模块，不等同完整main/固件或ROS构建。
检查产物置于根目录`.runtime/evidence/h743-collector-20261104/`，不提交固件产物或凭据。

本轮实际结果：公共协议12项通过；binary telemetry、physical wheel、GNSS、MCU time ref、
GNSS time decode/config、GNSS correction relay、time queue及TX schedule这9项生产模块，
普通GCC和ASan+UBSan各通过9项。新增原始物理快照访问器已再作普通/ASan复验，全部生成
副本逐字一致。`make test`及`make test-sanitize`实际执行后均在缺CMake处停止；本机同时
缺ARM GCC、colcon及HAL SDK，因此完整main/固件与ROS构建仍未验证。
