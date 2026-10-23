# H743 车辆 GNSS / IMU / 轮速融合定位

GPS 解码、轮速选择、航向融合、ENU 预测、失锁 DR、异常恢复和质量判断均在 H743 内完成。主机接收 20Hz 业务帧及低频诊断，不重复进行融合积分。

当前未部署候选使用标准 Google Protobuf v3 payload（统一 COBS/CRC32C/session envelope），替代全部 USART1 文本与启动日志；
20Hz 三类业务、1Hz 诊断和1M线速保持。规范与边界见 [协议](docs/PROTOCOL.md)。
PA15 PPS 已有同源秒号关联、历史补偿和资格撤销实现，但接收器内部UART可由MON-COMMS自动见证，而独立整秒seed/最坏交付界尚无现场证据，默认不授予TAI/UTC资格；源码与离线通过不等同绝对时间同步验收。

维护本工程先阅读 [AGENT.md](AGENT.md)。本工程独立于 ROS 主项目 Git，修改和
发布必须保留自己的源码快照、构建 ID、测试记录与可回滚固件。

## 运行中补偿和 RTK

位置辅助、航向校正和偏差恢复同时支持停车及行驶，不能要求先停车才能恢复。
连续路径采用限幅校正；前进、倒车和转弯均按 IMU 与有符号轮速预测位移，连续
GNSS 历元确认时扣除期间运动，不能拿运动中的坐标变化当作不稳定。输入中断、
滑移及异常观测仍按质量门控降级。静止保持只约束静止噪声，不作为补偿总开关。

弱旧参考超过 DR 预算后，可由严格更优的差分解确认恢复：至少 5 个独立历元、
4 秒持续、相对预测运动的偏差聚集在 0.5m 内、hAcc≤0.5m、偏差不超过100m。
恢复通过既有质量等级的限幅位置校正收敛，不突跳位置或重置 ENU。同一Float/Fixed等级内也允许严格改善的观测进入此确认：载波状态不能降级、
0<hAcc≤0.1m且至少比旧坐标参考改善4倍，仍须满足上述超期/五历元/持续时间/
运动一致性/距离条件。A/B各自维护有界确认状态，交错历元不相互清空；静止保持
坐标的原始质量单独保存，不能因后续噪声观测hAcc变小就把冻结坐标升级为精确。
相同质量的漂移、单个 Fixed、非差分解和不一致的历元不能借此绕过检查。
这些hAcc阈值是软件接纳策略，不代表实测真值或完整抗欺骗能力。

NTRIP 链路为主机 → F9P 移动基站 USB，移动基站 → rover 的 UART 链路保持
设备角色配置；F9P 解算后经串口提供 MCU。MCU 不保存网络账号，也不重复解算
RTCM。主机状态必须区分改正传输、接收器 Float/Fixed 和 MCU 是否接纳。

2026-10-18 用户现场确认网页车头反向180°，与固件对原始双天线方向附加180°
一致。当时安装约定改为原始基线即车头，偏移为0°，只在 GNSS 驱动应用；融合、
推算、ROS 和新录制共享该方向。IMU 初始临时参考仍不等于绝对对准，失效的
双天线历史航向不得用来伪造新鲜对准。完整外参/精度仍需独立现场标定。

2026-10-20用户再次现场确认航向反向180°，要求把修正加回来；当前配置为
原始双天线heading+180°后归一化到[0,360)，只在GNSS驱动生成vehicle heading时
应用。原始基线诊断不变，融合、ROS和网页不叠加第二次补偿；此前0°为历史配置。

用户进一步确认天线间距介于轴距与车长之间。主机已提供轴距2.60m、车长4.10m，
因此采用2.40..4.30m粗安装门控（两端各留0.20m余量，并非实测公差）。约21m
等超范围基线即使报文校验、载波和航向标志合格，也立即撤销当前双天线有效性，
不更新合格航向缓存；该检查不依赖车速或静止状态。实际长度、安装角和精度仍
需测量，长度落在范围内本身也不能证明航向正确。

- [需求与验收基线](docs/INS_REQUIREMENTS.md)
- [当前协议与历史调试接口](docs/PROTOCOL.md)
- [双天线当前诊断](docs/DUAL_ANTENNA_DIAGNOSIS.md)
- [修复与验证记录](docs/VALIDATION.md)
- [2026-10-18自适应导航：运动中校正、历史异常及验证](docs/ADAPTIVE_NAVIGATION_20261018.md)

未启用临时初始安装偏移时，停车启动且双天线暂不可用先输出 IMU provisional 航向；可靠双天线或稳定行驶 course 可改善对准。已有估计值在质量下降时保留，独立标志和诊断报告是否当前可用、是否绝对定位、是否超出 DR 质量预算。全部输出数值齐全不等同于已验证定位精度。

## 临时 IMU 初始安装偏移（用户指定）

当前`FUSION_MANUAL_HEADING_OFFSET_DEG=+124.722°`：2026-10-20用户要求按当天
历史长连续窗口纠正安装粗偏移，取26秒与35秒窗口的初始参考拟合均值125.362625°、
124.081678°等权平均124.722151°，编译保存124.722°，较旧值128.771°减少4.049°。
依据与复核见[航向粗偏移修订](docs/ARROW_ALIGNMENT_20261020.md)。
它仍只是用户授权的初始粗参考；窗口之一以停车为主，另一窗口有约9.64°段内变化，
5Hz陀螺重建不等于完整100Hz输入，采集起点偏移也未证明可跨开机复现。
旧值128.771°来自2026-10-18车头约北、22个yaw样本的人工参考，现保留为历史。
运行时不强制归北，不改IMU模块EEPROM/原始观测；可信双天线仍可有界接管。
烧录重启会重新以当时Euler建立初始参考，不承诺重启前后显示只变化4.049°。

初始阶段为alignment_source=4、IMU_MANUAL_COARSE、heading_reliable=false。
NAV的imu_yaw_bias为当前融合与原始Euler yaw的有符号差值（不是gyro零偏）；manual_yaw_err仅报告人工给定约±5°参考误差，
不含随后漂移，不是融合协方差。单接收器course不能抢占此初始参考。新鲜、
标志/载波、基线和精度合格的双天线航向经5个独立一致历元、至少4秒确认后，
有界接管并校准运行偏移。静止、前进、转弯及倒车都支持；人工参考接管阶段
按至多5°/s校正，不跳变、不重复使用缓存。掉线保留本次校准偏移；IMU异常
间断保留最后估计并降为provisional，不重新叠加初始偏移。运行校准只更新RAM，
不在100Hz路径擦写Flash。新一次启动仍从这项临时初始安装参数开始，须正式复标。

编译FUSION_MANUAL_HEADING_ENABLE=0可关闭临时安装偏移。通用无标定回归关闭
该开关，另有两项专用生产代码回归验证部署偏移及双天线接管，含两种IMU正向。
业务仍23字段，NAV为48字段，主机消费者同步支持。

## 构建与离线回归

需要 ARM GCC/newlib 与 GNU make。可通过 PATH 使用 arm-none-eabi 工具链，或指定 TOOLBIN。正式版和调试版使用独立构建目录：

```
make TOOLBIN=/path/to/toolchain/bin BUILD=build/firmware
make TOOLBIN=/path/to/toolchain/bin BUILD=build/firmware-debug EXTRA_DEFS=-DFUSION_FAULT_INJECTION_ENABLE=1
make test BUILD=build/validation
make test-sanitize BUILD=build/validation
```

离线测试需要 CMake 和主机 C 编译器，直接编译实际生产 C 模块，硬件采集由有限 mock 替代。包含 GNSS/IMU 真实字节帧到融合/文本的串联回放，不依赖 ROS、串口、实车或在线编译。

主机协议兼容检查可显式指定相邻主项目：

```
python3 tests/test_host_contract.py --replay build/validation/host/test_navigation_replay --host-repository /path/to/yinxicar-tree-support
```

仅调试固件包含带 60 秒最大租期的 SWD GNSS 屏蔽邮箱；正式固件不存在该可写符号。使用方式见协议文档。默认禁用不参与融合的第二路 IMU 软串口，以避免约十万次/秒的潜在定时中断；启用前需实测采样抖动与 MCU 负载。

## 部署与回滚

烧录前保留板上完整 Flash 备份、设备 UID、镜像 SHA256 与源代码快照。车辆须物理静止、驱动禁用，当前功能允许定位中断。当前环境已具备 pyocd，但该版本没有 `verify` 子命令；使用 `tools/verify_firmware.py` 读回比对 BIN。BIN 的空洞使用 0xff，与 HEX 擦除后保持一致。

被动串口采集用 `tools/capture_serial.py`，同一端口只能有一个读取者；不要与 ROS 接收器并用。`tools/analyze_capture.py` 分析原始帧和接收时间。`tools/probe_gnss.py` 只轮询 GNSS USB 配置与状态，不写配置。工具不启动或重启整车控制服务，不发送动作。

当前算法未实现经过标定的完整捷联惯导/EKF、IMU 零偏温漂估计、垂向 DR、可信融合协方差或轮径/外参自动标定。位置精度、方向安装正负和代表性整车负载时序应以现场证据验收。

2026-10-20运动航向修复改为原始gyro传播，独立符号-1，经roll/pitch补偿；Euler yaw
仅用于初始粗参考。静止退出支持0.025m/s低速，完整性参考冻结于接纳GNSS观测。
采集、稀疏回放对比及部署证据见 [运动航向修复](docs/MOTION_HEADING_20261020.md)。

前轮80齿/160脉冲和650mm外直径的编译期换算修复见
[轮速几何修复](docs/WHEEL_SCALE_20261020.md)。正式构建须追加
`WHEEL_PROFILE=/home/nvidia/yinxicar_zla_validation_ws/src/yinxicar-tree-support/deployment/hosts/sd9/profile.json`；
它只在构建时从已保存的轮胎半径生成外直径常量，修改配置后须重编译/烧录。

USART1主机输出已按2026-10-23用户授权改为1,000,000 baud、8N1（GNSS/IMU仍115200），
发送准入按线速90%派生为90000B/s，主机接收端须配套。
HEADING_FUSION与WHEEL均20Hz并附ts/seq；WHEEL的selected_*明确已有选中源状态时标。
PA15 GPS PPS物理捕获及21字段明文TIME_DIAG protocol1诊断见[协议](docs/PROTOCOL.md)。
该输入只提供MCU单调计时关联、脉冲新鲜度/周期/overcapture诊断，utc_valid保持0；
PPS存在不代表相机、雷达、MCU、Jetson已经共享UTC。源码及离线构建不表示烧录生效。
