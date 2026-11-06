# H743 车辆 GNSS / IMU / 物理轮速采集转发

产物用途及目录约定见[构建、安装、日志与发布产物层级](../docs/artifact-layout.md)。

2026-11-04用户将当前架构更新为H743仅采集转发，Jetson承担空间融合。正常main已移除
导航pipeline、gyro observer、DR、轮速选择及融合LOC/HEAD/TIMED/NAV/HeadingDiag/旧WHEEL生产。
原始GNSS kind16保持；新增RAW_IMU kind17（100Hz）、RAW_WHEEL kind18（20Hz），
独立CLOCK_REF（20Hz）维持时钟握手。配置与NTRIP中继继续运行，不存在融合失败回退旁路。
接口、预算和离线验证限制见[采集转发契约](docs/RAW_COLLECTOR.md)。
下文导航算法、安装偏移及历史烧录记录描述此前固件和保留的离线算法库，不能据此认为
当前采集固件仍在生产融合位置。2026-11-05 已上线
`h743-collector-no-can-v5-20261105`，完整 2MiB 读回与目标镜像一致；
Bootloader、分区串口升级、CRC重传及A/B回跳已完成实机验证。
整车精度、物理时间误差界和安装标定不在这项验证结论内。

当前APP_A已删除无生产消费者的H743 CAN初始化、PB8/PB9复用、收发驱动与中断；
前轮观测仍来自独立ADC。历史CAN帧解码只保留为`tests/support/legacy_can/`离线fixture。
Jetson上的车辆控制CAN保持不变。主机融合实际使用MID360s内置IMU，
H743原始IMU仅采集/诊断，不作为FAST-LIVO2融合输入。

2026-10-24已写入并完成全片读回的固件使用标准 Google Protobuf v3 payload（统一 COBS/CRC32C/session envelope），替代全部 USART1 文本与启动日志；
20Hz 三类业务、1Hz 诊断和1M线速保持。规范与边界见 [协议](docs/PROTOCOL.md)。
PA15 PPS使用同源GNSS/TP5证据、实际probe发送账本和一次coarse UTC seed消除整秒歧义，之后连续硬PPS计秒；
无合格seed或证据失效时明确撤销TAI/UTC资格。总物理误差界仍未知，源码/离线通过不等同在线同步验收。

维护本工程先阅读 [AGENT.md](AGENT.md)。本工程与 ROS 主项目同属 Intelligent-Autonomous-Vehicle Git 仓库，修改和
发布必须分别保留 MCU 源码快照、构建 ID、测试记录与所选固件；后续发布不备份旧 Flash，也不承诺自动回滚。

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

NTRIP链路为主机唯一H743串口owner → Protobuf分片 → H743单1029B槽 → GPIO固定A路且配置已验证的F9P；
不直连GNSS USB。单GNSS TX writer仲裁配置/发现/完整RTCM，TC完成、接收器Float/Fixed、融合接纳分别表达；
主机崩溃后3s无前进的relay会话退休并要求新epoch/nonce。MCU不保存网络账号或重复解算RTCM。

2026-11-04 B接收机由F9P-01B更换为F9P-04B。按用户要求，A固定为PA2/PA3 USART2的
moving base，B固定为PB10/PB11 USART3的rover；UID只作诊断，换板无须修改身份白名单。
启动时H743检查B的rover配置，仅有差异时执行一次持久化写入并精确读回；已符合配置的板卡不重写。
支持115200优先、38400一次探测，不修改A的配置、PPS或传感器原始轴向。
详见[换板兼容性分析](docs/F9P_04B_MIGRATION_20261104.md)和[B初始化](docs/GNSS_B_ROVER_INIT.md)。
2026-11-05配对主机与固件已部署。该B板首次启动的MON探测超时，之后由主机
对经GPIO诊断映射确认的B执行一次21键持久配置，RAM/BBR/FLASH精确读回均通过；
旧启动失败诊断保留，与当前配置和数据资格分开。现场结果及边界见
[B初始化](docs/GNSS_B_ROVER_INIT.md)。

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

仅调试固件包含带 60 秒最大租期的 SWD GNSS 屏蔽邮箱；正式固件不存在该可写符号。使用方式见协议文档。现有单路 IMU 由 USART6 硬件 UART/DMA 接收；当前main仅采集解析转发该路观测，不运行融合，也不配置 PE2/PE3、EXTI3 或 TIM6 软件串口资源。

## Bootloader、APP_A和APP_B

2026-11-04新增布局以128KiB擦除扇区对齐：Bootloader `0x08000000`/128KiB，
APP_A `0x08020000`/1664KiB，APP_B `0x081c0000`/256KiB。
两个APP槽末尾各32B为Bootloader最后写入的完整性metadata，不属于链接可用空间。
默认构建现在链接到APP_A；无烧写任务时Bootloader在1.5s接收窗口后启动合格APP_A。
APP_A无效时留在Bootloader，每秒发送固定启动失败帧；不会自动运行APP_B。
运行中的两个APP均支持现有Protobuf扩展请求进入Bootloader，串口分片由CRC32C保护，
错误片请求有限重传，完整镜像读回通过后才提交metadata并启动本次所选槽。

```sh
make bootloader BUILD=build/slots TOOLBIN=/path/to/toolchain/bin
make app-a BUILD=build/slots TOOLBIN=/path/to/toolchain/bin
make app-b BUILD=build/slots TOOLBIN=/path/to/toolchain/bin
make factory BUILD=build/slots TOOLBIN=/path/to/toolchain/bin
python3 tools/h743/h743_boot_cli.py plan --slot B --image build/slots/app-b/H743_APP_B.bin
```

新布局常规升级只擦所选APP槽，保护Bootloader和另一个APP；**不能调用历史全片工具**。
首次迁移产生 `build/slots/factory.bin`、HEX和JSON（Boot+APP_A+已提交metadata，APP_B空），
需要另行实机安装与读回。上述构建不会操作硬件。
分区、串口CLI、协议和首次安装步骤见[Bootloader说明](docs/BOOTLOADER.md)。
Agent撰写APP_B前必须遵守[APP_B开发约束](AppB/AGENTS.md)，持续服务回Bootloader请求。

## 历史单APP部署与失败处置

以下记录适用于2026-10-24的旧单APP布局；不适用于新增分区的常规升级。

历史单APP H743 的 `0x08000000..0x081fffff` 共 2 MiB 用户 Flash 只存放一个从
`0x08000000` 启动的完整应用，没有独立 bootloader、EEPROM 仿真、参数或标定分区。
轮径和初始安装参数编译在 BIN 内，运行校准保存在 RAM。2026-10-24已审计镜像中，旧镜像最后一个非
`FF` 字节为偏移 110035；早期候选 BIN 为 170760 字节，实际此次发布的 BIN 为
171392 字节。此次完整 2 MiB 读回已逐字核对为所选 BIN 加剩余空间 `FF`；
后续发布仍以各自所选 BIN 的实际长度和全片核验结果为准。
该历史单APP布局当时采用**不备份旧Flash → 整片擦除 → 写入指定BIN → 全片核验BIN + FF**；本节不适用于新分区布局，
不再保留无用途的旧尾部数据；若以后增加持久化分区，须先调整该约定。

正常部署顺序：

1. 车辆停稳、驱动禁用并允许定位中断；保持唯一控制发送源，暂停 H743 串口读取。
   核对探针/MCU UID、实际 2 MiB 容量、RDP=`0xaa`、bank 未交换及保护/启动选项。
   固件、公共 `protocol/h743/v3/h743.proto`、主机生成消息及消费者必须配套审核。
2. 不读取或保存旧 Flash 备份。复核新鲜维护门控及身份后，持久化擦写意图。
3. 调用已审 RAM 算法的 `EraseChip` **一次**，覆盖 bank1、bank2；随后只写指定 BIN
   （空洞和最后一页补 `FF`）。不调用会额外解锁选项的 `target.mass_erase()`，
   不按两个 bank 重复调用同一个已覆盖两 bank 的 `erase_all()`，不让写入器再次擦除。
4. 显式系统复位并确认 `RUNNING`，恢复原调试看门狗冻结位；只做一次最终 2 MiB
   读回，逐字核对 `BIN + FF`，再核选项及应用看门狗参数。恢复唯一原生主机读取者，
   确认新会话非零 128 位 boot nonce、HELLO/RUNTIME 构建及网页/录制语义。
   Flash 读回通过只证明镜像，不能代替运行和传感器验收。

整片范围仅限上述用户 Flash；不擦写 OTP、系统 ROM、UID 或选项字节。保护状态异常
直接停止，不自动解除读保护。失败不进行额外整片读取、自动回滚、重复擦除或写入；
保留首次阶段故障快照及日志，由 root 负责后续恢复。身份/选项仍匹配时暂停并读回
确认 `HALTED`，保留临时调试看门狗冻结；无法确认时明确标记状态未知，不能宣称
已受控。即使准备或 Init 失败且未调用擦除，也没有旧镜像基准可证明内容未变。
信号中止在完整 SWD 传输边界处理，擦写开始后延后至最终验证或受控失败处置，
避免打断有待收应答的 CMSIS-DAP 命令。

本机简化入口（2026-10-24已完成一次实板整片发布和完整读回；不要为更换流程重烧已正确的镜像）：

```sh
python3 /home/nvidia/Intelligent-Autonomous-Vehicle/H743_Localization_Fusion_CAN_Final/tools/h743/h743_flash_application.py \
  --contract /home/nvidia/Intelligent-Autonomous-Vehicle/.runtime/contracts/reviewed-whole-flash-contract.json \
  --contract-sha256 <合同SHA256> --output /home/nvidia/Intelligent-Autonomous-Vehicle/.runtime/evidence/new-publication --execute
```

省略 `--execute` 仅校验离线合同，不接触设备。合同模板为本工程 `tools/h743/whole-application-contract.TEMPLATE.json`；须绑定选定 BIN、配套主机 ABI、实际身份、
EraseChip 审核及当前现场门控，模板本身不能直接烧录。新执行合同为 v2，必须明确
`execution_policy`：`prewrite_flash_backup=false`、`automatic_rollback=false`、
`failure_action=root_owned_halt_or_unknown`。旧 v1 合同仅用于只读核对历史收据，不能执行。入口复用同目录固定 SHA 的
`h743_flash_publisher_sector.py` 中已审身份/只读/复位 backend，**不调用其扇区擦除或补丁路径**。

维护观察使用 `capture_maintenance_guard.py` 时，主机控制与独立 INS 可分别以
`--abi/--abi-sha256`、`--ins-abi/--ins-abi-sha256` 绑定。若当前原生控制执行器来自
独立部署的 control-status overlay，另显式传入 `--control-overlay-manifest` 与
`--control-overlay-sha256`：工具核对该清单的文件闭包、原生 ELF、base ABI 和当前
profile 依赖，再绑定实际运行的控制路径/hash；不能用旧 ABI 中的控制二进制替代
在线 overlay。原 base/INS 的协议、ROS 布局及新鲜度/停车/唯一发送源检查保留，
维护证据明确记录 overlay descriptor，不将 overlay 伪装为新的完整 ABI。
这些校验只读取文件和被动维护证据，工具不发送 CAN 控制命令。

实测 ROS 运行收据观察须以与线上节点相同的 UID 运行（本机 `nvidia`，UID 1000），root 仅用于烧录与全系统身份核查；root 生成的非私密读回及结果证据须受控授予该观察者只读权限，不改私密 profile 权限。

已确认的工具注意事项：本机 pyOCD 显式系统复位枚举是 `SYSRESETREQ`，不是
`SW_SYSRESETREQ`。调试暂停前保存 `DBGMCU_APB4FZ1`（`0x5c001054`），仅临时设置
bit18 并读回，防 IWDG 在长读回期间复位；确认应用重新 `RUNNING` 后才恢复原位。
原 RAM 算法会喂 IWDG1 并临时改其分频，复位后须只读确认应用恢复
PR=4、RLR=2000、SR=0，不能把暂停冻结当作停用运行看门狗。
本机旧 `EraseSector` 算法还存在 `BLS` 包含终点而多擦下一扇区的问题，真实 Thumb/MMIO
仿真已证实；上述整片入口不调用该函数，也无需扇区补丁。此前一次长读回失败已通过
新读回证明完整旧备份恢复；这些历史问题与此次整片发布结果分别记录。

2026-10-24当前 sync2 发布记录见本机忽略产物
[result.json](../.runtime/evidence/firmware-deployment/20261024-sync2-final/publication/result.json)，
SHA256 `2b342240b3726e7b1ba30309d6d615287d93b647acc21f85539a3f1a4cbce093`。
构建为 `ins-pb-v3-sync2-20261024`，记录 `flash_verified=true`，一次 EraseChip API
调用完成两 bank 擦除、指定 BIN 写入及复位后完整 2 MiB 逐字核验；API 调用计数不等于
独立硬件捕获。BIN SHA256 为
`45d5fe3bd38cc76472c2e73b768b3d876dec105bd7b92c7f9cb79a210c401cc0`，
完整 Flash SHA256 为
`47069e96a7ef0a1f8f98c94ba7c158f4820424b834043c4c908c9014b4968bf0`。
运行看门狗读回为 PR=4、RLR=2000、SR=0，原调试看门狗冻结位已恢复。

45 秒原生主机观测的
[runtime_receipt.json](../.runtime/evidence/firmware-deployment/20261024-sync2-final/runtime-observation/runtime_receipt.json)
SHA256 为 `cbcfc44013a5ed04325c980e89d3606808e1cc7a4f653950cbae14a0d58680e2`；
新工具已通过只读 CLI 核对历史 v1 合同、发布日志和真实主机收据，
`runtime_build_verified=true`、`pair_complete=false`。880/880 定位样本的
`event_time_valid` 不等于 PPS 整数 UTC 关联或物理总误差已验收；当前 support 尚未获得资格、
UTC 尚未确认，差分持续性仍在修复，其他传感器及代表性负载验收仍未完成。

当前 sync2 发布沿用在用户新指令前已完成备份的历史 v1 流程；历史证据保留原样。
此前 rng 发布及旧备份恢复记录属于历史，不能当作当前镜像或新流程验收。
后续发布采用上述 v2 无备份约定，不为流程更新再次烧写当前已正确的镜像。

在线 GNSS 数据、配置与差分全部经 H743 中继，退役 Jetson 直连 GNSS USB 路径。
同一 H743 串口只允许原生接收器一个读取者；被动诊断优先使用 ROS/原生统计，不另开
串口工具抢读。维护工具不发送车辆动作，不另起控制发送源。

当前算法未实现经过标定的完整捷联惯导/EKF、IMU 零偏温漂估计、垂向 DR、可信融合协方差或轮径/外参自动标定。位置精度、方向安装正负和代表性整车负载时序应以现场证据验收。

2026-10-20运动航向修复改为原始gyro传播，独立符号-1，经roll/pitch补偿；Euler yaw
仅用于初始粗参考。静止退出支持0.025m/s低速，完整性参考冻结于接纳GNSS观测。
采集、稀疏回放对比及部署证据见 [运动航向修复](docs/MOTION_HEADING_20261020.md)。

前轮80齿/160脉冲和650mm外直径的编译期换算修复见
[轮速几何修复](docs/WHEEL_SCALE_20261020.md)。正式构建须追加
`WHEEL_PROFILE=/home/nvidia/Intelligent-Autonomous-Vehicle/.runtime/config/sd9/profile-source.json`；
它只在构建时从已保存的轮胎半径生成外直径常量，修改配置后须重编译/烧录。

USART1主机输出已按2026-10-23用户授权改为1,000,000 baud、8N1（GNSS/IMU仍115200），
发送准入按线速90%派生为90000B/s，主机接收端须配套。
HEADING_FUSION与WHEEL均20Hz并附ts/seq；WHEEL的selected_*明确已有选中源状态时标。
PA15 GPS PPS硬捕获、CLOCK_REF/TIMED_STATE、coarse seed和GNSS中继见[协议](docs/PROTOCOL.md)。
Jetson与相机未补PPS线时仍以各自真实事件/接收/探测映射和未知误差资格表达；PPS存在不自动证明全传感器精度。
源码及离线构建不表示烧录生效。
