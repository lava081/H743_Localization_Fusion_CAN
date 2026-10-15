# 当前双天线航向无效的诊断

2026-10-15，在车辆静止、驱动禁用、主车辆服务停止的已确认条件下，经 GNSS USB 只读轮询取得证据；未改变 GNSS 配置。原始响应保存在 `/home/nvidia/h743_flash/validation/20261015/gnss-usb-probe.json` 和 `gnss-configuration-probe.json`。

## 已确认事实

| 项目 | /dev/ttyACM0 | /dev/ttyACM2 |
|---|---|---|
| 型号/固件 | ZED-F9P / HPG 1.51 / PROTVER 27.50 | 相同 |
| 普通定位 | 3D，gnssFixOK=1 | 3D，gnssFixOK=1 |
| 一次采样的使用卫星数 | 21 | 6 |
| 同次 hAcc | 7.692 m | 28.275 m |
| 相对解 | RELPOS flags=0x1，baseline=0 | flags=0x1，baseline=0 |
| UART2 | 460800，RTCM 输入开启 | 460800，RTCM 输出开启 |
| 4072.0 UART2 输出率 | 0 | 1 |
| GPS/Galileo/BeiDou MSM4、1230 UART2 输出率 | 0 | 1 |
| TMODE | 0（disabled） | 0（disabled） |

接收器角色据配置判断：ttyACM2 是移动基站，ttyACM0 是相对定位 rover。两者 USB 标识相同，不能仅依赖覆盖的 `/dev/serial/by-id` 名称区分；本次分别使用已记录的 USB 物理路径和设备节点。

MON-COMMS 的 rover UART2 RTCM 已解析计数从 43780 增至 44291，接收字节从 2280883 增至 2309953；基站 UART2 发送字节也增长。这证明有改正数据持续到达，不证明每类消息、历元匹配和载波观测质量均满足求解条件。诊断脚本只发送 MON/NAV/CFG 的轮询和 CFG-VALGET，未发送 VALSET、配置保存或复位。

`RELPOS flags=0x1` 仅表示普通 GNSS fix，diffSoln、relPosValid、carrSoln、isMoving、relPosHeadingValid 尚未成立。这里 isMoving 指 moving-base 解算模式，不是车辆正在行驶；车辆静止也可有双天线航向。基站自身没有 RELPOS 解不等于基站损坏；关键是 rover 的相对解。

## 判断与未证实项

当前证据更支持室内遮挡/多路径、两天线共视与载波跟踪不足：其中基站只有 6 颗使用卫星，报告水平精度约 28 m，而双天线航向需要稳定的相对基线/载波解。单独的绝对位置误差不是唯一判断条件，不能简单说 hAcc 超过某值就必然没有航向。

已有必要的 moving-base 输出配置、相同 UART2 波特率和持续 RTCM 接收，未发现“只有两路普通定位、完全未传改正数据”的证据。仍需排查天线接头/供电、天线型号与双频跟踪、两天线间距和遮挡、共视载波观测、RTCM 丢失/CRC/历元匹配及安装角。没有室外开阔天空对照，不能断言只有环境一个原因。

最有区分力的后续验收是保持配置和接线，把两天线同时放到开阔天空下固定相对位置，记录 rover carrier 状态、refObsMiss/refPosMiss、baseline、heading 和 heading accuracy。若相对解恢复，室内环境是主要因素；若仍无解，再定位改正消息、天线和接线。该步骤需要现场搬移，本次没有驱动车辆执行。

## 对融合行为的要求

A/B 表示两条接收链路。双天线的主要用途是移动基站与 rover 配合，通过相对基线确定车体朝向，停车时也可定向；不是简单的主备天线。普通位置观测的选择、完整性拒绝和双天线航向解算分别判断。天线到车体参考点外参尚未标定，不能把两台接收器的原始位置无差别当作同一车体位置。静止恢复允许另一接收器的相容位置经三个不同历元确认后刷新辅助，保持既有空间参考，不根据两路普通经纬度差生成航向。

双天线不可用时，按用户要求提供 IMU 初始航向并标记 provisional；之后可由可靠双天线或稳定行驶 course 改善对准。不能把两路相距很近、米级噪声的普通经纬度直接相减，宣称得到精确双天线航向。当前实时融合与失锁推算仍由 MCU 执行。

依据：[u-blox ZED-F9P Integration Manual §3.1.5.6](https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf)、[F9 HPG 1.50 Interface Description](https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.50_InterfaceDescription_UBXDOC-963802114-12815.pdf)。官方资料说明必要的 4072.0、MSM 与相对解标志；实机已报告协议 27.50，具体状态以上述原始读取为准。
