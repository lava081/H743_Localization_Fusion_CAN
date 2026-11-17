# 双天线航向无效的历史观测（2026-10-15）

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

## 证据范围

上述窗口确认普通定位和 RTCM 接收存在，但没有室外对照、天线链路或共视载波质量证据，不能确定相对解无效的原因。该记录不描述当前接收器配置或当前固件运行状态。

当前 H743 仅采集转发原始观测；空间融合由 Jetson 承担，接口以 [当前协议](PROTOCOL.md) 和 [采集合同](RAW_COLLECTOR.md) 为准。

依据：[u-blox ZED-F9P Integration Manual §3.1.5.6](https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf)、[F9 HPG 1.50 Interface Description](https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.50_InterfaceDescription_UBXDOC-963802114-12815.pdf)。官方资料说明必要的 4072.0、MSM 与相对解标志；实机已报告协议 27.50，具体状态以上述原始读取为准。
