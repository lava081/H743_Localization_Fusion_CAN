# B接收机换用F9P-04B的兼容性分析

结论：需要更新GPIO角色绑定、通信兼容处理和B的初始化；换板本身不要求改变GNSS原始定位报文解码。
当前H743固件仅采集转发原始GNSS/IMU/物理轮速，Jetson承担空间融合；历史MCU航向/导航库不在正常main运行。
用户明确要求取消接收机身份ID校验，按GPIO区分A/B，并由H743或主机完成B必要的一次性配置。

## 接线与角色

| 线路 | H743 TX / RX | 公开source_id | 固定职责 |
|---|---|---|---|
| A | USART2，PA2 / PA3 | 10 | moving base，接收主机NTRIP改正；PA15仍接A PPS |
| B | USART3，PB10 / PB11 | 11 | moving-base rover，输出NAV-PVT及NAV-RELPOSNED |

当前板卡host连接约定为各F9P的UART1；各板UART2构成A向B的moving RTCM链路。
H743 USART2不等于F9P UART2。接收机可互换，但接到A线的板必须有A配置，接到B线的板必须有B配置；
软件不会根据UID或相反的角色配置把两条线互换。ID仍保留在诊断报文中，零值或变化不撤销路由资格。

## 核查依据与改动

1. 官方型号表将01B/04B分别列为HPG1.12/1.32；历史实机曾报告HPG1.51，故型号不能代替实际固件版本。
   04B的HPG1.32接口为27.31，现有92字节NAV-PVT、64字节version1 RELPOSNED及配置键可继续使用。
   保留接收器原始质量/方向字段；历史安装与融合算法仅供离线回归，不因换板重新启用。
   换板不另改GNSS观测schema；采集kind17/18及Bootloader事务kind249/250是各自独立的协议扩展。
2. 原固件`main.c`硬编码旧moving/rover UID并用ID搜索角色。更换B后即使定位报文正常，旧ID门控仍会使NTRIP不就绪。
   已移除该白名单及OPEN/heartbeat ID比对，固定RTCM目标为A。两路新鲜MON/精确RAM配置证明、source epoch、
   target epoch、128位会话nonce、CRC、帧寿命、TX完成与租期验证继续生效。
3. HPG1.32的MON-COMMS只定义txErrors低两位，未定义较新固件的outputPort字段。
   过去强制`(payload[2]>>2)&7`为2或3会误拒这种板。现在允许高位0，以固定receiver UART1接线和MON中UART1条目
   为依据，再精确读取UART1配置；显式UART2、MON损坏或配置不符仍拒绝。授时配置的fallback标为独立GPIO证据。
4. 新板出厂通常为38400/NMEA，MCU正常采集为115200/UBX；只刷H743的角色改动不足以让出厂板通信。
   H743新增[B启动初始化](GNSS_B_ROVER_INIT.md)：先读A的导航节拍与moving链路速率；仅配置B，先115200再38400一次探测，
   按固定rover键集合读前检查，仅有差异时持久化写一次，并读回RAM/BBR/Flash。不会复制A的moving输出角色给B。

官方来源：[ZED-F9P Integration Manual R16](https://content.u-blox.com/sites/default/files/ZED-F9P_IntegrationManual_UBX-18010802.pdf)
§3.1.5.6、§3.8、型号表；[HPG1.32 Interface Description R01](https://content.u-blox.com/sites/default/files/documents/u-blox-F9-HPG-1.32_InterfaceDescription_UBX-22008968.pdf)
§3.14.1、§3.15.13–14、§3.18.1及配置接口。
双04B正常moving-base使用4072.0加匹配的MSM消息；4072.1是早期1.12的特殊需求，不为本次新增它。

## 被动现场证据及上线边界

2026-11-04现有主机WIRE3_RX日志经COBS、CRC32C及生产protobuf解码，连续39组STATUS中（采样窗口见本机证据）：
A报告UID `5d4cf24958`、receiver UART1、115200、moving_rate=1；B为零UID、UART0、baud0、proof0。
这证明当时B尚无完整通信证明，不能据此确定是波特率、UBX、供电或接线中的哪项原因。
解析只读取已有日志，未另开串口或发送UBX。

本次不烧录、不复位或改变在线设备。须成对部署MCU及主机GPIO版，旧主机仍可能按UID/bit0拒绝。
初始化成功需观察RAM/BBR/Flash精确读回及普通relay就绪；持续原始PVT/RELPOS、主机融合接纳与运动恢复还须实机验收。
初始化失败明确保留原因，不以ACK、普通定位或离线mock代替配置成功；细节见初始化文档。
