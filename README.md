# H743 原始 GNSS / IMU / 物理轮速采集转发

产物目录见[构建、安装与日志约定](../docs/artifact-layout.md)，维护前阅读[代理约束](AGENT.md)。

当前 H743 仅采集、解析并转发原始观测；Jetson 承担空间定位与融合。APP_A 不运行
导航 pipeline、航向 observer、DR、轮速来源选择或 CAN，不生产旧融合位置、航向、
TIMED_STATE、NAV_DIAG、HEADING_DIAG 或 selected WHEEL，也没有融合失败回退旁路。
主机 FAST-LIVO2 使用 MID360s 内置 IMU；H743 六轴观测保持独立原始采集。

现行 C collector 的 RAW_IMU 为100Hz，RAW_WHEEL/CLOCK_REF为20Hz；GNSS、配置审计、
NTRIP/RTCM中继和健康诊断保留原身份、时间和质量门控。UART使用标准 Google Protobuf、
COBS/CRC32C/session envelope，不提供文本业务串口。当前已验收基线为
`h743-collector-no-can-v5-20261105`，主机UART为1M。镜像回读与功能验证结果分别记录。

## 当前接口与维护

- A固定为USART2 PA2/PA3的moving base，B固定为USART3 PB10/PB11的rover。
  接收机UID仅供诊断，不选路、不作身份白名单。B已更换为F9P-04B。
- B曾由主机完成一次21键RAM/BBR/FLASH持久配置并精确读回；启动诊断与当前数据资格分开。
  更换接收机的流程见[B配置](docs/GNSS_B_ROVER_INIT.md)。
- RTCM经主机唯一H743串口owner、Protobuf分片及MCU有界单槽转发到GPIO固定A路；
  配置/转发共用唯一GNSS TX owner，UART TC成功不等于接收机解算接纳。
- PPS使用实际捕获、同源GNSS证据和单次coarse UTC seed；证据失效时撤销时间资格，
  不把软件报文验证时间当成已知物理采样误差界。
- 双天线vehicle heading仅在驱动应用一次+180°安装转换；保留原始基线与粗尺度门控，
  不对原始IMU套用历史人工粗航向偏移。完整安装与精度仍需独立标定。
- 物理轮速按已确认650mm外径、每圈160个运动事件脉冲构建；运行时不自动改径。

协议见[PROTOCOL.md](docs/PROTOCOL.md)、[raw collector契约](docs/RAW_COLLECTOR.md)、
[原始GNSS](docs/RAW_GNSS_HOST_FUSION.md)。
历史MCU融合、粗航向、CAN与单APP整片烧录不再作为当前维护入口，相关历史实现从Git查阅。

## 构建与必要回归

C基线需要ARM GCC/newlib和GNU make，构建命令不操作设备：

```sh
make TOOLBIN=/path/to/toolchain/bin BUILD=build/firmware
make test BUILD=build/validation
make test-sanitize BUILD=build/validation
```

当前C回归仅覆盖仍在线的raw采集、Boot完整性、时间、有限队列、RTCM与UART/DMA恢复。
逐项用途见[测试说明](tests/README.md)。退役MCU融合、旧文本输出、旧CAN、人工粗偏移、
三帧融合generation及稀疏SWD回放测试已删除；不再用历史功能测试数量代表当前功能覆盖。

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

## 发布边界

常规升级只擦目标APP槽；首次Boot迁移另行审核完整布局与实际MCU UID、容量、保护和启动选项。
不读取旧Flash作备份，不自动回滚或重复擦写。写入后按选定范围逐字节读回，并核对运行构建ID、
主机接收、网页和录制的同源语义。镜像读回不能替代采集与实机负载验收。

CLI与只读维护工具见[工具说明](tools/h743/README.md)。底层SWD共享实现仅服务明确审核的首次迁移，
不能作为当前APP升级入口。用户数据、候选与自动证据保留在根`.runtime/`，不入Git。
