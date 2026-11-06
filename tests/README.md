# 当前 H743 C 基线回归

这些测试仅在主机编译运行，不接触车辆、串口或Flash。当前C基线仍在线；后续固件替换完成实机验收前，
保留与在线实现对应的必要行为回归。

保留的验证按当前故障风险组织：

- raw传感器：GNSS/YB字节流校验、丢失恢复、身份和年龄；物理轮速脉冲解码及编译期SI几何。
- 传输：COBS/CRC32C、必填Protobuf、有界RX/TX队列；仅运行实际1KiB主机RX几何的relay wire场景。
- 时间：PPS捕获/回绕/过捕获，GNSS同源cohort、UTC seed单次账本与实际TX完成屏障。
- GNSS：B一次配置、GPIO来源绑定、只读审计与配置/RTCM物理TX所有权，CRC/TTL/重放和故障恢复。
- Boot：随机启动身份、运行时维护请求、分片CRC/重传、无效/未提交镜像拒绝及分区边界。
- UART/DMA：仓库HAL接收/中止/时钟适配的实际函数，有限MMIO mock验证竞态与丢完成恢复。

删除的旧MCU融合、手工粗航向、DR、旧CAN、文本LOC及三帧generation不属于当前collector职责。
相应历史实现可从Git取回；不保留只为这些退役功能服务的fixture、工具或目标。

`make test BUILD=build/validation`与`make test-sanitize BUILD=build/validation`运行同一组当前C基线。
通过只证明离线契约，不能证明物理采样时间误差、实车定位精度或最坏执行时间。
