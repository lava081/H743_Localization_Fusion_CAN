# 运行中的 APP 返回 Bootloader

本接口用于 APP_A 和 APP_B 的显式维护操作。既有 USART1 PA9/PA10、
1,000,000 baud/8N1、唯一接收者、COBS 和 CRC32C 保持。没有 GNSS、UTC、
定位、车速或停车门槛；退出由主循环处理，不从中断或业务函数直接跳向其它向量表。

## Protobuf 请求与真实发送完成

唯一协议源为
[`h743.proto`](../../yinxicar-tree-support-main/protocol/h743/v3/h743.proto)。
新增两个按需事务，均用22字节事务头，头中携当前有效 MCU boot nonce 和非零 request ID：

| kind | Protobuf required 字段 | 最大线帧 |
|---|---|---|
|249 `BOOT_ENTER_REQ`|`bytes request_nonce`，精确16字节且非零|46B|
|250 `BOOT_ENTER_ACK`|相同的 `request_nonce`；`uint32 status=0`|48B|

请求只有在完整 envelope CRC、当前 boot nonce、typed required 字段和长度校验
通过后才接纳。重复 pending 请求不续期、不再次入队；最近16个已接纳 nonce
用固定环拒绝重放。环会回收，通信失败不会耗尽本次启动的退出额度。
它是有限事务去重窗口，不是无限历史存储或固件签名认证。

`app_boot_enter.c` 在500ms期限内用现有有限 TX 队列请求 ACK。APP_A 的 ACK
用现有 urgent 插入规则排在物理在途帧之后，不增加队列容量或改变普通业务周期。
主循环只在**该 ACK 的精确 boot/request ID/request nonce**对应的物理 TC 成功后
调用 `boot_request_reset()`。仅成功编码、入队、主机 write 返回、其它 ACK 完成、
错误或期限外的 TC 都不能触发复位。未及时完成的请求退休并维持应用运行。

共享 API 写入 Bootloader 校验的一次性 backup-register marker，再执行系统复位，
让 Bootloader 从复位上下文工作；不从活动 DMA、异常栈或运行任务中直接改 MSP/PC。
Bootloader 的布局、镜像校验和开机选择规则见 [Bootloader](BOOTLOADER.md)。

## Jetson 唯一串口 owner 与 CLI

`h743_localization_native` 的同一个串口线程拥有 `BootMaintenance`，不另起串口
读取者或 ROS 进程。只接受与节点同 UID 的0600 Unix `SOCK_SEQPACKET` 连接。
每轮最多读取一条512B维护消息，解析深度8；没有新增等待、队列、普通工作线程
或 CAN/调度配置。维护请求只要求3秒内收到的有效 HELLO 与当前非零 boot nonce，
不要求 PROBE、CLOCK_REF、PPS、counter_known 或定位数据；APP_B 的 HELLO-only
模板同样可以通过这个入口退出。

`boot_maintenance_socket` 可显式指定；为空且有 `gnss_relay_socket` 时，默认是
后者路径加 `.boot`。sd9 现有路径对应：

```text
/home/nvidia/Intelligent-Autonomous-Vehicle/.runtime/config/sd9/h743-gnss-relay.sock.boot
```

同一客户端连接维持整个流程：

1. CLI 发送 `{"op":"enter","token":"32位非零小写hex","lease_ms":300000}`。
2. owner 发 Protobuf249、等待匹配250，再关闭自身串口 FD、撤旧 probe/relay/定位关联。
   仅在关闭后回复 `{"op":"ready","token":...,"device":...,"baud":1000000,"lease_ms":...}`。
3. CLI 才独占打开返回的串口，执行 Bootloader 协议。
4. CLI 完成或失败后先关闭串口，再发送 `{"op":"release","token":...}`；
   owner 回复 `released` 并恢复接收。客户端异常断开或租期到期同样恢复。

租期允许1..600秒，CLI默认300秒；总 IO deadline 不超过租期。串口双方均使用
排他 flock，CLI 还设置 `TIOCEXCL`，未释放的串口不会被恢复线程抢读。恢复不是
固件回滚：APP_A 无效时 Bootloader 继续等待，主机不能据节点仍运行造出有效定位。

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py flash \
  --maintenance-socket /absolute/h743-gnss-relay.sock.boot --slot B \
  --image /absolute/app-b.bin --image-manifest /absolute/app-b.manifest.json
```

完整 CLI 参数与 dry-run/manifest 命令见 [工具说明](../tools/h743/README.md)。
无原生 owner 的维护场景可用 CLI 的 `--direct-enter`：独占串口后，通过
`app_boot_wire.enter_bootloader()`读取 HELLO、发送249并验证250，再切换到 Bootloader
协议。不能在原生 owner 在线持有串口时并行使用 direct 模式。

## APP_B 模板

[`AppB/main.c`](../AppB/main.c) 只初始化维护 UART、健康 boot nonce 与有界循环。
默认任务为空；实验优先在 `app_b_task_service(now_ms)` 弱函数中实现，并保留模板。
APP_B 不生成弱 nonce；健康 nonce 无法建立时立即用共享 marker/reset 回 Bootloader，
不进入一个无法通过协议退出的实验循环。

所有 APP_B 固件必须遵守 [`AppB/AGENTS.md`](../AppB/AGENTS.md)：实验进行中、
外设失联和任务完成后，都持续处理回跳请求。USART FIFO16字节在1M/8N1下仅有
160us理论容量，模板的总 RX service gap 软件预算100us、单次 hook50us；DWT
记录最大间隔，hook 超预算会暂停实验而保留维护循环。RX超间隔/错误丢弃当前 FIFO
与未完成帧重同步。APP_B HELLO `init_status` 位0/1/2分别为RX错误、RX服务间隔
超限、实验暂停；详细计数见 `app_b_maintenance_diagnostics`。

## 验证与边界

生产 C 回归覆盖旧 boot、非法/缺字段、零 nonce、重复不续期、CRC/PB契约、ACK
实际完成关联、迟到/错误完成、计时回绕，以及超过48次发送超时后的正常退出能力。
主机回归覆盖同 UID 的维护事务、错误 ACK、未就绪、事务超时和租期到期。
真实 native 节点加私有 DDS/PTY，以没有 PROBE 或传感器数据的 HELLO-only APP_B
完成 enter→物理 ACK 模拟→唯一串口释放→生产 CLI Boot INFO→release 恢复；
客户端异常断连后同一节点也能恢复读取。测试没有访问实车串口或执行实机复位。

APP_A 原有传感器采集与转发周期、队列、IRQ 与 CAN 预算不变。维护 ACK 增量最多48B，
为显式事务；不能从线速和离线回归推断实际 IRQ、HAL、外设 hook 的 WCET。
新布局和回跳协议尚须成套烧录部署并验证物理 UART、复位 marker 与代表性负载。
硬件 RNG、复位域或 UART 已故障的情形不能由离线仿真证明可恢复。

2026-11-05远端整合后，APP_A为collector-only（HELLO capability bit1），
原始GNSS16/IMU17/物理轮18及Session的HELLO/CLOCK_REF/独立probe资格保持。
维护使用独立HELLO ledger及250 ACK账本，HELLO-only APP_B不获得RAW、relay
或时钟资格；249/250不进入普通遥测序号水位。计数器/session重建会同时取消
尚未完成的boot请求，旧ACK物理完成不能触发新会话复位。

TIM2维护fallback在时钟/DMA切换后先丢弃到COBS分隔符。两个维护客户端仅在
kind249请求前额外发送1B空delimiter，再发送完整46B上限请求；正常probe/RAW/relay
帧不变。Direct CLI与native PTY均从discarding状态验证首个维护请求成功。
APP_B在RNG及DWT预算使用前验证CYCCNT确实推进；失败立即请求复位回Bootloader。

## 已在 Bootloader 的恢复接管

APP_A无效，或升级失败后CLI已归还串口时，设备可能仍在Bootloader持续报告
固定BOOT_FAIL；native会重新持有唯一串口，但没有APP HELLO。此时显式使用：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py info \
  --maintenance-socket /absolute/h743-gnss-relay.sock.boot --already-in-boot
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py abort \
  --maintenance-socket /absolute/h743-gnss-relay.sock.boot --already-in-boot
```

该选项与`--direct-enter`互斥，向同一0600/same-UID维护socket发送
`op=acquire_bootloader`。owner取消现有采集/probe/relay账本并关闭FD后，
回复`mode=bootloader, application_acknowledged=false`的普通有限租约；
不发送249、不请求MCU复位，也不建立collector/raw/relay资格。CLI必须先收到
并校验真实H7BL INFO的布局、会话和当前事务状态，才允许abort、flash或run。
默认`enter`仍始终要求APP HELLO和匹配ACK，不会自动降级为此模式。

若误将仍运行APP的设备选成该模式，CLI只发送有限超时的H7BL INFO，
不会发送249来重启APP；失败后按原规则关闭串口、release并恢复同一owner。
ABORT只取消Bootloader事务，不擦写Flash；重新刷写或运行哪一槽仍需显式CLI命令。
无APP HELLO/固定BOOT_FAIL下的真实native+生产C Boot core+生产CLI PTY
已验证INFO、ABORT、反复归还/重新接管，以及误选APP无复位的有限失败。
