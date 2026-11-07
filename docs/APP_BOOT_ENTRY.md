# 运行时返回 Bootloader

APP_A 与 APP_B 始终保留 runtime-v3 Protobuf BOOT_ENTER_REQ249/ACK250：22B 事务头、当前
boot nonce、请求序号、16B request nonce，CRC32C/COBS 外层不变。请求匹配当前会话、nonce、
有限期限及重放记录后，由唯一 TX owner 发送 ACK；只有匹配回执的实际 UART TC 成功才能
写一次性 RTC marker 并 SYSRESETREQ。编码入队或 DMA 搬运完成不能替代物理 TC。

实现位于 `rust/boot_contract/src/runtime.rs`、collector 的 Boot 事务服务及平台备份寄存器
边界。Boot 在 HAL 时钟初始化前消费 marker，避免初始化清备份域后丢失维护请求。
没有请求的普通启动默认 A；维护请求/已 claim 的 Boot 空闲 30 秒后恢复完整 A。

主机的唯一 native UART owner 通过受限维护租约关闭串口，再由 CLI 独占 460800 8N1。
结束或断开归还同一 owner。正常维护不能同时保留两个读者，也不能启动第二条车辆控制路径。
设备已确认处于 Boot 时才用显式 `--already-in-boot`；它不是失败后的自动兜底。

```sh
python3 tools/h743/h743_boot_cli.py info \
  --maintenance-socket /path/to/h743-gnss-relay.sock.boot --baud 460800
```

APP_B 是一次性外设配置/验证固件，仍必须保持 `h743_app_b::run` 外层服务。
hook 每步最多 50us；外设等待拆成有限状态步骤，超预算暂停 hook，继续维护。
HELLO init_status 的 bit0/1/2 分别为累计 RX 错误、维护间隔超过 100us、hook 超时暂停；
与 APP_A init_status=0 的初始化语义不同。hook 成功、失败或空闲都不能关闭 Boot 回程。
见 [APP_B 代理合同](../rust/app_b/AGENTS.md)。
