# H743 Rust 维护工具

日常更新只用 `h743_boot_cli.py`，Boot 线速默认 460800 8N1。它支持包清单、只读计划、
Boot INFO、所选 APP 分片更新/CRC 重传/COMMIT/RUN，以及明确 ABORT，不写 Boot 或另一槽。
运行中的 APP 经 `app_boot_wire.py` 的匹配 Protobuf ACK 返回 Boot；唯一 native 串口 owner
以 maintenance socket 有限租约交接 UART，结束后归还。仅明确访问旧设备时使用独立
`--app-baud`/`--baud` 覆盖，不保留旧 C 实现或自动降回 1M。

```sh
python3 h743_boot_cli.py plan --slot A --image /path/app-a.bin --sha256 <expected-sha>
python3 h743_boot_cli.py flash --slot A --image /path/app-a.bin --sha256 <expected-sha> \
  --maintenance-socket /path/h743-gnss-relay.sock.boot --baud 460800
```

`build_factory_image.py` 只构造/审计初装完整布局，不接设备。`h743_flash_factory.py` 是
另行审核的首次安装入口：默认离线，执行必须提供绑定源码/镜像/几何收据/主机 ABI/目标身份/
新鲜维护边界的完整合同。共享 `h743_flash_backend.py` 只保留该入口所需物理操作，无独立 CLI、
旧单 APP/sector 出版或 backup/rollback 旁路；普通更新不能调用它。

协议源与生产生成工具保留；自有测试、PTY peer 与冻结测试输入已清理。
`capture_maintenance_guard.py` 继续负责 host 绑定和所有权证据。
