# H743 烧写工具

## Bootloader 串口分区更新

新布局使用 H743 2 MiB 内部 Flash，按 128 KiB 擦除扇区划分：

| 分区 | 起始地址 | 分区大小 | 用途 |
|---|---|---|---|
| Bootloader | `0x08000000` | 128 KiB | Jetson USART1 串口维护、校验和启动 |
| APP_A | `0x08020000` | 1664 KiB | 现行定位固件；无烧写任务时默认启动 |
| APP_B | `0x081c0000` | 256 KiB | 临时验证或一次性外设配置固件 |

每个 APP 分区末尾 32 字节由 Bootloader 最后写入有效性记录，BIN 最大长度为分区大小减 32。
BIN 必须按所选 APP 起始地址链接；CLI 在打开串口前检查容量、MSP、Thumb Reset 向量与 SHA256，
不能把旧 `0x08000000` 应用或 APP_A 镜像直接写成 APP_B。

从统一仓库根执行以下命令。`plan` 只检查本地镜像，不打开设备、不擦写：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py plan \
  --slot A --image H743_Localization_Fusion_CAN_Final/build/app-a/H743_Localization_Fusion_CAN_Final.bin
```

`make` 生成的 `.image.json` 将 slot、链接地址、长度、向量、CRC32C 和 SHA256 绑定到 BIN。
也可用 `package --slot A --image /path/app.bin --output /path/app.image.json` 生成该可审查描述。
烧写时传 `--image-manifest` 或显式 `--sha256` 可在串口接触前核对所选产物。

常规主机进程运行时，使用它的维护 socket。native owner 先经标准 Protobuf 请求 APP 复位进入
Bootloader，收到匹配 ACK 后关闭串口，并在有限租期内暂停重连；CLI 在同一维护连接内完成烧写，
先关闭串口再释放租期，owner 随后恢复接收。该命令不停止车辆服务：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py flash \
  --maintenance-socket /absolute/runtime/h743-relay.sock.boot \
  --slot B --image /absolute/build/app-b.bin --image-manifest /absolute/build/app-b.image.json
```

socket 默认为配置的 `gnss_relay_socket` 加 `.boot`，以实际部署参数为准。
默认维护租期 300 秒，`--lease-ms` 可在 1000..600000 范围指定；事务使用同一单调总截止时间，
不会在租期到期后继续发送。默认单请求期限 5 秒、BEGIN 扇区擦除 180 秒、COMMIT 校验至少 30 秒。
维护租期必须覆盖所选擦除和提交期限；大镜像或较慢链路可按预算增大租期。

如果前一次更新退出后 H743 已经留在 Bootloader，或 APP_A 无有效镜像而持续输出 BOOT_FAIL，
native owner 恢复占用串口后不会获得 APP HELLO。这时必须显式增加 `--already-in-boot`，
请求 owner 仅释放 UART、不发送 APP 的 249 请求，也不复位 MCU；CLI 随后必须实际读到合法
H7BL INFO 才能进行 ABORT、烧写或 RUN。默认维护方式仍要求 APP 应答，不能自动跳过。
若错误地对运行中的 APP 选择该模式，INFO 有限超时后释放租期，不发送 APP 复位或擦写命令。

已由唯一 owner 释放的串口，可直接访问正在等待的 Bootloader（USART1，PA9 TX/PA10 RX，1 Mbps、8N1）：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py info --device /dev/ttyH743
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py flash \
  --device /dev/ttyH743 --slot B --image /absolute/build/app-b.bin
```

若串口已释放、当前运行的是支持维护协议的 APP，增加 `--direct-enter` 即先完成
HELLO/BOOT_ENTER_REQ/BOOT_ENTER_ACK 握手。示例从临时 APP_B 返回默认 APP_A：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py run \
  --device /dev/ttyH743 --direct-enter --slot A
```

INFO 现返回 44 字节（11 个小端 uint32）：原有 layout、session、A origin/capacity、B origin/capacity、
chunk 上限之后，是 `next_sequence`、`state_flags`、`selected`、`offset`。
状态位 0/1/2 分别表示接收中、故障、待执行意图；selected 为 0/1/2（无/A/B）。
新 CLI 进程从设备报告的 next_sequence 接续当前 Boot session，INFO 本身不清状态或重置序号。
因此客户端退出后不需要为恢复序号而物理复位。

更新中断时，默认 `flash` 不会抢占已有 selected/receiving/faulted 任务。显式 `abort` 只清任务、
故障和待执行状态，不擦写 Flash，不换 session，不回退序号；半写镜像仍无效。
例如取消 B 的半写任务并运行完整 A，可由两个新的 CLI 进程在同一 Boot 会话中完成：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py abort \
  --maintenance-socket /absolute/runtime/h743-relay.sock.boot --already-in-boot
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_boot_cli.py run \
  --maintenance-socket /absolute/runtime/h743-relay.sock.boot --already-in-boot --slot A
```

要明确取消旧任务后重新烧写 B，使用 `flash --abort-incomplete --slot B ...`。
这会先发送严格当前序号的 ABORT，再擦写显式选定分区；该选项不用于自动重试整次更新。
ABORT 丢应答时只重发相同请求以获得缓存 ACK，旧 ABORT 不能重放清除后续新 BEGIN。
已 COMMIT 成功而尚未 RUN 的完整镜像可由新 CLI 直接 `run --slot B ...`，无需重刷。

每条烧写命令只处理显式指定的 APP 分区，不能更新 Bootloader、启动选项或另一 APP。
H7BL 协议按帧校验 CRC32C、boot session、序号和严格递增 offset；主机采用 stop-and-wait。
COMMIT 要求镜像读回 CRC、向量和最后的有效性记录全部通过，确认后仍留在 Bootloader。
CLI 收到提交 ACK 后自动发送独立 RUN；Bootloader 发完 RUN ACK 后启动此次分区。
分离两步使 COMMIT ACK 丢失时仍可取回缓存 ACK。CLI 的 `commit_acknowledged=true`
表示提交已确认，`run_acknowledged=true` 表示执行请求已确认；`application_running_verified=false`
明确表示尚未验证应用业务，串口 ACK 不等于定位或外设配置验收。
APP_B 本次运行不会成为永久启动项，之后无任务重启仍默认 APP_A。若 APP_A 无有效镜像则留在 Bootloader。

传输帧 CRC 失败时，Bootloader 发专用 RETRY，携带期望序号和当前 offset；只有 CRC 通过的完整请求
才进入写入状态机。CLI 收到合法 RETRY、响应 CRC 失败或等待 ACK 超时，会原样重发同一序号的
完整请求，默认最多重传 3 次（`--retries 0..8`）。接收方对已接纳的最近同帧只重发缓存 ACK，
不会再次擦扇区或编程同一 flashword；CLI 不根据 RETRY 的 offset 跳片。
会话/序号/分区不匹配、Flash 错误与最后镜像 CRC 失败均终止，不能通过重传掩盖。
重传预算耗尽后不再发送新的 DATA/COMMIT。出错后本次目标分区可能无效；另一 APP 与 Bootloader
不在擦除范围。若已提交而最后 RUN ACK 丢失，应用可能已经执行，CLI 明确报告执行状态未知，
不因此重擦镜像。再次维护时通过 INFO 接续当前会话；有未结束任务则显式 ABORT，
不隐式复位、改分区或重擦。不同的新 Boot session 仅由设备实际重新启动建立。

默认 APP_A 无有效镜像时，Bootloader 留在串口服务并每秒输出完全固定的 `BOOT_FAIL` 帧
（opcode `0xf0`、slot A、INVALID_IMAGE、seq/session=0、空 payload）。CLI 记录该状态，
继续等待正常 INFO/事务 ACK，不会把它误判成当前烧写请求的应答，也不自动改为启动 APP_B。

首次由旧全片应用迁移到该布局，需要单独安装 Bootloader 与匹配 APP 的工厂镜像；串口 APP 更新命令
不能替代首次 Bootloader 安装。首次实机安装、串口固件更新、业务恢复与代表性负载验收分别记录，
源码/离线通过不表示已改变当前板卡 Flash。

CLI 离线回归（真实 PTY、模拟 Flash，不访问物理设备）：

```sh
python3 -m unittest discover -s H743_Localization_Fusion_CAN_Final/tools/h743 -p test_h743_boot_cli.py -v
```

其中包含 CLI → PTY → 生产 `boot_protocol.c`/`boot_core.c` 联调，验证提交记录、APP_B 写失败保留 APP_A、
读回失败不跳转、CRC RETRY 与相同请求恢复不重复擦写、重传预算耗尽不提交、BOOT_FAIL 异步状态，
以及 APP 标准 Protobuf 入 Bootloader 握手。另覆盖独立 CLI 进程的 INFO 序号接续、
中断/故障后显式 ABORT→重刷或 RUN A、丢 ABORT ACK 与旧 ABORT 重放，
以及 `--already-in-boot` 通过维护 socket 重新接管 UART 后恢复。
临时 C peer 构建到 `build/boot-cli-validation/host/`，不随源码提交。

## 旧全片应用发布工具（历史布局）

以下工具及历史合同针对 `0x08000000` 起始、占用 2 MiB 的旧单应用布局。
它会 EraseChip 覆盖两个 bank，**不得用于新布局的常规 APP_A/APP_B 更新，也不得把 slot BIN 传入此入口**。
新布局首次安装使用其独立工厂镜像流程；以下历史记录与合同不构成新布局部署授权。
该历史发布入口不备份旧 Flash，执行全片擦除、指定 BIN 写入、显式复位、完整 `BIN + FF` 验证；
UID、RDP、启动选项、暂时调试看门狗冻结与失败处置仍须核对。

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/h743_flash_application.py --contract /path/to/reviewed-contract.json --contract-sha256 <sha256> --output /path/to/new-journal
```

省略 `--execute` 只做离线检查；真实执行应由现场维护协调者在车辆停稳、驱动禁用、唯一串口读取者已停止且配套代码审核通过后添加 `--execute`。`h743_flash_publisher_sector.py` 是固定 SHA 的共享 backend，原文保留以维持已审核依赖；整片入口不会调用其中的扇区擦除或扇区补丁路径。

在正常健康维护中，先由现场唯一协调者确认停稳、驱动禁用，并暂停当前 H743 串口 owner 的全部线程。`capture_maintenance_guard.py` 只观测，不负责暂停进程。若 control 与当前 INS 来自不同安装 stage，显式指定两套已完成且通过的 ABI：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/capture_maintenance_guard.py \
  --profile /absolute/private/current-profile.json \
  --abi /absolute/current-control-stage/ABI-PASS.json --abi-sha256 <当前control_ABI_SHA256> \
  --ins-abi /absolute/current-selected-ins-role/ABI-PASS.json --ins-abi-sha256 <当前INS_ABI_SHA256> \
  --paused-pid <当前串口owner_PID> --output /absolute/new-maintenance-observation \
  --execute-observe --operator-maintains-parking
```

`--ins-abi` 与 `--ins-abi-sha256` 必须成对；路径和哈希取自实际已选择且正在运行的 INS role，不能固定使用历史组件目录。两套 ABI 必须绑定同一当前私密 profile；control 和暂停的 INS 分别核对精确安装路径、库存及实际 ELF 哈希，观察前后再次核对。各自的源码、协议文件和 ROS 类型文件独立校验，ROS 字段及常量布局须一致。这只证明本次维护健康条件，不证明新旧 UART 协议相同或融合验收通过。control 与 INS 同 stage 时省略这两个参数，保留原单 ABI 严格模式。

将新生成的 `fresh-flash-guard.json` 描述符绑定到本次合同 `fresh_guard`。维护 guard 中的 INS ABI 指向当前暂停的 owner；合同 `abi_pass`、`stage_source_manifest`、`public_proto` 和 `firmware_bin` 指向本次待部署的目标组合，两个来源可以不同，必须分别按实际哈希绑定。先完成合同离线检查，再由现场协调者执行一次全片擦除、一次指定 BIN 写入及一次完整 2 MiB `BIN + FF` 读回校验；不读取旧 Flash 作备份，不自动重刷、回滚或重复擦写。失败由 root 保留现场并处置。随后恢复所选目标 INS role，并用目标 ABI 与同一合同/发布日志采集新鲜只读收据。

合同和私密运行配置放在统一仓库根目录的 `.runtime/` 下，不纳入版本控制。pyOCD 位于 `.runtime/vendor/pyocd/`，其余工具链按当次合同指定；合同必须绑定实际库文件哈希、所选固件及配套 ROS 安装信息。操作说明同时见 [H743 工程 README](../../README.md)。

以下命令从统一仓库根目录执行。离线回归不会探测 USB 或操作实车设备：

```sh
python3 -m unittest discover -s H743_Localization_Fusion_CAN_Final/tools/h743 -p test_flash_application.py -v
```

其中真实 pyOCD Flash API 状态机用例读取 `.runtime/vendor/pyocd/` 中固定哈希的上游源码，并使用模拟 target；缺少该依赖时明确跳过对应用例。`fixtures/` 中受控的模拟身份属于测试输入；预编译算法、内核模块、固件、自动审查报告和发布日志均为本机忽略产物，不入 Git。算法机器码从已核对哈希的上游依赖读取，不以二进制、整数数组或其他文本编码随仓库保存。离线结果与实板全片发布、整车同步及负载验收分别记录。

RAM 算法装载前先确认暂停状态与临时调试看门狗冻结，保留应用上下文快照，再显式执行 `SYSRESETREQ` 并读回精确的 `HALTED` 状态。随后写入并读回 `PRIMASK=1`，核验特权 Thread/MSP、`IPSR=0`、`CONTROL=0`、Thumb 状态及 `BASEPRI=FAULTMASK=0`；同时核验 I/D cache 关闭、MPU 关闭、无 FP lazy-active 状态、DTCM 使能、复位向量和软件看门狗基线。任何一项不符即拒绝装载。复位后重新建立主机侧 Flash 对象，避免在先前异常上下文执行 `UnInit`；实际 EraseChip 前持久化可能已擦除标记。

首次阶段错误在 cleanup 或恢复复位之前记录故障快照，包含 fault 状态、CPU/屏蔽寄存器、cache/MPU/FPU、Flash/看门狗状态和 `RCC_RSR`，并记录阶段及快照的单调时钟时间。RCC 复位标志保持 sticky，不清除，也不能凭单个标志判定根因。失败不自动复位重试、回滚或额外擦写。没有旧 Flash 备份，不能声称自动回滚或完整内容未变；
即使准备或 Init 在破坏性 API 前失败，也保留该证据边界。由 root 负责处置，核对身份/选项后
确认 `HALTED` 并保留临时调试看门狗冻结；无法确认时明确记录状态未知。

这次 RAM 上下文修复的本机审查入口为 [HANDOFF.json](../../../.runtime/evidence/firmware-deployment/20261024-rng/tool-initialization-fix/HANDOFF.json)（SHA256 `09a1393d15fef4cd38f8876656b9d962930e66f1d671aaaac2046493a2c7db30`）。它与实际发布日志一样受忽略规则管理。历史 `IPSR=3` 只能证明曾观察到 HardFault 上下文，尚不能确定是 IRQ 或看门狗导致；新基线不构成根因证明或实板发布通过证明。每次实际发布仍需独立完成整片读回、应用恢复与后续传感器验收。

`whole-application-contract.TEMPLATE.json` 给出 v2 执行合同字段；`execution_policy` 明确不备份、不自动回滚及 root 负责失败暂停/状态未知。旧 v1 合同禁止执行，仅保留历史只读收据校验。它带有不可执行标识和待填写描述符，不能直接用于烧录。所选固件、真实身份、当前维护门控与安装 ABI 均须先绑定并核对。

配套部署工具位于 `../../../yinxicar-tree-support-main/deployment/tools/`，包含整包启动文件渲染、外部模型/标定完整性检查和建图依赖检查；它们也由版本控制管理。只读 H743 观测入口是本目录 `observe_h743_time_pair.py`，应传入当次安装的 `--abi-sha256`，并在新会话产生后验证时间证据。

全片发布完成后，用同一合同和真实发布日志运行只读观测：

```sh
python3 H743_Localization_Fusion_CAN_Final/tools/h743/observe_h743_time_pair.py \
  --env /absolute/release/runtime-env.json --profile /absolute/private/profile.json \
  --abi-sha256 <当次ABI-PASS的SHA256> --duration 45 \
  --contract /absolute/whole-contract.json --publication /absolute/journal/result.json \
  --output-dir /absolute/new-observation-directory
```

观测器只读识别历史 `h743-whole-application-publication-v1` 和后续 `h743-whole-application-publication-v2`，校验固件、公共 proto、身份、ABI 和源码描述符，并将发布记录及同目录 `verified-full-flash.bin` 与完整 2 MiB `BIN + FF` 校验值绑定。成功收据使用 `h743-whole-application-runtime-receipt-v1`，包含真实合同、固件和整片哈希；不会伪造旧扇区 manifest。该验证只在观测结束后的普通维护路径读取小型发布产物，不进入传感器或控制回调。旧扇区合同的收据验证仍按其独立 schema 处理。

收据还要求同一实际原生进程、有效非零 MCU 会话、新鲜 HELLO 缓存与 RUNTIME、匹配 UID/build、外层 wire3 和 RUNTIME 诊断 schema2。它不替代 GNSS PPS 整秒关联、融合输入引用、其他传感器时间资格或负载验收。观测器默认 ABI 值属于历史发布，当前调用必须显式传入当次哈希。

新增只读收据边界检查：

```sh
python3 -m unittest H743_Localization_Fusion_CAN_Final/tools/h743/test_observer_whole_receipt.py -v
python3 H743_Localization_Fusion_CAN_Final/tools/h743/test_observe_h743_time_pair_offline.py
```


## 新分区首次SWD安装

当前Boot+APP_A+APP_B布局的首次安装使用`h743_flash_factory.py`，完整操作与合同边界见
[BOOTLOADER.md](../../docs/BOOTLOADER.md#首次swd分区安装入口)。默认离线，`--execute`为实际擦写。
它绑定固定2MiB factory、完整MCU生产输入与最终host安装产物，采用一次双bank EraseChip、
一次指定BIN写入及一次完整2MiB读回。guard中`can_sender_count=0`在已停止原owner后合法，
核实无重复CAN发送者即可。旧`h743_flash_application.py`及其只读运行收据适用于历史单APP布局，
不接受本次factory合同。常规APP_A/B升级继续使用前述串口CLI，不全片擦除。
