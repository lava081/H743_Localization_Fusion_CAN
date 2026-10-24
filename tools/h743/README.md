# H743 全片发布工具

当前 H743 的 2 MiB 用户 Flash 仅保存应用。发布入口不备份旧 Flash，按一次覆盖两个 bank 的 EraseChip、指定 BIN 写入、显式复位、一次完整 `BIN + FF` 验证执行；UID、RDP、启动选项、暂时调试看门狗冻结与失败处置仍须核对。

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
