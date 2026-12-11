# H743 Rust 工程维护约束

修改前阅读 README.md、docs/INS_REQUIREMENTS.md、docs/PROTOCOL.md，以及相关子目录约束。
保留已有未提交工作。当前生产源码仅 `rust/`；不要恢复旧 C/HAL、MCU 融合或 CAN 实现。
主机负责空间融合，H743 只输出原始观测、配置/转发和时钟证据。

## 类型、所有权和资源

- 业务 crate 保持无 unsafe；用固定数组、Receiver/TxPort 等枚举和唯一发送所有者表达内部不变量。
  不添加重复校验、静默兜底或平行镜像状态。保留外部帧长度、CRC、nonce/epoch、重放、Flash
  范围和真实 TC 等信任边界校验；它们不是可删除的内部防御。
- unsafe 仅限平台真实 MMIO、DMA、Flash、异常与跳转边界，说明资源所有者和调用不变量。
  不用泛用 safe 包壳掩盖别名或并发问题，不使用 unsafe steal 取得别人拥有的外设。
- 固定容量、无堆运行时；ISR 不解析、不格式化、不分配。前台每轮工作量有限，定相位单调期限
  迟到跳过，禁止追赶补发。UART/DMA、ADC 半缓冲和 PPS 的连续性丢失必须撤销相应资格。
- 保留原采样与报告率、有限队列、过期和带宽账本；不以扩队列、降频、改有效期或调 IRQ 掩盖问题。
  有限循环和平均频率不能证明物理或调度最坏时延。

## 观测与时间

- A 固定 USART2 PA2/PA3，B 固定 USART3 PB10/PB11；接收机 UID 仅诊断，不作角色或准入条件。
  空间安装转换由主机应用一次；原始 IMU 不套旧人工航向偏移，轮速不混入 CAN/GNSS 派生速度。
- RAW_IMU 100 Hz 是发布刷新，当前物理 RAW 身份约 25 Hz；MAG 10 Hz 使用同一 RAW 身份，
  wheel/CLOCK_REF 20 Hz。序号、原接收时间、有效位和未知物理误差必须保真。
- 前轮 80 齿/160 个运动事件脉冲，外径由正式构建显式 profile 的 wheel_radius_m 换算，当前
  650 mm。运行中不读配置或自动改径；GNSS/融合/CAN 结果不能冒充独立轮径真值。
- PPS 是实际 TIM2_CH1 捕获；GNSS 同源 cohort、UTC seed、probe 和 RTCM 都保留原会话、
  有限期限与真实发送完成证据。LOCKED/ESTIMATE 不是同步总精度保证。

## 构建、维护和验收

- 使用固定工具链/Cargo.lock 与真实生产 Rust 模块；自有测试和 fixtures 已按维护要求清理。
  变更后检查 host/ARM 编译、协议生成与严格 Clippy；生产输入改变时审计 ARM release ELF/向量/启动段。
  纯删除旧实现与测试工具改造不要求重新烧录已验固件。
- 正式 release 同时显式指定 WHEEL_PROFILE 与 WHEEL_PROFILE_SHA256，保留生成几何与收据。
  profile 只在构建时读取，不能无提示选默认私有配置。
- Boot 稳定后 APP 更新全部使用 460800 Boot 串口更新器，只擦选定 APP；保护 Boot、另一槽和
  保留的 32B commit 区。ACK 必须真实 TC 完成后才跳转，APP_B 始终服务返回 Boot。
- 初装完整 factory 布局单独核对 UID、容量、保护、启动选项和源码/主机 ABI；默认工具只离线。
  不备份旧 Flash、不自动回滚、不自动重刷、不写选项字节。不要把裸 APP 当全片镜像。
- 本任务获授权的构建/重载/上线直接执行，不以停车或人工确认作统一前置条件；常规检查只读，
  不发车辆动作。保留唯一 CAN 控制 owner，若开发停止过控制则必须恢复并做软件及被动 CAN 核查。
- 区分源码实现、离线验证、现场运行、代表性负载与实车运动精度。静止无轮脉冲时不伪造方向或
  kinematic valid；短窗口、hAcc、CRC 或 mock 不能证明整车厘米级精度。

本仓库支持独立构建并由 GitHub Actions 自动产出经审计的 Release 固件包（`h743-firmware-<tag>.tar.gz`）与静态 `h743-probe-rs` 烧录后端；整车项目主机端不保留本地交叉编译链与构建中间产物，直接消费 GitHub Release 产物。本地构建输出仅放被忽略的 `build/`，私密配置与现场证据不提交入库。
