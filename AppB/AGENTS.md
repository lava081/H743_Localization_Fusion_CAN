# APP_B 临时固件约束

本目录同时遵守工程根的 `AGENT.md`。APP_B 用于一次性验证或外设配置，
不写 APP_A、Bootloader、其它分区、选项字节或无关外设配置。

撰写或修改任何 APP_B 固件时，必须保留 `main.c` 中现有 USART1 单一接收者、
Protobuf `BOOT_ENTER_REQ`/`BOOT_ENTER_ACK`、`app_boot_enter_service()` 和
物理 ACK 发送完成后的 `boot_request_reset()`。运行期间始终能够由主机请求
返回 Bootloader，包括外设缺失、配置失败和验证任务已完成时；不得在任务完成后
停在死循环、长时间屏蔽中断或阻塞等待外设。配置任务完成后继续服务回跳协议。

优先覆盖有界的 `app_b_task_service(now_ms)` 弱函数来实现实验，新增源通过
`APP_B_SRC` 构建变量加入，保留 `AppB/main.c`。每次调用及时返回，不改变
USART1 PA9/PA10 的 1M/8N1、会话 nonce 或该接口的唯一读取者。共享数据固定容量；
任何外设超时、重试和存储写入都要有明确上限。不得发送车辆动作来测试恢复。

当前模板启用 USART1 的16字节FIFO。1M/8N1每字节10us，从空FIFO到满仅160us，
因此从一次FIFO读取到下次读取的全部工作（包括编解码、HELLO和实验hook）预算100us，
单次实验hook最多50us（HSI64MHz分别6400/3200 DWT周期）。不得放入阻塞HAL接收、
延时、Flash擦除或一次性大计算；拆成有限状态步骤，持续让维护循环运行。超出hook
预算会锁存暂停实验hook，继续处理回Bootloader请求；RX间隔超限或UART错误会丢弃
FIFO/未完成帧以重同步。`app_b_maintenance_diagnostics`保存累计计数及max周期，
APP_B HELLO的init_status位0/1/2分别指RX错误/服务间隔超限/实验hook已暂停。
这些是软件预算和观测值，尚无物理UART、最坏中断或外设任务的实机时延验收；
实验若无法满足预算，应另实现固定容量DMA/IRQ接收并验证，不能删掉回跳服务。

APP_B 必须以 APP_B linker 构建，并使用与当前 Bootloader 布局一致的镜像包；
不能把 APP_A 或旧 `0x08000000` 的 BIN 当作临时程序烧入。烧写和运行 APP_B
不会改写 APP_A；普通复位由 Bootloader 默认启动 APP_A，不将 APP_B 设为永久默认。
源码/离线验证与实机烧写、运行结果分别记录。
