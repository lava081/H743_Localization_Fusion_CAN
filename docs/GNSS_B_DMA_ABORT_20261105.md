# B 接收机切速前的 DMA abort 完成修复

上线 v2 的只读 SRAM/MMIO 两次采样确认：USART3 报 FE（`ErrorCode=4`），
RX DMA handle 为 ABORT4/Lock1，但 DMA1 Stream1 已 EN0，LISR 为0，原
`UART_DMAAbortOnError` 回调尚未执行。切速 adapter 为 IDLE/pending1，目标38400，
实际 applied0；初始化因外层100ms期限失败，`write_attempts=0`。
这证明没有发起接收机持久配置写入，也没有取得切速完成证明。

本地 HAL 的 `HAL_DMA_IRQHandler` 只有在 TC flag 和 TCIE 同时成立时才处理
abort 完成。现场没有该 flag，因此再次调用 IRQ handler 不能恢复这次等待。
现有证据不能进一步区分 TC 未产生还是已被早先路径消费，不能据此宣称芯片故障。

v3 添加有限的 direct-byte RX 完成 poll，不通过延长期限、重发配置、制造 TC
或在应用层重置 HAL state/lock 处理此问题：

- 仅 main 中固定 USART3/DMA1_Stream1/Parent/flag bank/index 匹配的接收链可进入。
- 仅屏蔽此 DMA 的 NVIC IRQ，保存原 enable；不清 NVIC pending、不改变其他 IRQ
  或优先级。完成后仅在原本 enabled 时恢复 enable。主线程与 DMA IRQ 共用
  HAL 内的 abort 完成 helper，READY 发布在原回调之前，迟到 IRQ 不重复回调。
  新增 IRQ EN0 门控仅限有 poll 兜底的 B/Stream1；A/IMU 等其它 stream 保持
  原 HAL 的自然 TC 与 abort 次序、half-callback 中断关闭条件。
- UART 层只接受当前 HAL 自己的 `UART_DMAAbortOnError` 或
  `UART_DMARxOnlyAbortCallback`，要求 DMAR 和 RX/error/IDLE 中断已经关闭。
  未知/陈旧用户回调、其他 DMA 绑定或正在运行的 RX 都不由 poll 接管。
- DMA 层要求真实 ABORT、正确 stream/flag bank/index、无 DMA 错误、EN0，
  且硬件配置为 peripheral-to-memory、byte、single-burst、direct mode；
  DBM、PFCTRL、FIFO enabled 或其他方向/位宽均拒绝。检查只属于此 stream 的
  error flags，不清相邻 stream 的状态。每次调用有限工作，不循环等硬件。
- 正常恢复仍由原 RX error 回调请求，原输入 epoch 中断与真实 quiescence
  门控保留。A、IMU、原始采集、GPIO角色、UBX/RTCM读回和时间资格均不放宽。

硬件依据：[ST RM0433 Rev8](https://www.st.com/resource/en/reference_manual/dm00314099-stm32h742-stm32h743-753-and-stm32h750-value-line-advanced-arm-based-32-bit-mcus-stmicroelectronics.pdf)
§15.5.5 规定读 EN0 后可以重新配置 stream；§15.3 的 FIFO flush 说明 FIFO
模式在 EN0 后仍可能继续向内存写入，所以本 poll 明确不支持该模式。
§15.5.10 说明 FS 在 direct mode 下无意义，不能把现场 FCR 的 FS 值当作
额外完成证明。本实现没有依赖固定 CPU 周期数猜测 DMA 已完成。

实际生产输入改变为 `Core/Src/main.c` 和 HAL 的
`Src/stm32h7xx_hal_dma.c`、`Inc/stm32h7xx_hal_dma.h`、
`Src/stm32h7xx_hal_uart.c`、`Inc/stm32h7xx_hal_uart.h`。
HAL 四文件原默认被 Git 忽略；交付时必须包含这些实际输入及原许可证，不能
只提交 main 而遗漏 vendor 修改。独立冻结源码清单和精确差异见本机
`.runtime/evidence/deployment-20261105/gnss-fix-v3/`，不改已上线 v2 的原证据。

`test_uart_dma_abort_poll` 提取并编译实际 HAL DMA Abort_IT、完整 IRQ handler、
共享完成 helper、UART poll 和 main NVIC gate。匿名用户态 RAM 模拟寄存器，
不访问 `/dev/mem` 或任何设备。覆盖现场 no-TC 条件、IRQ/poll 两种先后、
原 disabled/pending NVIC、迟到 IRQ、未知 callback、运行中 EN、FIFO/方向/
位宽/DBM/错误 flags/绑定不符等拒绝条件。离线通过不能替代新的 APP_A
真实上线读回、B UBX/三层配置证明及代表性负载验收。
