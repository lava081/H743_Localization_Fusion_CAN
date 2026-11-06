# B 接收机切速的 UART kernel clock 查询

v3 实机已越过 DMA abort 等待，随后报告 baud CONFIG4。源码核对确定该版本
`HAL_RCCEx_GetPeriphCLKFreq()` 没有 USART 分支，对
`RCC_PERIPHCLK_USART3` 返回0；原 B 切速函数因此始终算出非法 BRR。
这与 GNSS 拒绝 UBX 配置不同，不应据此判定接收机损坏。

v4 在 main 内加入 `Gnss_B_KernelClock()`，复用本地 HAL UART_SetConfig 的
`UART_GETCLOCKSOURCE` 与频率计算：PCLK1/PCLK2、PLL2Q/PLL3Q、HSI 及其分频、
CSI、LSE；未知源返回0。没有假定固定100MHz，也没有调用带等待/MSP 的
`HAL_UART_Init()`。B 仍只允许38400/115200、oversampling16、prescalerDIV1，
BRR范围仍16..65535；失败不写 BRR/UE，不改 A、PPS、导航率或协议门控。

`test_gnss_b_uart_clock` 原样提取 H743 实际使用的 HAL clock-source 宏和生产
KernelClock/Enable 函数，仅模拟 RCC 寄存器/频率读数边界。测试覆盖 PCLK 从
100MHz 改96MHz、PLL2Q/PLL3Q、HSI 分频、CSI，以及未知 mux、0频率、LSE过慢、
错误采样/分频、BRR越界的拒绝行为；A寄存器保持原值。旧 RCCEx API 的
无 USART 分支与最终 unsupported→0 路径由实际源函数哈希/结构断言绑定，
不把测试用硬件边界 mock 冒充完整 RCC 驱动执行。

v4 只改变 main 时钟读取与相关回归，沿用已经交付的 v3 HAL abort 完成修复。
普通完整48项与关键 ASan/UBSan 回归、APP_A 构建证据位于本机
`.runtime/evidence/deployment-20261105/gnss-fix-v4/`；实机配置/读回结果另行记录。
