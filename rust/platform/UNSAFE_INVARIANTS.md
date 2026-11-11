# Platform unsafe boundaries

Business code does not gain register access through this module. Collector,
protocol and APP_A forbid unsafe; the retained active Boot sources are tracked
separately by their deployed-v3 closure. This document describes existing hardware
operations and the typed TX-port narrowing; it introduces no new runtime checks,
generic register facade, cached TC, heap, or unchecked application state.

| Boundary | Necessary operation and owner invariant |
|---|---|
| board `read/write/modify` | Crate-private unsafe volatile primitives. Call sites must provide a documented H743 register or validated Flash address. They remain unsafe rather than presenting arbitrary MMIO as a safe generic API. |
| DWT clock start | Boot starts the core cycle counter once for its foreground clock. Real counter advancement is checked before timing is used. No timestamp/UID substitutes for an unavailable clock. |
| Runtime DMA storage | Four UART byte rings and ADC halfwords are fixed32B-aligned D2 SRAM1 statics. HAL peripheral singleton acquisition precedes their sole initialization. Explicit write_bytes covers all7168B before UART/ADC DMA starts. D-cache is off. No additional startup memory clear is needed. |
| UART DMA references | Unique mutable UART ring references are constructed once after initialization, handed to one persistent HAL receiver each, and are not exposed to business code. Persistent ring reads are cancellation-safe; temporary poll futures never own the DMA allocation. |
| TX registers | Board owns the USART1/2/3 transmitters. TxPort can name only Host/GnssA/GnssB; IMU is RX-only and cannot silently produce false/true TX outcomes. FIFO backpressure is normal, while TC is read only after the sole ActiveTx has submitted all bytes. RX owns only PE/FE/NE/ORE/IDLE clearing. The pinned HAL patch keeps TX-owned TC untouched. |
| TX abort | The sole pending owner disables TE, flushes TX FIFO, and reenables TE before releasing failed frame storage. RX DMA is preserved. This represents an actual hardware abort, not a successful completion. |
| APP_B core/cache ownership | Only `boot::Board::new_with_probe` takes and retains the unique Cortex-M peripheral token. Before UART construction or the maintenance loop, it uses the same SCB API as runtime to disable D-cache and enable I-cache. Boot `boot::Board::new()` does not take the token or change caches. APP_B uses only APP_A's RCC tree (HSE25, VOS1, CPU400/HCLK200/APB100); its DWT clock divides by 400MHz, while Boot keeps HSI64 and a 64MHz divisor. No runtime DMA, ADC, timer or interrupt owners are initialized and timing thresholds stay unchanged. Cache setup alone is not proof of the 50us hook or 100us service budget; acceptance requires on-device evidence. |
| APP_B sensor probe | `boot::Board::new_with_probe` acquires USART2/3 and RX-only USART6 from the same HAL singleton as the host. `probe::Ports` retains those HAL objects and exclusively accesses their registers without DMA; it cannot address USART1. Baud changes follow real TX TC and UE/TEACK/REACK state-machine checks, clear stale RX data, and use the per-UART kernel-frequency snapshot from HAL RCC: USART2/3 PCLK1 and USART6 PCLK2, each verified as 100MHz. BRR is rounded from that kernel clock with OVER16/PRESC1, never from the 400MHz CPU clock. A TX deadline failure retains ownership and stops the experiment; it never permits a new sender. |
| TIM2/PPS | One board owns TIM2 and PA15. ISR reads CCR1 only for a captured CC1IF snapshot, records the captured edge and overflow identity, and clears only observed flags. Foreground64bit reads mask IRQs for the counter/highword snapshot. |
| ADC/TIM3 configuration | The board owns ADC1, DMA1stream4, TIM3 and PA0/PA1. The pinned HAL lacks the H7 repeated external-trigger scan interface; this bounded register setup preserves the existing channel16/17,12bit,100kHz-pair configuration. Calibration and readiness are genuine hardware boundaries. |
| Host-requested 12V ADC3 | `runtime::Board` consumes ADC3 and PC1 once for its private power sampler; ADC1/ADC12, PA0/PA1, TIM3 and wheel DMA retain their existing owner and configuration. PC1 is ADC123_INP11; ADC3 alone also reads internal VREFINT channel19 (RM0433 §25.4.4/Figure140). The sampler resets/gates only ADC3 AHB4 bit24 and writes ADC3/ADC3_COMMON, never the shared RCC ADC mux or ADC12_COMMON. No ADC IRQ, DMA, injected conversion or busy wait is introduced. Each accepted host request obtains a new 16-bit PC1 sample then a separate 16-bit VREFINT sample; unpolled multi-rank data cannot overwrite DR. Regulator/calibration/ready/conversion waits are deadline-driven with a20ms overall limit. Phase minima use the TIM2 tick read after the actual peripheral operation, so a stale caller loop tick cannot shorten regulator or calibration settling. Calibration is single-ended offset plus linearity, followed by a1us enable delay; both channels use810.5-cycle acquisition from PLL2_P40MHz /CCR1 /revision-V-fixed2 =20MHz analog. The revision-V clock plan is explicitly gated on DBGMCU REV_ID0x2003; other revisions report Unavailable. The factory u16 at0x1ff1e860 is read-only calibration acquired at3.3V (DS12110 table118). A fault returns invalid status once and preserves ADC3 ownership; only a subsequent explicit request resets its ADC3 state. `sample_tick_us` records foreground confirmation of the completed pair, not physical aperture or UTC time. Factory reference compensation and the user-confirmed input conversion factor22/1 do not establish resistor tolerance, R5, absolute accuracy or physical timing error. |
| ADC buffer copy | The DMA remaining count and completed-half identity bound the1024-word read. A half crossing or changed sequence discards that copy; no corrupted batch is published. Loss revokes the input epoch before acquisition restart. The user-facing loop does not turn a restart error into fresh data. |
| UID/entropy | UID is read from the fixed read-only device area. The RNG register adapter is startup-only; the shared pure health state machine checks real status/sequence and never fabricates entropy from UID or time. |
| RTC marker | Only checked backup registers0..7 are the one-shot marker;8/9 hold reset/diagnostic evidence. Magic commits last, reset consumes once, and selected BDCR configuration is preserved. No calendar/source reset is used as a fallback. |
| Flash SRAM routine | The boot owner validates APP range, alignment and real capacity/swap layout before a32B program or128KiB erase. IRQs are masked; its entire code/literal/call closure stays in copied AXI SRAM while a bank is busy. The terminal busy timeout cannot return into still-busy Flash. |
| Flash ECC probe | Recovery is limited to the known precise data-load PC with matching bank DBECC evidence. Probe state uses atomics across the exception boundary. Unexpected faults do not become a successful read. |
| App handoff | Only Boot's verified slot flow calls the no-return handoff. It owns UART shutdown, IRQ/pending cleanup, cache cleanup, VTOR and the fixedr0/r1 MSP/Thumb branch. No Rust stack access follows the MSP switch. Core register steal is confined to this interrupt-disabled terminal handoff; it is not exported as an application escape hatch. |

Genuine external-input length/CRC/nonce/slot/range checks, hardware readiness,
physical TC, and DMA/time discontinuity boundaries remain required. They are not
removed to reduce guard or unsafe counts. The important simplification here is
ownership: one immutable frame and cursor, a closed TX-port type, and disjoint RX
and TX flag ownership. DMA TX or further platform restructuring should follow a
measured need, not conceal a flag-ownership bug.

Known follow-up for a separately reviewed candidate: DMA error observation should
be able to report failure even if no half-complete event follows. Current timing
and stale-observation flags must remain false in that case. This is not silently
promoted to valid data and is not part of the minimal TC deployment.

ADC3 power references: [DS12110 Rev11](https://www.st.com/resource/en/datasheet/stm32h743vi.pdf)
table9/page67 maps PC1 to ADC123_INP11; tables117–118/pages213–214 list the
internal reference and factory calibration at0x1ff1e860. [RM0433 Rev8](https://www.st.com/resource/en/reference_manual/dm00314099-stm32h742-stm32h743753-and-stm32h750-value-line-advanced-armbased-32bit-mcus-stmicroelectronics.pdf)
Figure140/page922 and §25.4.35/pages993–994 specify ADC3 channel19 and the
16-bit reference-ratio conversion. The ADC3 common block is0x58026300, separate
from ADC12_COMMON0x40022300. [ES0392 Rev16](https://www.st.com/resource/en/errata_sheet/es0392-stm32h742xig-and-stm32h743xig-device-limitations-stmicroelectronics.pdf)
§2.9 injected-context and dual-mode limitations do not authorize treating shared
ADC1 injected sampling as independent; this owner uses only ADC3 regular
software single conversions. The earlier ADC3/LSE resolution limitation applies
to Y/W, not the measured revisionV. [UM2217 Rev6](https://www.st.com/resource/en/user_manual/dm00392525-description-of-stm32h7-hal-and-low-layer-drivers-stmicroelectronics.pdf)
page2036 documents520 ADC cycles for offset calibration and131072 for linearity;
the10ms calibration deadline at20MHz bounds the software wait. These documents
and long sampling time do not replace an on-device readback or external meter
comparison for voltage accuracy.

ADC3 revision-V correction: RM0433 Rev8 §25.7.2/page1036 specifies an
additional analog-clock divider by2 for revisionV regardless of CKMODE. ADC3
therefore uses CCR.PRESC=DIV1 with the existing40MHz RCC source, yielding20MHz
at the analog block and BOOST=LT25. DIV2 would yield10MHz, making the documented
131072-cycle linearity calibration exceed the unchanged10ms calibration
budget. The first on-device request returned TIMEOUT in13.654ms with no raw
sample, consistent with that incorrect clock plan. The corrected revision-V
build then returned a real Proto POWER_STATUS_OK sample:6.1848445V,
rawPC1=11072, rawVREFINT=23974 and reference estimate3328mV. The recorded12.34ms
is host round-trip time, not ADC timing accuracy. Evidence is retained in
`.runtime/evidence/h743-power-adc-20261110/user-resample-02.json`; no external
multimeter comparison or absolute voltage-accuracy calibration is claimed.
No timeout, ADC1 prescaler, wheel trigger, DMA, epoch or shared RCC mux is changed.

Current input-voltage conversion uses the user-confirmed factor22/1 (2026-11-11).
This replaces the earlier11/1 conversion; the6.1848445V result above is historical
and retains its original factor. The current factor is not evidence of a
specific resistor ratio or external voltage calibration. ADC3 ownership,
reference compensation, deadlines and sample-tick semantics remain unchanged.
