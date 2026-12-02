# H743 Rust firmware

This workspace migrates the current collector-only firmware. Jetson retains
localization/fusion; there is no MCU navigation fallback or CAN peripheral.
The Rust collector and Boot/APP_A/APP_B update chain have passed on-device
acceptance. The maintenance chain's 2026-11-07 on-device acceptance baseline is
APP_A `h743-rust-collector-protofix-v1-20261107` and APP_B
`h743-rust-app-b-protofix-v1-20261107`, with the stable v3 Rust Boot unchanged.

Tracked former project C code and patches remain available from Git history.
The complete old ST HAL dependency included 156 files that were never tracked;
restoring a legacy C build additionally requires matching upstream HAL 1.11.5
and the historical project patches. That version alone does not establish a
byte-exact complete SDK: this audit has not pinned its upstream tag or supplied
the missing license file. The retired HAL is not retained in the active tree.
No build command writes a device.

The pinned toolchain is Rust 1.94.0, `thumbv7em-none-eabihf`. `cargo.sh` uses the
user's `$HOME/.rustup` and `$HOME/.cargo` toolchain/cache directories, with build
outputs isolated in `.runtime/build/h743-rust`; it does not edit shell profiles
or use source `target/`. Before invoking Cargo it verifies the pinned
`embassy-stm32-0.6.0.crate` in that cache and materializes its USART RX fix under
`.runtime/deps/h743-rust/embassy-stm32-0.6.0`. The complete dependency tree and
`h743-origin.json` receipt are checked on every invocation. The tracked inputs
are `vendor/prepare_embassy.py`, the complete `vendor/rx_status_flags.rs` helper
and `licenses/Embassy-MIT.txt`; the full upstream HAL is a build dependency.
If the crate cache is missing, run `cargo info embassy-stm32@0.6.0 --registry
crates-io` outside this workspace once. Subsequent builds work offline.

```
./cargo.sh check --offline --locked -p h743-platform
./cargo.sh check --offline --locked --target aarch64-unknown-linux-gnu --workspace --lib
WHEEL_PROFILE=/selected/profile.json WHEEL_PROFILE_SHA256=<expected-sha256> \
  ./cargo.sh build --offline --locked --release -p h743-boot -p h743-app-a -p h743-app-b --features firmware
```

Release builds require an explicitly selected `WHEEL_PROFILE` and its expected
`WHEEL_PROFILE_SHA256`. The collector's build-only JSON parser reads
`vehicle_geometry.wheel_radius_m`, doubles it at build time, and generates a typed
f32 diameter plus a receipt containing path/hash, geometry and generated-file
SHA256 under Cargo OUT_DIR. The same input's `vehicle_geometry.length_m` binds
positive integer vehicle millimetres (`floor(length_m * 1000 + 0.5)`) and the
inclusive GNSS baseline envelope `[floor(L_mm/2), ceil(3*L_mm/2)]`. These generated
constants and receipt fields fail the build for missing, nonfinite or out-of-range
geometry. The MCU marks out-of-envelope RELPOS with rejection mask value `4`
while retaining the complete raw event; navigation accuracy and installation
qualification remain host responsibilities. See [collector semantics](collector/README.md).
The runtime never opens a profile or changes radius.
The pulse scale stays `PI * diameter_f32 / 160.0`. `cargo.sh` binds the checked-in
public sd9 profile only for non-release host checks; a release cannot silently use
that default. `serde_json =1.0.145` is a host build dependency and never links into
the no_std firmware.

Build the images in release mode. Flash program/erase functions execute from the
startup-copied `.data.ramfunc` section; inspect the **final release ELF** to verify
that their complete instruction/literal/call closure stays in SRAM. Debug builds
are useful for type checking and are not deployable flash writers.

HAL selection: `embassy-stm32 =0.6.0` with exact `stm32h743ii`, `rt`,
`unstable-pac`, and the checked-in Cargo.lock. ARM builds select `target-cpu=cortex-m7`, enabling
the actual H743 FPv5 double-precision unit and DSP instructions; a probe confirms
`f64` multiplication emits `vmul.f64` rather than a software double helper. This provides released, typed pin,
clock, UART/DMA, ADC calibration, and device metadata support without requiring
an executor. Persistent UART ring futures are polled once per bounded foreground
pass. The exact chip support and source are available in the official
[release documentation](https://docs.embassy.dev/embassy-stm32/0.6.0/stm32h743ii/index.html)
and [tagged manifest](https://github.com/embassy-rs/embassy/blob/embassy-stm32-v0.6.0/embassy-stm32/Cargo.toml).
The alternative [stm32h7xx-hal 0.16.0](https://docs.rs/stm32h7xx-hal/0.16.0/stm32h7xx_hal/)
is a viable blocking HAL, but its separate revision features and DMA API would
need more board-specific adaptation. Neither HAL alone supplies this project's
boot integrity/ECC semantics or H7 externally triggered repeated ADC scan API;
those bounded register operations stay in the platform crate.

Existing read-only device evidence records DBGMCU_IDCODE `0x20036450`, 2048KiB
Flash, unswapped banks and IWDG1 PR=4/RLR=2000 (`live-identity-with-boot.json` in
`.runtime/evidence/deployment-20261105/h743`). Package identity is inherited from
the existing H743II project configuration; IDCODE alone does not identify the
physical package. No fresh hardware access is used by this build.

The DMA NOLOAD section is inserted after `.uninit`, with explicit DMA bounds.
Inserting a different memory region after `.bss` would corrupt cortex-m-rt's
externally defined `__ebss` and make Reset write across unmapped memory; link-time
assertions and the actual-ELF Reset emulator guard all three images against this.

The linker preserves Boot 0x08000000/128KiB, APP_A 0x08020000/1664KiB, APP_B
0x081c0000/256KiB. The final 32B of each application slot are reserved for the
existing manifest commit. The images contain no automatic rollback or flash
backup. APP_B agents must continuously service BootEnter and may never introduce
blocking hooks or silently disable maintenance return.

Runtime clocks match production: HSE25MHz, SYSCLK400MHz, AHB200MHz, APB100MHz,
TIM2/TIM3 kernel200MHz, TIM2 counter1MHz, ADC PLL2_P40MHz divided to20MHz.
ADC1 scans PA0/ch16 then PA1/ch17,12bit,16.5cycle sampling, TIM3 TRGO100kHz,
2048 interleaved samples. No sampling-rate reduction is used to create headroom.
The monotonic clock is extended from TIM2 overflow, and PPS is the actual PA15
TIM2_CH1 capture with overcapture/IRQ delay retained. ADC buffers are copied only
from the completed half; boundary crossings and lost halves revoke input timing.

The current Boot/APP_A/APP_B source uses USART1 PB14 TX / PB15 RX (AF4),
460800 8N1 with normal UART polarity and no hardware flow control. PB14/PB15
are MCU-side UART pins; connect the host RS-232 port through an RS-232 level
transceiver. PB14 TX feeds host RX through that transceiver, and host TX feeds
PB15 RX through it, with a shared signal ground.
The 2026-11-07 hardware baseline used PA9/PA10; this pin migration requires an
explicit Boot update as well as both APPs. The ordinary selected-slot updater
cannot update Boot. GPIO-fixed A is USART2 PA2/PA3, B is USART3
PB10/PB11; both receiver UART1 links use460800. The one-way A UART2 → B UART2 link also uses460800. IMU USART6 PC7 remains115200. UART DMA reception
never stops for parsing or TX. DMA buffers live in32B-aligned D2 SRAM1; D-cache
stays disabled until MPU/cache policy and actual DMA timing are jointly verified.
I-cache is enabled independently; actual execution margins remain subject to measurement. All hot-path
storage is fixed; there is no allocator, thread, or formatting in IRQ handlers.

RAW_IMU kind 17 is a **100 Hz report refresh**, using the latest received RAW
observation. The connected YB-MRA02 currently supplies approximately **24.85 Hz
of distinct RAW packet identities**. `source_sequence` and `received_tick_us`
advance only on a new checksum-valid RAW source packet; repeated reports retain
that identity and receive timestamp. RAW_MAG kind 19 reports at 10 Hz and selects
the latest magnetic values from the same RAW packet identity. These rates do not
establish the sensor's internal sampling rate or physical acquisition-time
uncertainty. LiDAR IMU input and LIVO fusion remain unchanged. See the
[sampling and publication semantics](docs/imu_sampling.md).

At4608008N1 the link carries46080B/s independently each direction. The30% target
permits32256B/s; the25% minimum permits34560B/s. These nominal wire ceilings do
not prove queue latency, parser schedulability, actual line baud, or representative
load behavior. Acceptance must combine schema maxima and real traffic including
maintenance/NTRIP retries, with no dropped required observations or rate cuts.

`platform/audit_elf.py` performs a read-only audit of actual release ELF section
origins/capacities, D2 DMA alignment, hashes, and SRAM flash-writer calls. Example:

```
python3 platform/audit_elf.py --toolbin /path/to/arm-none-eabi/bin \
  --images ../../.runtime/build/h743-rust/thumbv7em-none-eabihf/release \
  --output ../../.runtime/evidence/h743-rust-platform/final-elf-audit
```

The workspace does not grant a new license to preexisting project code. The
upstream Embassy MIT notice is retained under `licenses/Embassy-MIT.txt`; Cargo
package metadata records each dependency's own license. Preserve applicable
upstream notices when packaging a release.

On-device acceptance covers selected A/B writes, intentional bad-CRC requests
for exact retransmission, normal APP-to-Boot return, default A, fixed invalid-A
failure frames, ADC batches and raw publication/time/relay observations. Detailed
machine-specific receipts remain under `.runtime/evidence/`; they are not portable
WCET, motion-direction, position-accuracy or physical-time guarantees. After Boot
is stable, all ordinary APP updates use its selected-slot serial updater.

## Clock domains and APP_B execution budget (2026-11-10)

APP_A already runs at 400 MHz. APP_B's sensor maintenance path now shares only
`board::runtime_peripherals()` RCC configuration with APP_A; it does not construct
runtime UART DMA, ADC, TIM2/TIM3 or IRQ owners. Boot's ordinary `Board::new()` keeps
its existing HSI64 configuration. Apply this change through an APP_B update;
no additional Boot Flash write is needed.

| Domain | Boot ordinary path | APP_A and APP_B sensor maintenance path |
|---|---|---|
| Source | HSI64 | HSE 25 MHz oscillator |
| PLL1 | Not selected | 25 / M5 × N160 = 800 MHz VCO; P2 = 400 MHz |
| CPU / DWT | 64 MHz | 400 MHz, D1CPRE /1 |
| HCLK | 64 MHz | CPU /2 = 200 MHz |
| PCLK1/2/3/4 | 64 MHz | HCLK /2 = 100 MHz |
| USART1 host / USART6 IMU kernel | PCLK2, 64 MHz | PCLK2, 100 MHz |
| USART2/3 GNSS kernel | PCLK1, 64 MHz | PCLK1, 100 MHz |
| APB timer kernel | Not used here | 200 MHz with the existing APB /2 and TIMPRE setting |
| PLL2_P / ADC | Not used here | 25 / M5 × N64 / P8 = 40 MHz; revision V ADC1 PRESC /2 then internal /2 = 10 MHz analog; on-demand ADC3 PRESC /1 then internal /2 = 20 MHz analog |

APP_A retains its TIM2 prescaler 199 (1 MHz), TIM3 period 1999 at 200 MHz (100 kHz),
ADC acquisition, report rates and interrupt priorities. APP_B does not start
those sampling peripherals. Its unique Cortex-M owner keeps I-cache enabled and
D-cache disabled. `CycleClock` uses the selected CPU clock: 400 MHz for APP_B,
64 MHz for Boot. Hook 50us and maintenance-gap 100us thresholds and every protocol
or sensor deadline remain expressed in the same microseconds.

The sensor port owner snapshots `rcc::frequency::<USART2>()` and its USART3/USART6 counterparts after
HAL initialization, checking each kernel is 100 MHz. This HAL query reads the
actual RCC mux and its initialized frequency table. Baud switching retains
OVER16/PRESC1 and real TX TC/UE ACK ownership, and computes BRR from the stored
peripheral kernel rather than CPU frequency. At 100 MHz, requested 115200 uses
BRR 868 and 460800 uses BRR 217 (nominal divisor error about +0.0064%); this arithmetic
is not a physical wire-rate measurement. Receiver configuration and host wire
rate still require on-device readback and traffic acceptance.

The measured device ID `0x20036450` has REV_ID 0x2003, revision V according to
[ST ES0392 Rev16, table 2 and §2.2.21](https://www.st.com/resource/en/errata_sheet/es0392-stm32h742xig-and-stm32h743xig-device-limitations-stmicroelectronics.pdf).
[ST DS12110 Rev11, tables 112–113](https://www.st.com/resource/en/datasheet/stm32h743vi.pdf#page=210)
allows revision V CPU 400/HCLK 200/PCLK 100 MHz at VOS1. VOS0 permits 480/240/120 MHz
with the LDO enabled and junction temperature at most 105°C; revision Y/W lack
VOS0. Thus this device's silicon revision does not prohibit 480 MHz. This change
uses the already operating VOS1/400 MHz tree: APP_B gains 6.25 times as many CPU
cycles per microsecond compared with 64 MHz. That ratio is an execution-budget
comparison, not a measured application speedup. APP_A's possible 400→480 MHz
increase is only 20% and currently has no demonstrated need; it would require a
separate VOS, bus, sampling and thermal review. UART baud, receiver navigation
rate and physical sample freshness do not rise with CPU frequency.

Long APP_B survey reports previously triggered the 50us hook pause at 64 MHz;
short reports completed with the 100us service-gap flag still set. Raising the
maintenance CPU frequency addresses that observed execution constraint while
retaining all budget checks. Release compilation and clock arithmetic alone do
not establish that it has passed: final acceptance must observe the new build,
correct host 460800 communication, B's 115200 configuration readback, finite
survey progress and maintenance return, and record any remaining budget flags.
