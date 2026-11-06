//! Board clock ownership and the small register boundary used by boot/runtime.
use embassy_stm32::{Config, Peripherals, rcc::*, time::Hertz};

#[derive(Debug)]
pub enum InitError {
    Uart,
    Clock,
    BackupDomain,
}

pub fn runtime_peripherals() -> Result<Peripherals, InitError> {
    let mut config = preserving_config()?;
    config.rcc.hse = Some(Hse {
        freq: Hertz(25_000_000),
        mode: HseMode::Oscillator,
    });
    config.rcc.pll1 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV5,
        mul: PllMul::MUL160,
        fracn: None,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV4),
        divr: Some(PllDiv::DIV2),
    });
    config.rcc.pll2 = Some(Pll {
        source: PllSource::HSE,
        prediv: PllPreDiv::DIV5,
        mul: PllMul::MUL64,
        fracn: None,
        divp: Some(PllDiv::DIV8),
        divq: Some(PllDiv::DIV4),
        divr: Some(PllDiv::DIV2),
    });
    config.rcc.sys = Sysclk::PLL1_P;
    config.rcc.voltage_scale = VoltageScale::Scale1;
    config.rcc.d1c_pre = AHBPrescaler::DIV1;
    config.rcc.ahb_pre = AHBPrescaler::DIV2;
    config.rcc.apb1_pre = APBPrescaler::DIV2;
    config.rcc.apb2_pre = APBPrescaler::DIV2;
    config.rcc.apb3_pre = APBPrescaler::DIV2;
    config.rcc.apb4_pre = APBPrescaler::DIV2;
    config.rcc.mux.adcsel = embassy_stm32::pac::rcc::vals::Adcsel::PLL2_P;
    Ok(embassy_stm32::init(config))
}

/// Match existing backup registers before HAL RCC initialization. Never change
/// RTC source/LSE mode to satisfy a default: that would pulse BDRST and erase
/// the one-shot marker. LSI is enabled independently for the watchdog.
pub fn preserving_config() -> Result<Config, InitError> {
    let saved =
        crate::backup::decode(unsafe { read(0x5802_4470) }).ok_or(InitError::BackupDomain)?;
    let mut config = Config::default();
    let mut ls = LsConfig::off();
    ls.lsi = true;
    ls.rtc = match saved.rtc_source {
        0 => RtcClockSource::DISABLE,
        1 => RtcClockSource::LSE,
        2 => RtcClockSource::LSI,
        _ => unreachable!(),
    };
    ls.lse = saved.lse.map(|lse| LseConfig {
        frequency: Hertz(32_768),
        mode: if lse.bypass {
            LseMode::Bypass
        } else {
            LseMode::Oscillator(match lse.drive {
                0 => LseDrive::Low,
                1 => LseDrive::MediumLow,
                2 => LseDrive::MediumHigh,
                _ => LseDrive::High,
            })
        },
    });
    config.rcc.ls = ls;
    Ok(config)
}

/// Access only to board-owned MMIO. Callers document register-specific invariants.
#[inline(always)]
pub(crate) unsafe fn read(address: usize) -> u32 {
    unsafe { core::ptr::read_volatile(address as *const u32) }
}
#[inline(always)]
pub(crate) unsafe fn write(address: usize, value: u32) {
    unsafe { core::ptr::write_volatile(address as *mut u32, value) }
}
#[inline(always)]
pub(crate) unsafe fn modify(address: usize, clear: u32, set: u32) {
    unsafe { write(address, (read(address) & !clear) | set) }
}

/// DWT extended by its sole foreground owner; call at least once per wrap (~10s at400MHz).
pub struct CycleClock {
    last: u32,
    cycles: u64,
    hz: u32,
}
impl CycleClock {
    pub fn new(hz: u32) -> Result<Self, InitError> {
        // DCB/DWT architected core registers, no peripheral aliases.
        unsafe {
            modify(0xe000_edfc, 0, 1 << 24);
            write(0xe000_1fb0, 0xc5ac_ce55);
            write(0xe000_1004, 0);
            modify(0xe000_1000, 0, 1);
        }
        let before = cortex_m::peripheral::DWT::cycle_count();
        cortex_m::asm::delay(128);
        if cortex_m::peripheral::DWT::cycle_count() == before {
            return Err(InitError::Clock);
        }
        Ok(Self {
            last: cortex_m::peripheral::DWT::cycle_count(),
            cycles: 0,
            hz,
        })
    }
    pub fn now_us(&mut self) -> u64 {
        let now = cortex_m::peripheral::DWT::cycle_count();
        self.cycles += now.wrapping_sub(self.last) as u64;
        self.last = now;
        self.cycles / (self.hz / 1_000_000) as u64
    }
}

pub const UART1: usize = 0x4001_1000;
pub(crate) fn feed_watchdog() {
    unsafe { write(0x5800_4800, 0xaaaa) }
}

/// Bounded polling TX for boot stop-and-wait only. Runtime uses nonblocking service.
pub(crate) fn boot_transmit(clock: &mut CycleClock, bytes: &[u8]) -> bool {
    let start = clock.now_us();
    for byte in bytes {
        while unsafe { read(UART1 + 0x1c) } & (1 << 7) == 0 {
            feed_watchdog();
            if clock.now_us().wrapping_sub(start) >= 100_000 {
                return false;
            }
        }
        unsafe { write(UART1 + 0x28, *byte as u32) };
    }
    while unsafe { read(UART1 + 0x1c) } & (1 << 6) == 0 {
        feed_watchdog();
        if clock.now_us().wrapping_sub(start) >= 100_000 {
            return false;
        }
    }
    true
}

pub(crate) fn uart_byte(base: usize) -> Option<Result<u8, ()>> {
    let status = unsafe { read(base + 0x1c) };
    if status & 15 != 0 {
        unsafe { write(base + 0x20, status & 15) };
        return Some(Err(()));
    }
    (status & (1 << 5) != 0).then(|| Ok(unsafe { read(base + 0x24) } as u8))
}
