//! Sole owner of runtime DMA, peripheral pins, and bounded physical I/O.
//! D-cache remains disabled until MPU cacheability and DMA are measured together.
#[path = "power_adc.rs"]
mod power_adc;
use crate::board::{self, InitError, modify, read, write};
use core::{
    future::Future,
    pin::pin,
    sync::atomic::{AtomicU32, Ordering},
    task::{Context, Poll, Waker},
};
use embassy_stm32::{
    Peri,
    adc::{Adc, AdcConfig, Resolution},
    bind_interrupts, interrupt,
    mode::Async,
    peripherals::*,
    usart::{Config, RingBufferedUartRx, Uart, UartRx, UartTx},
};
use h743_boot_contract::power::{PowerRaw, PowerStartError};
use power_adc::PowerAdc;

bind_interrupts!(struct Irqs {
 USART1 => embassy_stm32::usart::InterruptHandler<USART1>;
 USART2 => embassy_stm32::usart::InterruptHandler<USART2>;
 USART3 => embassy_stm32::usart::InterruptHandler<USART3>;
 USART6 => embassy_stm32::usart::InterruptHandler<USART6>;
 DMA1_STREAM0 => embassy_stm32::dma::InterruptHandler<DMA1_CH0>;
 DMA1_STREAM1 => embassy_stm32::dma::InterruptHandler<DMA1_CH1>;
 DMA1_STREAM2 => embassy_stm32::dma::InterruptHandler<DMA1_CH2>;
 DMA1_STREAM3 => embassy_stm32::dma::InterruptHandler<DMA1_CH3>;
 DMA1_STREAM5 => embassy_stm32::dma::InterruptHandler<DMA1_CH5>;
 DMA1_STREAM6 => embassy_stm32::dma::InterruptHandler<DMA1_CH6>;
 DMA1_STREAM7 => embassy_stm32::dma::InterruptHandler<DMA1_CH7>;
});
#[repr(C, align(32))]
struct Aligned<T>(T);
#[unsafe(link_section = ".dma.uart")]
static mut HOST_RX: Aligned<[u8; 512]> = Aligned([0; 512]);
#[unsafe(link_section = ".dma.uart")]
static mut A_RX: Aligned<[u8; 1024]> = Aligned([0; 1024]);
#[unsafe(link_section = ".dma.uart")]
static mut B_RX: Aligned<[u8; 1024]> = Aligned([0; 1024]);
#[unsafe(link_section = ".dma.uart")]
static mut IMU_RX: Aligned<[u8; 512]> = Aligned([0; 512]);
#[unsafe(link_section = ".dma.adc")]
static mut ADC_DATA: Aligned<[u16; 2048]> = Aligned([0; 2048]);
static TIMER_HIGH: AtomicU32 = AtomicU32::new(0);
static PPS_SEQ: AtomicU32 = AtomicU32::new(0);
static PPS_LO: AtomicU32 = AtomicU32::new(0);
static PPS_HI: AtomicU32 = AtomicU32::new(0);
static PPS_DELAY: AtomicU32 = AtomicU32::new(0);
static PPS_FLAGS: AtomicU32 = AtomicU32::new(0);
static ADC_SEQ: AtomicU32 = AtomicU32::new(0);
static ADC_HALF: AtomicU32 = AtomicU32::new(0);
static ADC_TIME_LO: AtomicU32 = AtomicU32::new(0);
static ADC_TIME_HI: AtomicU32 = AtomicU32::new(0);
static ADC_ERRORS: AtomicU32 = AtomicU32::new(0);
const TIM2_BASE: usize = 0x4000_0000;
const TIM3_BASE: usize = 0x4000_0400;
const ADC_BASE: usize = 0x4002_2000;
const DMA_BASE: usize = 0x4002_0000;

#[derive(Clone, Copy, Debug)]
pub enum Port {
    Host,
    GnssA,
    GnssB,
    Imu,
}
/// Transmitters physically owned by this board. The IMU route is RX-only.
#[derive(Clone, Copy, Debug)]
pub enum TxPort {
    Host,
    GnssA,
    GnssB,
}
impl TxPort {
    fn base(self) -> usize {
        match self {
            Self::Host => 0x4001_1000,
            Self::GnssA => 0x4000_4400,
            Self::GnssB => 0x4000_4800,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct PpsCapture {
    pub sequence: u32,
    pub edge_us: u64,
    pub irq_delay_us: u32,
    pub overcapture: bool,
}
#[derive(Clone, Copy, Debug)]
pub struct AdcBlock {
    pub sequence: u32,
    pub received_us: u64,
    pub missed: bool,
}

#[derive(Debug)]
pub enum Error {
    Uart(embassy_stm32::usart::Error),
    Baudrate(embassy_stm32::usart::ConfigError),
    UnsupportedPort,
    AdcStopTimeout,
    DmaStopTimeout,
}

pub struct Board {
    _core: cortex_m::Peripherals,
    host: RingBufferedUartRx<'static>,
    a: RingBufferedUartRx<'static>,
    b: RingBufferedUartRx<'static>,
    imu: RingBufferedUartRx<'static>,
    _host_tx: UartTx<'static, Async>,
    _a_tx: UartTx<'static, Async>,
    _b_tx: UartTx<'static, Async>,
    _adc: Adc<'static, ADC1>,
    power: PowerAdc,
    _adc_dma: Peri<'static, DMA1_CH4>,
    _tim2: Peri<'static, TIM2>,
    _tim3: Peri<'static, TIM3>,
    _pa0: Peri<'static, PA0>,
    _pa1: Peri<'static, PA1>,
    _pps: Peri<'static, PA15>,
    seen_pps: u32,
    seen_adc: u32,
    adc_origin_us: u64,
    adc_running: bool,
}
impl Board {
    pub fn new() -> Result<Self, InitError> {
        let p = board::runtime_peripherals()?;
        let mut core = cortex_m::Peripherals::take().ok_or(InitError::Clock)?;
        core.SCB.disable_dcache(&mut core.CPUID);
        core.SCB.enable_icache();
        // DMA1 cannot reach DTCM. All DMA buffers live in D2 SRAM1. Explicitly
        // initialize this NOLOAD section before making unique references to it.
        unsafe {
            modify(0x5802_44dc, 0, 1 << 29);
            core::ptr::write_bytes(core::ptr::addr_of_mut!(HOST_RX), 0, 1);
            core::ptr::write_bytes(core::ptr::addr_of_mut!(A_RX), 0, 1);
            core::ptr::write_bytes(core::ptr::addr_of_mut!(B_RX), 0, 1);
            core::ptr::write_bytes(core::ptr::addr_of_mut!(IMU_RX), 0, 1);
            core::ptr::write_bytes(core::ptr::addr_of_mut!(ADC_DATA), 0, 1);
        }
        let mut cfg = Config::default();
        cfg.baudrate = crate::HOST_BAUD;
        let (host_tx, host) =
            Uart::new(p.USART1, p.PB15, p.PB14, p.DMA1_CH3, p.DMA1_CH5, Irqs, cfg)
                .map_err(|_| InitError::Uart)?
                .split();
        cfg.baudrate = crate::GNSS_BAUD;
        let (a_tx, a) = Uart::new(p.USART2, p.PA3, p.PA2, p.DMA1_CH6, p.DMA1_CH0, Irqs, cfg)
            .map_err(|_| InitError::Uart)?
            .split();
        let (b_tx, b) = Uart::new(p.USART3, p.PB11, p.PB10, p.DMA1_CH7, p.DMA1_CH1, Irqs, cfg)
            .map_err(|_| InitError::Uart)?
            .split();
        cfg.baudrate = crate::IMU_BAUD;
        let imu =
            UartRx::new(p.USART6, p.PC7, p.DMA1_CH2, Irqs, cfg).map_err(|_| InitError::Uart)?;
        let mut host =
            host.into_ring_buffered(unsafe { &mut (*core::ptr::addr_of_mut!(HOST_RX)).0 });
        let mut a = a.into_ring_buffered(unsafe { &mut (*core::ptr::addr_of_mut!(A_RX)).0 });
        let mut b = b.into_ring_buffered(unsafe { &mut (*core::ptr::addr_of_mut!(B_RX)).0 });
        let mut imu = imu.into_ring_buffered(unsafe { &mut (*core::ptr::addr_of_mut!(IMU_RX)).0 });
        host.start_uart();
        a.start_uart();
        b.start_uart();
        imu.start_uart();
        // HAL calibration/ownership, followed by the existing two-channel triggered
        // sequence; Embassy v4 ADC does not expose H7 repeated external triggers.
        let adc_cfg = AdcConfig {
            resolution: Some(Resolution::BITS12),
            ..Default::default()
        };
        let adc = Adc::new_with_config(p.ADC1, adc_cfg);
        // ADC3/PC1 is a separate owner. No power conversion starts until a
        // host request; ADC1's TIM3/regular/DMA configuration remains untouched.
        let power = PowerAdc::new(p.ADC3, p.PC1);
        let origin = unsafe { init_timers_adc() };
        // Preserve production IWDG1 configuration exactly; no IRQ reload hides a
        // stalled foreground loop.
        unsafe {
            write(0x5800_4800, 0x5555);
            write(0x5800_4804, 4);
            write(0x5800_4808, 2000);
            write(0x5800_4800, 0xcccc);
        }
        use embassy_stm32::interrupt::InterruptExt;
        for irq in [
            embassy_stm32::interrupt::USART1,
            embassy_stm32::interrupt::USART2,
            embassy_stm32::interrupt::USART3,
            embassy_stm32::interrupt::USART6,
            embassy_stm32::interrupt::DMA1_STREAM0,
            embassy_stm32::interrupt::DMA1_STREAM1,
            embassy_stm32::interrupt::DMA1_STREAM2,
            embassy_stm32::interrupt::DMA1_STREAM3,
            embassy_stm32::interrupt::DMA1_STREAM5,
            embassy_stm32::interrupt::DMA1_STREAM6,
            embassy_stm32::interrupt::DMA1_STREAM7,
        ] {
            irq.set_priority(embassy_stm32::interrupt::Priority::P3);
        }
        embassy_stm32::interrupt::TIM2.set_priority(embassy_stm32::interrupt::Priority::P6);
        embassy_stm32::interrupt::DMA1_STREAM4.set_priority(embassy_stm32::interrupt::Priority::P5);
        unsafe {
            embassy_stm32::interrupt::TIM2.enable();
            embassy_stm32::interrupt::DMA1_STREAM4.enable();
        }
        Ok(Self {
            _core: core,
            host,
            a,
            b,
            imu,
            _host_tx: host_tx,
            _a_tx: a_tx,
            _b_tx: b_tx,
            _adc: adc,
            power,
            _adc_dma: p.DMA1_CH4,
            _tim2: p.TIM2,
            _tim3: p.TIM3,
            _pa0: p.PA0,
            _pa1: p.PA1,
            _pps: p.PA15,
            seen_pps: 0,
            seen_adc: 0,
            adc_origin_us: origin,
            adc_running: true,
        })
    }
    pub fn now_us(&self) -> u64 {
        timer_now()
    }
    pub fn start_power_sample(&mut self, now_us: u64) -> Result<(), PowerStartError> {
        self.power.start(now_us)
    }
    pub fn poll_power_sample(&mut self, now_us: u64) -> Option<PowerRaw> {
        self.power.poll(now_us)
    }
    pub fn adc_origin_us(&self) -> u64 {
        self.adc_origin_us
    }
    pub fn feed_watchdog(&mut self) {
        board::feed_watchdog()
    }
    /// One bounded poll; cancellation is safe for the HAL's persistent DMA ring.
    pub fn read(&mut self, port: Port, out: &mut [u8]) -> Result<usize, Error> {
        let rx = match port {
            Port::Host => &mut self.host,
            Port::GnssA => &mut self.a,
            Port::GnssB => &mut self.b,
            Port::Imu => &mut self.imu,
        };
        let mut future = pin!(rx.read(out));
        match future
            .as_mut()
            .poll(&mut Context::from_waker(Waker::noop()))
        {
            Poll::Pending => Ok(0),
            Poll::Ready(v) => v.map_err(Error::Uart),
        }
    }
    pub fn try_write(&mut self, port: TxPort, byte: u8) -> bool {
        let base = port.base();
        if unsafe { read(base + 0x1c) } & (1 << 7) == 0 {
            return false;
        }
        unsafe { write(base + 0x28, byte as u32) };
        true
    }
    /// Stop a failed foreground transfer before releasing its immutable frame.
    /// RX/DMA state is preserved; no later frame can append stale TX FIFO bytes.
    pub fn abort_tx(&mut self, port: TxPort) {
        let base = port.base();
        unsafe {
            modify(base, 1 << 3, 0);
            write(base + 0x18, 1 << 4);
            modify(base, 0, 1 << 3);
        }
    }
    pub fn tx_complete(&self, port: TxPort) -> bool {
        let base = port.base();
        (unsafe { read(base + 0x1c) }) & (1 << 6) != 0
    }
    pub fn pps(&mut self) -> Option<PpsCapture> {
        cortex_m::interrupt::free(|_| {
            let sequence = PPS_SEQ.load(Ordering::Acquire);
            if sequence == self.seen_pps {
                return None;
            }
            self.seen_pps = sequence;
            Some(PpsCapture {
                sequence,
                edge_us: (PPS_HI.load(Ordering::Relaxed) as u64) << 32
                    | PPS_LO.load(Ordering::Relaxed) as u64,
                irq_delay_us: PPS_DELAY.load(Ordering::Relaxed),
                overcapture: PPS_FLAGS.load(Ordering::Relaxed) != 0,
            })
        })
    }
    pub fn adc(&mut self, out: &mut [u16; 1024]) -> Option<AdcBlock> {
        if !self.adc_running {
            return None;
        }
        let sequence = ADC_SEQ.load(Ordering::Acquire);
        if sequence == self.seen_adc {
            return None;
        }
        let half = ADC_HALF.load(Ordering::Relaxed) as usize;
        let received_us = (ADC_TIME_HI.load(Ordering::Relaxed) as u64) << 32
            | ADC_TIME_LO.load(Ordering::Relaxed) as u64;
        let before = unsafe { read(DMA_BASE + 0x74) };
        if crate::timing::half_is_active(before, half) {
            return None;
        }
        for (i, v) in out.iter_mut().enumerate() {
            *v = unsafe {
                core::ptr::read_volatile(
                    core::ptr::addr_of!(ADC_DATA.0)
                        .cast::<u16>()
                        .add(half * 1024 + i),
                )
            }
        }
        let after = unsafe { read(DMA_BASE + 0x74) };
        if (after > 1024) != (before > 1024) || ADC_SEQ.load(Ordering::Acquire) != sequence {
            return None;
        }
        let missed =
            sequence.wrapping_sub(self.seen_adc) != 1 || ADC_ERRORS.swap(0, Ordering::Relaxed) != 0;
        self.seen_adc = sequence;
        Some(AdcBlock {
            sequence,
            received_us,
            missed,
        })
    }
    /// Recover acquisition after a detected lost/overwritten block. The caller
    /// revokes the prior wheel epoch and starts a new sample timeline at return.
    pub fn restart_adc(&mut self) -> Result<u64, Error> {
        self.adc_running = false;
        cortex_m::interrupt::free(|_| unsafe {
            write(TIM3_BASE, 0);
            modify(ADC_BASE + 8, 0, 1 << 4);
            let started = timer_now();
            while read(ADC_BASE + 8) & (1 << 2) != 0 {
                if timer_now().wrapping_sub(started) > 500 {
                    return Err(Error::AdcStopTimeout);
                }
            }
            modify(DMA_BASE + 0x70, 1, 0);
            while read(DMA_BASE + 0x70) & 1 != 0 {
                if timer_now().wrapping_sub(started) > 500 {
                    return Err(Error::DmaStopTimeout);
                }
            }
            write(DMA_BASE + 0x0c, 0x3f);
            write(ADC_BASE, 1 << 4);
            write(DMA_BASE + 0x74, 2048);
            write(TIM3_BASE + 0x24, 0);
            ADC_SEQ.store(0, Ordering::Relaxed);
            ADC_ERRORS.store(0, Ordering::Relaxed);
            self.seen_adc = 0;
            modify(DMA_BASE + 0x70, 0, 1);
            modify(ADC_BASE + 8, 0, 1 << 2);
            let before = timer_now();
            write(TIM3_BASE, 1);
            let after = timer_now();
            self.adc_origin_us = before + (after - before) / 2;
            self.adc_running = true;
            Ok(self.adc_origin_us)
        })
    }
    pub fn set_baudrate(&mut self, port: Port, baud: u32) -> Result<(), Error> {
        match port {
            Port::GnssA => self.a.set_baudrate(baud),
            Port::GnssB => self.b.set_baudrate(baud),
            _ => return Err(Error::UnsupportedPort),
        }
        .map_err(Error::Baudrate)
    }
    pub fn device_uid(&self) -> [u8; 12] {
        let mut out = [0; 12];
        for (i, p) in out.chunks_exact_mut(4).enumerate() {
            p.copy_from_slice(&unsafe { read(0x1ff1_e800 + 4 * i) }.to_le_bytes())
        }
        out
    }
    pub fn boot_nonce(&mut self) -> Option<[u8; 16]> {
        crate::entropy::generate(timer_now)
    }
    pub fn reset_to_boot(&mut self) -> ! {
        crate::boot::reset_to_boot()
    }
}

pub fn timer_now() -> u64 {
    cortex_m::interrupt::free(|_| unsafe {
        let high = TIMER_HIGH.load(Ordering::Relaxed);
        let count = read(TIM2_BASE + 0x24);
        let pending = read(TIM2_BASE + 0x10) & 1 != 0;
        if pending {
            ((high.wrapping_add(1) as u64) << 32) | read(TIM2_BASE + 0x24) as u64
        } else {
            ((high as u64) << 32) | count as u64
        }
    })
}

unsafe fn init_timers_adc() -> u64 {
    unsafe {
        // GPIO PA0/1 analog, PA15 AF1; pins are uniquely consumed by Board.
        modify(0x5802_44e0, 0, 1);
        modify(0x5802_44e8, 0, 3);
        modify(0x5802_0000, 15 | (3 << 30), 15 | (2 << 30));
        modify(0x5802_0024, 15 << 28, 1 << 28);
        modify(0x5802_000c, (3 << 30) | 15, 0);
        write(TIM2_BASE, 0);
        write(TIM2_BASE + 0x28, 199);
        write(TIM2_BASE + 0x2c, u32::MAX);
        write(TIM2_BASE + 0x14, 1);
        write(TIM2_BASE + 0x18, 1);
        write(TIM2_BASE + 0x20, 1);
        write(TIM2_BASE + 0x10, 0);
        write(TIM2_BASE + 0x0c, 3);
        write(TIM2_BASE, 1);
        // ADC async40MHz /2=20MHz, 12bit,16.5 cycles,16 then17.
        // HAL enabled ADC; disable before changing prescaler/sequence controls.
        modify(ADC_BASE + 8, 0, 2);
        while read(ADC_BASE + 8) & 1 != 0 {}
        modify(0x4002_2308, 15 << 18, 1 << 18);
        modify(ADC_BASE + 8, (3 << 8) | (1 << 30), (2 << 8) | (1 << 16));
        modify(ADC_BASE + 8, 0, 1 << 31);
        while read(ADC_BASE + 8) & (1 << 31) != 0 {}
        // ADC1 is owned by this Board. Use PAC register identity: CFGR is at
        // +0x0c; +0x10 is CFGR2 (oversampling), never the trigger/DMA control.
        embassy_stm32::pac::ADC1.cfgr().modify(|w| {
            use embassy_stm32::pac::adc::vals::{Dmngt, Exten, Ovrmod, Res};
            w.set_dmngt(Dmngt::DMA_CIRCULAR);
            w.set_res(Res::BITS12);
            w.set_extsel(4); // TIM3_TRGO, RM0433 ADC1/2 trigger selection.
            w.set_exten(Exten::RISING_EDGE);
            w.set_ovrmod(Ovrmod::OVERWRITE);
            w.set_cont(false);
        });
        modify(
            ADC_BASE + 0x18,
            (7 << 18) | (7 << 21),
            (3 << 18) | (3 << 21),
        );
        write(ADC_BASE + 0x30, 1 | (16 << 6) | (17 << 12));
        write(ADC_BASE + 0x1c, (1 << 16) | (1 << 17));
        write(DMA_BASE + 0x70, 0);
        write(DMA_BASE + 0x0c, 0x3f);
        write(0x4002_0810, 9);
        write(DMA_BASE + 0x78, ADC_BASE as u32 + 0x40);
        write(DMA_BASE + 0x7c, core::ptr::addr_of!(ADC_DATA.0) as u32);
        write(DMA_BASE + 0x74, 2048);
        write(DMA_BASE + 0x84, 0);
        write(
            DMA_BASE + 0x70,
            (2 << 16)
                | (1 << 13)
                | (1 << 11)
                | (1 << 10)
                | (1 << 8)
                | (1 << 4)
                | (1 << 3)
                | (1 << 2)
                | 1,
        );
        write(ADC_BASE, 1);
        modify(ADC_BASE + 8, 0, 1);
        while read(ADC_BASE) & 1 == 0 {}
        write(TIM3_BASE, 0);
        write(TIM3_BASE + 0x28, 0);
        write(TIM3_BASE + 0x2c, 1999);
        write(TIM3_BASE + 4, 2 << 4);
        write(TIM3_BASE + 0x14, 1);
        modify(ADC_BASE + 8, 0, 4);
        let before = timer_now();
        write(TIM3_BASE, 1);
        let after = timer_now();
        before + (after - before) / 2
    }
}
#[embassy_stm32::interrupt]
unsafe fn TIM2() {
    unsafe {
        let status = read(TIM2_BASE + 0x10);
        let high = TIMER_HIGH.load(Ordering::Relaxed);
        if status & 2 != 0 {
            let capture = read(TIM2_BASE + 0x34);
            let now = read(TIM2_BASE + 0x24);
            let edge_hi = crate::timing::capture_high(high, status & 1 != 0, capture, now);
            PPS_HI.store(edge_hi, Ordering::Relaxed);
            PPS_LO.store(capture, Ordering::Relaxed);
            PPS_DELAY.store(now.wrapping_sub(capture), Ordering::Relaxed);
            PPS_FLAGS.store(status & (1 << 9), Ordering::Relaxed);
            PPS_SEQ.fetch_add(1, Ordering::Release);
        }
        if status & 1 != 0 {
            TIMER_HIGH.store(high.wrapping_add(1), Ordering::Relaxed)
        }
        write(TIM2_BASE + 0x10, !(status & 0x203));
    }
}
#[embassy_stm32::interrupt]
unsafe fn DMA1_STREAM4() {
    unsafe {
        let flags = read(DMA_BASE + 4) & 0x3f;
        write(DMA_BASE + 0x0c, flags);
        if flags & 0x0d != 0 {
            ADC_ERRORS.fetch_add(1, Ordering::Relaxed);
        }
        if flags & 0x30 != 0 {
            let now = timer_now();
            let half = u32::from(flags & 0x20 != 0);
            ADC_HALF.store(half, Ordering::Relaxed);
            ADC_TIME_HI.store((now >> 32) as u32, Ordering::Relaxed);
            ADC_TIME_LO.store(now as u32, Ordering::Relaxed);
            ADC_SEQ.fetch_add((flags & 0x30).count_ones(), Ordering::Release);
        }
    }
}
