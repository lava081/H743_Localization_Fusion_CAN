//! H743 boot board. Flash writes execute wholly from SRAM, including deadlines.
//! Raw access here is limited to this owner's devices and architected core state.
use crate::board::{self, CycleClock, InitError, modify, read, write};
use core::sync::atomic::{AtomicBool, AtomicU32, Ordering};
use embassy_stm32::{
    mode::Blocking,
    usart::{Config as UartConfig, Uart, UartRx},
};
use h743_contract::{Flash, Hardware, Slot};

const FLASH: usize = 0x5200_2000;
const RCC: usize = 0x5802_4400;
const BKP: usize = 0x5800_4050;
const ERRORS: u32 = 0x17ee_0000;
const MAGIC: u32 = 0x3742_4c52;

pub struct Board {
    _core: Option<cortex_m::Peripherals>,
    _uart: Uart<'static, Blocking>,
    clock: CycleClock,
    requested: bool,
    layout: bool,
}
type ProbePpsBoard = (
    Board,
    crate::probe::Ports,
    embassy_stm32::gpio::Input<'static>,
);
type BoardParts = (
    Board,
    Option<crate::probe::Ports>,
    Option<embassy_stm32::gpio::Input<'static>>,
);
impl Board {
    pub fn new() -> Result<Self, InitError> {
        Self::new_inner(false, false).map(|(board, _, _)| board)
    }
    /// APP_B acquires sensor UARTs alongside the host, with no second HAL init.
    pub fn new_with_probe() -> Result<(Self, crate::probe::Ports), InitError> {
        let (board, ports, _) = Self::new_inner(true, false)?;
        Ok((board, ports.ok_or(InitError::Uart)?))
    }
    /// A maintenance experiment may independently observe the PPS pin as an
    /// input. APP_A's TIM2/PA15 owner is not constructed in this board variant.
    pub fn new_with_pps_probe() -> Result<ProbePpsBoard, InitError> {
        let (board, ports, pps) = Self::new_inner(true, true)?;
        Ok((
            board,
            ports.ok_or(InitError::Uart)?,
            pps.ok_or(InitError::Clock)?,
        ))
    }
    fn new_inner(with_probe: bool, with_pps: bool) -> Result<BoardParts, InitError> {
        // Consume a checked request before any clock code can run. The RCC
        // configuration below also preserves BDCR exactly across handoff.
        let requested = consume_request();
        let p = if with_probe {
            // Reuse APP_A's qualified HSE25/PLL1 VOS1 clock tree only.
            // No runtime DMA, ADC, timer or interrupt owners are constructed.
            board::runtime_peripherals()?
        } else {
            embassy_stm32::init(board::preserving_config()?)
        };
        let core = if with_probe {
            // APP_B retains the sole core token, as the runtime board does.
            // Configure caches before any sensor I/O or maintenance hook runs;
            // data cache remains disabled for both application board variants.
            let mut core = cortex_m::Peripherals::take().ok_or(InitError::Clock)?;
            core.SCB.disable_dcache(&mut core.CPUID);
            core.SCB.enable_icache();
            Some(core)
        } else {
            None
        };
        let core_hz = if with_probe {
            crate::CORE_HZ
        } else {
            64_000_000
        };
        let clock = CycleClock::new(core_hz)?;
        let mut config = UartConfig::default();
        config.baudrate = crate::HOST_BAUD;
        let uart =
            Uart::new_blocking(p.USART1, p.PB15, p.PB14, config).map_err(|_| InitError::Uart)?;
        let pps = with_pps
            .then(|| embassy_stm32::gpio::Input::new(p.PA15, embassy_stm32::gpio::Pull::None));
        let ports = if with_probe {
            config.baudrate = crate::GNSS_BAUD;
            let a =
                Uart::new_blocking(p.USART2, p.PA3, p.PA2, config).map_err(|_| InitError::Uart)?;
            let b = Uart::new_blocking(p.USART3, p.PB11, p.PB10, config)
                .map_err(|_| InitError::Uart)?;
            config.baudrate = crate::IMU_BAUD;
            let imu = UartRx::new_blocking(p.USART6, p.PC7, config).map_err(|_| InitError::Uart)?;
            Some(crate::probe::Ports::new(a, b, imu)?)
        } else {
            None
        };
        // Preserve deployed IWDG1 prescaler64/reload2000, including handoff.
        unsafe {
            write(0x5800_4800, 0x5555);
            write(0x5800_4804, 4);
            write(0x5800_4808, 2000);
            write(0x5800_4800, 0xcccc);
        }
        let layout = unsafe {
            core::ptr::read_volatile(0x1ff1_e880 as *const u16) == 2048
                && read(FLASH + 0x1c) & (1 << 31) == 0
        };
        Ok((
            Self {
                _core: core,
                _uart: uart,
                clock,
                requested,
                layout,
            },
            ports,
            pps,
        ))
    }
    pub fn now_us(&mut self) -> u64 {
        self.clock.now_us()
    }
    pub fn random_word(&mut self) -> Option<u32> {
        let nonce = crate::entropy::generate(|| self.clock.now_us())?;
        Some(u32::from_le_bytes(nonce[..4].try_into().unwrap()))
    }
}
fn readable(address: u32, length: usize) -> bool {
    (0x0802_0000..=0x0820_0000).contains(&address) && length <= (0x0820_0000 - address) as usize
}
impl Flash for Board {
    fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()> {
        if !readable(address, out.len()) || address & 3 != 0 {
            return Err(());
        }
        for (i, chunk) in out.chunks_mut(4).enumerate() {
            let word = probe(address + i as u32 * 4)?;
            chunk.copy_from_slice(&word.to_le_bytes()[..chunk.len()]);
        }
        board::feed_watchdog();
        Ok(())
    }
    fn erase_sector(&mut self, address: u32) -> Result<(), ()> {
        if !self.layout || !readable(address, 0x20000) || address & 0x1ffff != 0 {
            return Err(());
        }
        // No interrupts may fetch vectors or handlers from the busy bank.
        cortex_m::interrupt::free(|_| unsafe { flash_operation(address, core::ptr::null(), true) })
    }
    fn program_word(&mut self, address: u32, data: &[u8; 32]) -> Result<(), ()> {
        if !self.layout || !readable(address, 32) || address & 31 != 0 {
            return Err(());
        }
        let mut words = [0u32; 8];
        for (w, p) in words.iter_mut().zip(data.chunks_exact(4)) {
            *w = u32::from_le_bytes(p.try_into().unwrap());
        }
        cortex_m::interrupt::free(|_| unsafe { flash_operation(address, words.as_ptr(), false) })
    }
}
impl Hardware for Board {
    fn now_ms(&mut self) -> u32 {
        (self.clock.now_us() / 1000) as u32
    }
    fn uart_read(&mut self) -> Option<Result<u8, ()>> {
        board::uart_byte(board::UART1)
    }
    fn uart_write(&mut self, bytes: &[u8]) -> bool {
        board::boot_transmit(&mut self.clock, bytes)
    }
    fn uart_try_write(&mut self, byte: u8) -> bool {
        h743_contract::AppHardware::uart_try_write(self, byte)
    }
    fn uart_tx_complete(&mut self) -> bool {
        h743_contract::AppHardware::uart_tx_complete(self)
    }
    fn watchdog_feed(&mut self) {
        board::feed_watchdog();
    }
    fn layout_supported(&self) -> bool {
        self.layout
    }
    fn session(&mut self) -> Option<u32> {
        self.random_word()
    }
    fn boot_requested(&mut self) -> bool {
        core::mem::take(&mut self.requested)
    }
    fn jump(&mut self, slot: Slot) -> ! {
        unsafe { jump(slot.origin()) }
    }
    fn reset_to_boot(&mut self) -> ! {
        reset_to_boot()
    }
    fn idle(&mut self) {
        cortex_m::asm::nop();
    }
}

// .data.* is copied by cortex-m-rt before main. Inspect the final ELF relocation
// closure: this function must have no calls/literal reads into busy Flash.
#[unsafe(link_section = ".data.ramfunc")]
#[inline(never)]
unsafe fn flash_operation(address: u32, word: *const u32, erase: bool) -> Result<(), ()> {
    let bank = if address < 0x0810_0000 {
        FLASH
    } else {
        FLASH + 0x100
    };
    unsafe {
        let cr = bank + 0x0c;
        let sr = bank + 0x10;
        if read(sr) & 7 != 0 {
            return Err(());
        }
        if read(cr) & 1 != 0 {
            write(bank + 4, 0x4567_0123);
            write(bank + 4, 0xcdef_89ab);
        }
        if read(cr) & 1 != 0 {
            return Err(());
        }
        write(bank + 0x14, ERRORS | (1 << 16));
        let started = read(0xe000_1004);
        if erase {
            let sector = (address & 0xfffff) >> 17;
            modify(cr, 0x73a, 0x24 | (sector << 8));
            modify(cr, 0, 0x80);
        } else {
            modify(cr, 0x70c, 2);
            core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
            let mut i = 0;
            while i < 8 {
                write(address as usize + 4 * i, core::ptr::read(word.add(i)));
                i += 1;
            }
            core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
        }
        while read(sr) & 7 != 0 {
            write(0x5800_4800, 0xaaaa);
            if read(0xe000_1004).wrapping_sub(started) > 640_000_000 {
                // Never return to instruction fetch from still-busy Flash.
                loop {
                    write(0x5800_4800, 0xaaaa);
                    core::arch::asm!("nop", options(nostack));
                }
            }
        }
        let ok = read(sr) & ERRORS == 0;
        write(bank + 0x14, ERRORS | (1 << 16));
        modify(cr, 0x706, 1);
        core::arch::asm!("dsb", "isb", options(nostack, preserves_flags));
        if ok { Ok(()) } else { Err(()) }
    }
}

fn backup_access() -> bool {
    unsafe {
        modify(RCC + 0xf4, 0, 1 << 16);
        modify(0x5802_4800, 0, 1 << 8);
    }
    (0..1024).any(|_| unsafe { read(0x5802_4800) & (1 << 8) != 0 })
}
fn checksum(p: &[u32; 8]) -> u32 {
    p[..7]
        .iter()
        .fold(0x8cf1_4d29u32, |x, v| x.rotate_left(5) ^ v)
}
fn consume_request() -> bool {
    let reset = unsafe { read(RCC + 0xd0) };
    let mut accepted = false;
    if backup_access() {
        let mut p = [0u32; 8];
        for (i, v) in p.iter_mut().enumerate() {
            *v = unsafe { read(BKP + i * 4) }
        }
        accepted = reset & (1 << 24) != 0
            && reset & ((1 << 21) | (1 << 23)) == 0
            && p[0] == MAGIC
            && p[1] == !MAGIC
            && p[2] == 1
            && p[3..7].iter().all(|v| *v == 0)
            && p[7] == checksum(&p);
        for i in 0..8 {
            unsafe { write(BKP + i * 4, 0) }
        }
        unsafe { write(BKP + 32, reset) };
        cortex_m::asm::dsb();
    }
    unsafe { modify(RCC + 0xd0, 0, 1 << 16) };
    accepted
}
pub fn reset_to_boot() -> ! {
    cortex_m::interrupt::disable();
    if backup_access() {
        let mut p = [MAGIC, !MAGIC, 1, 0, 0, 0, 0, 0];
        p[7] = checksum(&p);
        unsafe { write(BKP, 0) };
        for (i, v) in p.iter().enumerate().skip(1) {
            unsafe { write(BKP + 4 * i, *v) }
        }
        cortex_m::asm::dsb();
        unsafe { write(BKP, MAGIC) };
        cortex_m::asm::dsb();
    }
    cortex_m::peripheral::SCB::sys_reset()
}
unsafe fn jump(origin: u32) -> ! {
    cortex_m::interrupt::disable();
    unsafe {
        write(board::UART1, 0);
        write(0xe000_e010, 0);
        write(0xe000_e014, 0);
        write(0xe000_e018, 0);
        for i in 0..8 {
            write(0xe000_e180 + 4 * i, u32::MAX);
            write(0xe000_e280 + 4 * i, u32::MAX);
        }
        write(0xe000_ed04, (1 << 25) | (1 << 27));
        let mut core = cortex_m::Peripherals::steal();
        core.SCB.disable_dcache(&mut core.CPUID);
        core.SCB.disable_icache();
        write(0xe000_ed08, origin);
        let sp = read(origin as usize);
        let pc = read(origin as usize + 4);
        core::arch::asm!("dsb", "isb", "msr msp, r0", "movs r2, #0", "msr control, r2", "msr basepri, r2", "msr faultmask, r2", "dsb", "isb", "cpsie i", "bx r1", in("r0")sp,in("r1")pc,options(noreturn));
    }
}

// Only this exact data-load can recover a precise Flash double-ECC fault.
static PROBE_ACTIVE: AtomicBool = AtomicBool::new(false);
static PROBE_FAILED: AtomicBool = AtomicBool::new(false);
static PROBE_ADDRESS: AtomicU32 = AtomicU32::new(0);
core::arch::global_asm!(
    r#"
 .thumb
 .section .text.h743_probe,"ax",%progbits
 .global h743_probe_word
 .type h743_probe_word,%function
 .thumb_func
 h743_probe_word:
 .global h743_probe_load
 h743_probe_load:
 ldr r0,[r0]
 .global h743_probe_resume
 h743_probe_resume:
 bx lr
 .global HardFault
 .type HardFault,%function
 .thumb_func
 HardFault:
 tst lr,#4
 ite eq
 mrseq r0,msp
 mrsne r0,psp
 mov r1,lr
 b h743_fault_handler
 .global BusFault
 .type BusFault,%function
 .thumb_func
 BusFault:
 b HardFault
"#
);
unsafe extern "C" {
    fn h743_probe_word(address: u32) -> u32;
    static h743_probe_load: u8;
    static h743_probe_resume: u8;
}
fn probe(address: u32) -> Result<u32, ()> {
    unsafe {
        PROBE_FAILED.store(false, Ordering::Relaxed);
        PROBE_ADDRESS.store(address, Ordering::Relaxed);
        PROBE_ACTIVE.store(true, Ordering::Release);
        cortex_m::asm::dsb();
        let value = h743_probe_word(address);
        cortex_m::asm::dsb();
        PROBE_ACTIVE.store(false, Ordering::Release);
        if PROBE_FAILED.load(Ordering::Acquire) {
            Err(())
        } else {
            Ok(value)
        }
    }
}
#[unsafe(no_mangle)]
unsafe extern "C" fn h743_fault_handler(mut stack: *mut u32, exc_return: u32) {
    unsafe {
        if exc_return & (1 << 4) == 0 {
            stack = stack.add(18)
        }
        let cfsr = read(0xe000_ed28);
        let bank = if PROBE_ADDRESS.load(Ordering::Relaxed) < 0x0810_0000 {
            FLASH
        } else {
            FLASH + 0x100
        };
        let relevant = (1 << 9) | (1 << 15);
        if PROBE_ACTIVE.load(Ordering::Acquire)
            && readable(PROBE_ADDRESS.load(Ordering::Relaxed), 4)
            && read(bank + 0x10) & (1 << 26) != 0
            && cfsr & (1 << 9) != 0
            && cfsr & !relevant == 0
            && *stack.add(6) & !1 == core::ptr::addr_of!(h743_probe_load) as u32
        {
            write(bank + 0x14, (1 << 25) | (1 << 26));
            write(0xe000_ed28, cfsr & relevant);
            write(0xe000_ed2c, 1 << 30);
            PROBE_FAILED.store(true, Ordering::Release);
            *stack = 0;
            *stack.add(6) = core::ptr::addr_of!(h743_probe_resume) as u32;
            cortex_m::asm::dsb();
            cortex_m::asm::isb();
            return;
        }
    }
    loop {
        cortex_m::asm::nop();
    }
}

impl h743_contract::AppHardware for Board {
    fn now_us(&mut self) -> u64 {
        self.clock.now_us()
    }
    fn uart_read(&mut self) -> Option<Result<u8, ()>> {
        board::uart_byte(board::UART1)
    }
    fn uart_try_write(&mut self, byte: u8) -> bool {
        if unsafe { read(board::UART1 + 0x1c) } & (1 << 7) == 0 {
            return false;
        }
        unsafe { write(board::UART1 + 0x28, byte as u32) };
        true
    }
    fn uart_tx_complete(&mut self) -> bool {
        (unsafe { read(board::UART1 + 0x1c) }) & (1 << 6) != 0
    }
    fn watchdog_feed(&mut self) {
        board::feed_watchdog()
    }
    fn boot_nonce(&mut self) -> Option<[u8; 16]> {
        crate::entropy::generate(|| self.clock.now_us())
    }
    fn device_uid(&self) -> [u8; 12] {
        let mut out = [0; 12];
        for (i, p) in out.chunks_exact_mut(4).enumerate() {
            p.copy_from_slice(&unsafe { read(0x1ff1_e800 + 4 * i) }.to_le_bytes())
        }
        out
    }
    fn reset_to_boot(&mut self) -> ! {
        reset_to_boot()
    }
    fn idle(&mut self) {
        cortex_m::asm::nop()
    }
}

/// With no verified DWT, preserve the C boot contract: never offer timed writes,
/// but retain a CRC/vector-validated default APP_A through read-only operations.
pub fn init_failed(error: InitError) -> ! {
    if backup_access() {
        unsafe {
            write(
                BKP + 36,
                match error {
                    InitError::Clock => 1,
                    InitError::Uart => 2,
                    InitError::BackupDomain => 3,
                },
            )
        };
    }
    struct ReadOnly;
    impl Flash for ReadOnly {
        fn read(&mut self, address: u32, out: &mut [u8]) -> Result<(), ()> {
            if !readable(address, out.len()) || address & 3 != 0 {
                return Err(());
            }
            for (i, part) in out.chunks_mut(4).enumerate() {
                let value = probe(address + i as u32 * 4)?.to_le_bytes();
                part.copy_from_slice(&value[..part.len()]);
            }
            board::feed_watchdog();
            Ok(())
        }
        fn erase_sector(&mut self, _: u32) -> Result<(), ()> {
            Err(())
        }
        fn program_word(&mut self, _: u32, _: &[u8; 32]) -> Result<(), ()> {
            Err(())
        }
    }
    let layout = unsafe {
        core::ptr::read_volatile(0x1ff1_e880 as *const u16) == 2048
            && read(FLASH + 0x1c) & (1 << 31) == 0
    };
    if layout && h743_contract::image_valid(&mut ReadOnly, Slot::A) {
        unsafe { jump(Slot::A.origin()) }
    }
    loop {
        board::feed_watchdog();
        cortex_m::asm::nop();
    }
}
