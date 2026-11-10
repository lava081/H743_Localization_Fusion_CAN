//! Host-requested PC1 / VREFINT samples from the sole ADC3 owner.
//! No ADC1/ADC12, TIM3, DMA or IRQ configuration is touched by this module.
use h743_boot_contract::power::{PowerRaw, PowerStartError, PowerStatus};

const REQUEST_US: u64 = 20_000;
const REGULATOR_US: u64 = 20;
const CALIBRATION_US: u64 = 10_000;
const CALIBRATION_SETTLE_US: u64 = 1;
const READY_US: u64 = 1_000;
const CONVERSION_US: u64 = 1_000;

/// One nonblocking peripheral operation per call, owned exclusively by Sampler.
pub(super) trait Io {
    fn now_us(&self) -> u64;
    fn factory_calibration(&self) -> u16;
    fn initialize(&mut self) -> Result<(), PowerStatus>;
    fn calibrate(&mut self);
    fn calibrated(&self) -> bool;
    fn enable(&mut self);
    fn ready(&self) -> bool;
    fn start_channel(&mut self, channel: u8);
    fn conversion(&mut self) -> Result<Option<u16>, PowerStatus>;
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Phase {
    Idle,
    Setup,
    Regulator,
    Calibration,
    CalibrationSettle,
    Ready,
    InputStart,
    InputWait,
    ReferenceStart,
    ReferenceWait,
    Fault,
}

pub(super) struct Sampler<I> {
    io: I,
    phase: Phase,
    initialized: bool,
    began: u64,
    phase_at: u64,
    last_poll: u64,
    raw_pc1: u16,
    raw_ref: u16,
    factory_vrefint_cal: u16,
}
impl<I: Io> Sampler<I> {
    pub(super) fn with_io(io: I) -> Self {
        let factory_vrefint_cal = io.factory_calibration();
        Self {
            io,
            phase: Phase::Idle,
            initialized: false,
            began: 0,
            phase_at: 0,
            last_poll: 0,
            raw_pc1: 0,
            raw_ref: 0,
            factory_vrefint_cal,
        }
    }
    /// No conversion runs without an accepted request. A new explicit request
    /// after a fault resets only this ADC3 owner before attempting calibration.
    pub(super) fn start(&mut self, now: u64) -> Result<(), PowerStartError> {
        if !matches!(self.phase, Phase::Idle | Phase::Fault) {
            return Err(PowerStartError::Busy);
        }
        let now = self.timestamp(now);
        self.began = now;
        self.phase_at = now;
        self.last_poll = now;
        self.raw_pc1 = 0;
        self.raw_ref = 0;
        self.phase = if self.initialized {
            Phase::InputStart
        } else {
            Phase::Setup
        };
        Ok(())
    }
    /// A completion is consumed exactly once. sample_tick_us is the foreground
    /// confirmation of the completed pair, not aperture time or a UTC timestamp.
    pub(super) fn poll(&mut self, now: u64) -> Option<PowerRaw> {
        if matches!(self.phase, Phase::Idle | Phase::Fault) {
            return None;
        }
        let now = self.timestamp(now);
        if now < self.last_poll {
            return self.fault(PowerStatus::ClockError);
        }
        self.last_poll = now;
        if now - self.began >= REQUEST_US {
            return self.fault(PowerStatus::Timeout);
        }
        match self.phase {
            Phase::Setup => {
                if matches!(self.factory_vrefint_cal, 0 | u16::MAX) {
                    return self.fault(PowerStatus::CalibrationInvalid);
                }
                if let Err(status) = self.io.initialize() {
                    return self.fault(status);
                }
                self.phase_at = self.timestamp(now);
                self.phase = Phase::Regulator;
            }
            Phase::Regulator => {
                if now - self.phase_at >= REGULATOR_US {
                    self.io.calibrate();
                    self.phase_at = self.timestamp(now);
                    self.phase = Phase::Calibration;
                }
            }
            Phase::Calibration => {
                if now - self.phase_at >= CALIBRATION_US {
                    return self.fault(PowerStatus::Timeout);
                }
                if self.io.calibrated() {
                    self.phase_at = self.timestamp(now);
                    self.phase = Phase::CalibrationSettle;
                }
            }
            Phase::CalibrationSettle => {
                if now - self.phase_at >= CALIBRATION_SETTLE_US {
                    self.io.enable();
                    self.phase_at = self.timestamp(now);
                    self.phase = Phase::Ready;
                }
            }
            Phase::Ready => {
                if now - self.phase_at >= READY_US {
                    return self.fault(PowerStatus::Timeout);
                }
                if self.io.ready() {
                    self.initialized = true;
                    self.phase = Phase::InputStart;
                }
            }
            Phase::InputStart => {
                self.io.start_channel(11);
                self.phase_at = self.timestamp(now);
                self.phase = Phase::InputWait;
            }
            Phase::InputWait => {
                if now - self.phase_at >= CONVERSION_US {
                    return self.fault(PowerStatus::Timeout);
                }
                match self.io.conversion() {
                    Ok(Some(raw)) => {
                        self.raw_pc1 = raw;
                        self.phase = Phase::ReferenceStart;
                    }
                    Err(status) => return self.fault(status),
                    Ok(None) => {}
                }
            }
            Phase::ReferenceStart => {
                self.io.start_channel(19);
                self.phase_at = self.timestamp(now);
                self.phase = Phase::ReferenceWait;
            }
            Phase::ReferenceWait => {
                if now - self.phase_at >= CONVERSION_US {
                    return self.fault(PowerStatus::Timeout);
                }
                match self.io.conversion() {
                    Ok(Some(raw)) => {
                        self.raw_ref = raw;
                        self.phase = Phase::Idle;
                        let status = if matches!(raw, 0 | u16::MAX) {
                            PowerStatus::InvalidReference
                        } else if self.raw_pc1 == u16::MAX {
                            PowerStatus::Saturated
                        } else {
                            PowerStatus::Ok
                        };
                        return Some(self.result(status, self.timestamp(now)));
                    }
                    Err(status) => return self.fault(status),
                    Ok(None) => {}
                }
            }
            Phase::Idle | Phase::Fault => {}
        }
        None
    }
    fn timestamp(&self, caller_now: u64) -> u64 {
        // The caller may have captured its loop tick before substantial work.
        // Wait minima start after the actual peripheral write/read, not before it.
        self.io.now_us().max(caller_now)
    }
    fn fault(&mut self, status: PowerStatus) -> Option<PowerRaw> {
        // No automatic reset/retry or release to another ADC owner. A subsequent
        // host request explicitly resets only ADC3 via the Setup phase.
        self.initialized = false;
        self.phase = Phase::Fault;
        Some(self.result(status, 0))
    }
    fn result(&self, status: PowerStatus, sample_tick_us: u64) -> PowerRaw {
        PowerRaw {
            status,
            sample_tick_us,
            raw_pc1: self.raw_pc1,
            raw_ref: self.raw_ref,
            factory_vrefint_cal: self.factory_vrefint_cal,
        }
    }
}

#[cfg(target_arch = "arm")]
mod hardware {
    use super::{Io, PowerStatus, Sampler};
    use embassy_stm32::{
        Peri,
        gpio::Flex,
        pac::{
            self,
            adc::vals::{Adcaldif, Boost, Difsel, Dmngt, Exten, Pcsel, Res, SampleTime},
            adccommon::vals::{Ckmode, Presc},
        },
        peripherals::{ADC3, PC1},
        rcc,
    };

    pub(crate) struct Adc3Io {
        _adc: Peri<'static, ADC3>,
        _pc1: Flex<'static>,
    }
    impl Sampler<Adc3Io> {
        pub(crate) fn new(adc: Peri<'static, ADC3>, pc1: Peri<'static, PC1>) -> Self {
            let mut pc1 = Flex::new(pc1);
            pc1.set_as_analog();
            Self::with_io(Adc3Io {
                _adc: adc,
                _pc1: pc1,
            })
        }
    }
    impl Io for Adc3Io {
        fn now_us(&self) -> u64 {
            super::super::timer_now()
        }
        fn factory_calibration(&self) -> u16 {
            // DS12110 Rev11 table118: 16-bit VREFINT calibration at 3.3V/30C.
            // Read-only system memory; no Flash/program/option-byte operations.
            unsafe { core::ptr::read_volatile(0x1ff1_e860 as *const u16) }
        }
        fn initialize(&mut self) -> Result<(), PowerStatus> {
            // This analog-clock plan is qualified for the measured H743 revV.
            // RM0433 Rev8 p1036: revV adds /2 after the common prescaler.
            if unsafe { crate::board::read(0x5c00_1000) } >> 16 != 0x2003 {
                return Err(PowerStatus::Unavailable);
            }
            // ADC3 has its own AHB4 reset/gate and common block. This never
            // resets ADC12, changes the shared RCC mux, or touches wheel DMA.
            rcc::enable_and_reset::<ADC3>();
            if rcc::frequency::<ADC3>().0 != 40_000_000 {
                return Err(PowerStatus::ClockError);
            }
            // CCR writes are legal while this reset ADC3 is disabled. VREFINT
            // remains enabled between requests; ADC12_COMMON is a separate block.
            pac::ADC3_COMMON.ccr().write(|w| {
                w.set_ckmode(Ckmode::ASYNCHRONOUS);
                w.set_presc(Presc::DIV1); // PLL2_P40MHz /1 /revV2 =20MHz analog
                w.set_vrefen(true);
            });
            pac::ADC3.cr().write(|w| {
                w.set_deeppwd(false);
                w.set_advregen(true);
                w.set_boost(Boost::LT25); // boost follows the 20MHz analog clock
            });
            pac::ADC3.ier().write(|_| {}); // no ADC IRQ or DMA is used
            pac::ADC3.difsel().write(|w| {
                w.set_difsel(11, Difsel::SINGLE_ENDED);
                w.set_difsel(19, Difsel::SINGLE_ENDED);
            });
            pac::ADC3.cfgr().write(|w| {
                w.set_res(Res::BITS16);
                w.set_exten(Exten::DISABLED);
                w.set_cont(false);
                w.set_dmngt(Dmngt::DR);
            });
            pac::ADC3.cfgr2().write(|_| {}); // no oversampling/shift
            pac::ADC3.pcsel().write(|w| {
                w.set_pcsel(11, Pcsel::PRESELECTED);
                w.set_pcsel(19, Pcsel::PRESELECTED);
            });
            pac::ADC3.smpr(1).write(|w| {
                // 810.5 cycles at20MHz analog gives40.525us sampling, exceeding
                // DS12110's listed VREFINT4.3us sampling value. External R5 and
                // divider tolerances are not asserted to be calibrated here.
                w.set_smp(1, SampleTime::CYCLES810_5); // CH11
                w.set_smp(9, SampleTime::CYCLES810_5); // CH19
            });
            Ok(())
        }
        fn calibrate(&mut self) {
            pac::ADC3.cr().modify(|w| {
                w.set_adcaldif(Adcaldif::SINGLE_ENDED);
                w.set_adcallin(true);
                w.set_adcal(true);
            });
        }
        fn calibrated(&self) -> bool {
            !pac::ADC3.cr().read().adcal()
        }
        fn enable(&mut self) {
            pac::ADC3.isr().write(|w| w.set_adrdy(true));
            pac::ADC3.cr().modify(|w| w.set_aden(true));
        }
        fn ready(&self) -> bool {
            pac::ADC3.isr().read().adrdy()
        }
        fn start_channel(&mut self, channel: u8) {
            // The preceding single-channel conversion has reached EOS and
            // ADSTART=0 before changing SQR. No unread multi-rank DR can overrun.
            pac::ADC3.sqr1().write(|w| {
                w.set_l(0);
                w.set_sq(0, channel);
            });
            pac::ADC3.isr().write(|w| {
                w.set_eoc(true);
                w.set_eos(true);
                w.set_ovr(true);
            });
            pac::ADC3.cr().modify(|w| w.set_adstart(true));
        }
        fn conversion(&mut self) -> Result<Option<u16>, PowerStatus> {
            let status = pac::ADC3.isr().read();
            if status.ovr() {
                return Err(PowerStatus::AdcError);
            }
            if !status.eos() || pac::ADC3.cr().read().adstart() {
                return Ok(None);
            }
            Ok(Some(pac::ADC3.dr().read().rdata()))
        }
    }
}
#[cfg(target_arch = "arm")]
pub(super) type PowerAdc = Sampler<hardware::Adc3Io>;
