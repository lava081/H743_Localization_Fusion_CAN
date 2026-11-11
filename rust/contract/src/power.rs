//! One-owner, nonblocking board power-sample boundary.
pub const ADC_BITS: u8 = 16;
pub const VREFINT_CAL_MV: u32 = 3300;
// User-confirmed input conversion factor; not an externally calibrated resistor ratio.
pub const DIVIDER_NUM: u32 = 22;
pub const DIVIDER_DEN: u32 = 1;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(u8)]
pub enum PowerStatus {
    Ok = 0,
    Busy = 1,
    Timeout = 2,
    AdcError = 3,
    InvalidReference = 4,
    CalibrationInvalid = 5,
    Saturated = 6,
    ClockError = 7,
    Unavailable = 8,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PowerStartError {
    Busy,
    Unavailable,
}

/// A single ADC3 result; host transaction identity remains with the collector.
#[derive(Clone, Copy, Debug)]
pub struct PowerRaw {
    pub status: PowerStatus,
    pub sample_tick_us: u64,
    pub raw_pc1: u16,
    pub raw_ref: u16,
    pub factory_vrefint_cal: u16,
}
