//! Host-triggered supply samples. Hardware owns one ADC flight; this owner
//! binds it to a nonce and retains only the most recent completed response.
use h743_boot_contract::power::{
    PowerRaw, PowerStartError, PowerStatus, ADC_BITS, DIVIDER_DEN, DIVIDER_NUM, VREFINT_CAL_MV,
};
use h743_protocol::PowerSample;

const REPLY_RETRY_US: u64 = 5_000;
const REPLY_WINDOW_US: u64 = 200_000;

#[derive(Clone, Copy)]
enum Phase {
    Idle,
    Requested { nonce: [u8; 16], received_us: u64 },
    Sampling { nonce: [u8; 16], received_us: u64 },
    Reply { next_us: u64, deadline_us: u64 },
}

pub struct Power {
    phase: Phase,
    cached: Option<PowerSample>,
}

impl Default for Power {
    fn default() -> Self {
        Self::new()
    }
}

impl Power {
    pub const fn new() -> Self {
        Self {
            phase: Phase::Idle,
            cached: None,
        }
    }

    /// Decoding already rejects a zero nonce. Only a recent completed nonce is
    /// cached; an evicted older nonce is another explicit sampling command.
    pub fn request(&mut self, nonce: [u8; 16], now: u64) -> Option<PowerSample> {
        if let Some(cached) = self.cached.filter(|cached| cached.echo_nonce == nonce) {
            match self.phase {
                Phase::Idle => self.begin_reply(now),
                Phase::Reply { .. } => {}
                Phase::Requested { .. } | Phase::Sampling { .. } => return Some(cached),
            }
            return None;
        }
        match self.phase {
            Phase::Idle => {
                self.phase = Phase::Requested {
                    nonce,
                    received_us: now,
                }
            }
            Phase::Requested { nonce: pending, .. } | Phase::Sampling { nonce: pending, .. }
                if pending == nonce => {}
            _ => return Some(failure(nonce, PowerStatus::Busy)),
        }
        None
    }

    /// Returns once per accepted request. The application immediately starts
    /// its sole board sampler and reports any start rejection below.
    pub fn take_request(&mut self) -> bool {
        let Phase::Requested { nonce, received_us } = self.phase else {
            return false;
        };
        self.phase = Phase::Sampling { nonce, received_us };
        true
    }

    pub fn start_result(&mut self, result: Result<(), PowerStartError>, now: u64) {
        if let Err(error) = result {
            let status = match error {
                PowerStartError::Busy => PowerStatus::Busy,
                PowerStartError::Unavailable => PowerStatus::Unavailable,
            };
            self.complete(
                PowerRaw {
                    status,
                    sample_tick_us: 0,
                    raw_pc1: 0,
                    raw_ref: 0,
                    factory_vrefint_cal: 0,
                },
                now,
            );
        }
    }

    /// A raw completion can only qualify the currently accepted hardware flight.
    pub fn complete(&mut self, raw: PowerRaw, now: u64) {
        let Phase::Sampling { nonce, received_us } = self.phase else {
            return;
        };
        let mut sample = reading(nonce, raw);
        if sample.status == PowerStatus::Ok as u32
            && (sample.sample_tick_us < received_us || sample.sample_tick_us > now)
        {
            sample.status = PowerStatus::ClockError as u32;
            sample.input_voltage_v = f32::NAN;
            sample.sample_tick_us = 0;
        }
        self.cached = Some(sample);
        self.begin_reply(now);
    }

    fn begin_reply(&mut self, now: u64) {
        self.phase = Phase::Reply {
            next_us: now,
            deadline_us: now.saturating_add(REPLY_WINDOW_US),
        };
    }

    pub fn response(&mut self, now: u64) -> Option<PowerSample> {
        let Phase::Reply {
            next_us,
            deadline_us,
        } = self.phase
        else {
            return None;
        };
        if now >= deadline_us {
            self.phase = Phase::Idle;
            return None;
        }
        (now >= next_us).then_some(self.cached).flatten()
    }

    pub fn response_queued(&mut self, now: u64, accepted: bool) {
        if let Phase::Reply { deadline_us, .. } = self.phase {
            self.phase = if accepted || now >= deadline_us {
                Phase::Idle
            } else {
                Phase::Reply {
                    next_us: now.saturating_add(REPLY_RETRY_US),
                    deadline_us,
                }
            };
        }
    }
}

fn failure(nonce: [u8; 16], status: PowerStatus) -> PowerSample {
    PowerSample {
        echo_nonce: nonce,
        status: status as u32,
        sample_tick_us: 0,
        input_voltage_v: f32::NAN,
        raw_pc1: 0,
        raw_ref: 0,
        vdda_mv: 0,
        resolution_bits: u32::from(ADC_BITS),
    }
}

fn reading(nonce: [u8; 16], raw: PowerRaw) -> PowerSample {
    let mut result = failure(nonce, raw.status);
    result.sample_tick_us = raw.sample_tick_us;
    result.raw_pc1 = u32::from(raw.raw_pc1);
    result.raw_ref = u32::from(raw.raw_ref);
    if raw.status != PowerStatus::Ok {
        return result;
    }
    if raw.factory_vrefint_cal == 0 || raw.factory_vrefint_cal == u16::MAX {
        result.status = PowerStatus::CalibrationInvalid as u32;
        return result;
    }
    if raw.raw_ref == 0 || raw.raw_ref == u16::MAX {
        result.status = PowerStatus::InvalidReference as u32;
        return result;
    }
    let reference_mv = (VREFINT_CAL_MV * u32::from(raw.factory_vrefint_cal)
        + u32::from(raw.raw_ref) / 2)
        / u32::from(raw.raw_ref);
    // ADC reference operating range; reject implausible calibration ratios.
    if !(1620..=3600).contains(&reference_mv) {
        result.status = PowerStatus::InvalidReference as u32;
        return result;
    }
    result.vdda_mv = reference_mv;
    if raw.raw_pc1 == u16::MAX {
        result.status = PowerStatus::Saturated as u32;
        return result;
    }
    result.input_voltage_v = f32::from(raw.raw_pc1) / f32::from(u16::MAX) * reference_mv as f32
        / 1000.0
        * DIVIDER_NUM as f32
        / DIVIDER_DEN as f32;
    result
}
