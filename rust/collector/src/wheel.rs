//! Two-channel 100 kHz ADC wheel pulse decoder, preserving the production
//! short/long pulse installation mapping and 160 motion events/revolution.
use h743_proto::RawWheel;
pub const ADC_MAX_SAMPLES: usize = 2048;
pub const SAMPLE_PERIOD_US: u64 = 10;
/// Nominal 650 mm front tire physical scale (160 motion events/revolution).
/// Raw pulse counts and interval ticks are forwarded alongside for host calibration.
pub const NOMINAL_WHEEL_DIAMETER_M: f32 = 0.650;
pub const METERS_PER_PULSE: f32 = core::f32::consts::PI * NOMINAL_WHEEL_DIAMETER_M / 160.0;
#[derive(Debug, PartialEq, Eq)]
pub enum Error {
    BatchLength,
}
pub struct AdcBatch<'a>(&'a [u16]);
impl<'a> AdcBatch<'a> {
    pub fn new(samples: &'a [u16]) -> Result<Self, Error> {
        if samples.is_empty() || samples.len() > ADC_MAX_SAMPLES || !samples.len().is_multiple_of(2)
        {
            return Err(Error::BatchLength);
        }
        Ok(Self(samples))
    }
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
enum Direction {
    #[default]
    Unknown,
    Forward,
    Reverse,
}
#[derive(Clone, Copy, Debug, Default)]
struct Decoder {
    count: u64,
    last_rising: u64,
    period: u64,
    rising: u64,
    interval_start: u64,
    have_last: bool,
    high: bool,
    high_candidates: u8,
    low_candidates: u8,
    direction: Direction,
    candidate: Direction,
    candidate_count: u8,
    pulses: u32,
}
impl Decoder {
    fn pulse(&mut self, rising: u64, width: u64, left: bool) {
        let short = match width * SAMPLE_PERIOD_US {
            50..=130 => true,
            140..=230 => false,
            _ => return,
        };
        if self.have_last {
            self.period = rising - self.last_rising
        }
        self.interval_start = self.last_rising;
        self.last_rising = rising;
        self.have_last = true;
        self.pulses = self.pulses.wrapping_add(1);
        let requested = if short == left {
            Direction::Forward
        } else {
            Direction::Reverse
        };
        if self.candidate == requested {
            self.candidate_count = (self.candidate_count + 1).min(3)
        } else {
            self.candidate = requested;
            self.candidate_count = 1
        }
        if self.candidate_count >= 3 {
            self.direction = requested
        } else if self.direction != requested {
            self.direction = Direction::Unknown
        }
    }
    fn process(&mut self, sample: u16, left: bool) {
        let now = self.count;
        self.count += 1;
        if self.have_last && now - self.last_rising >= 100_000 {
            self.have_last = false;
            self.period = 0;
            self.direction = Direction::Unknown;
            self.candidate_count = 0
        }
        if !self.high {
            if sample >= 1304 {
                self.high_candidates = (self.high_candidates + 1).min(2);
                if self.high_candidates >= 2 {
                    self.high = true;
                    self.rising = now - 1;
                    self.low_candidates = 0
                }
            } else {
                self.high_candidates = 0
            }
            return;
        }
        if (248..=1116).contains(&sample) {
            self.low_candidates = (self.low_candidates + 1).min(2);
            if self.low_candidates >= 2 {
                let rising = self.rising;
                let width = now - 1 - rising;
                self.high = false;
                self.high_candidates = 0;
                self.low_candidates = 0;
                self.pulse(rising, width, left)
            }
        } else {
            self.low_candidates = 0
        }
    }
    fn age(&self) -> u32 {
        if self.have_last {
            ((self.count - self.last_rising) / 100).min(u32::MAX as u64) as u32
        } else {
            u32::MAX
        }
    }
    fn speed(&self) -> f32 {
        if !self.have_last || self.period == 0 || self.direction == Direction::Unknown {
            return 0.;
        }
        let period = self.period.max(self.count - self.last_rising);
        100_000.0 / period as f32
            * METERS_PER_PULSE
            * if self.direction == Direction::Reverse {
                -1.0
            } else {
                1.0
            }
    }
    fn valid(&self) -> bool {
        self.have_last
            && self.period != 0
            && self.direction != Direction::Unknown
            && self.age() < 1000
    }
    fn interval(&self) -> (u64, u64) {
        if self.count - self.last_rising > self.period {
            (self.last_rising, self.count.saturating_sub(1))
        } else {
            (self.interval_start, self.last_rising)
        }
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub batches: u32,
    pub discontinuities: u32,
    pub gaps: u32,
}
pub struct Wheel {
    left: Decoder,
    right: Decoder,
    epoch: u32,
    origin: Option<u64>,
    last_dma: Option<u64>,
    observation: RawWheel,
    pub stats: Stats,
}
impl Default for Wheel {
    fn default() -> Self {
        Self::new()
    }
}
impl Wheel {
    pub fn new() -> Self {
        Self {
            left: Decoder::default(),
            right: Decoder::default(),
            epoch: 1,
            origin: None,
            last_dma: None,
            observation: RawWheel {
                source_id: 30,
                source_epoch: 1,
                left_mps: f32::NAN,
                right_mps: f32::NAN,
                receive_age_ms: u32::MAX,
                left_age_ms: u32::MAX,
                right_age_ms: u32::MAX,
                ..RawWheel::default()
            },
            stats: Stats::default(),
        }
    }
    /// Call once when the hardware TIM3 trigger starts; midpoint timing is an
    /// estimate and is never promoted to a physical-event precision claim.
    pub fn start_timeline(&mut self, origin_us: u64) {
        self.origin = Some(origin_us)
    }
    pub fn discontinuity(&mut self) {
        self.left = Decoder::default();
        self.right = Decoder::default();
        self.epoch = self.epoch.wrapping_add(1);
        self.origin = None;
        self.last_dma = None;
        self.observation.source_epoch = self.epoch;
        self.observation.source_sequence = 0;
        self.observation.left_valid = false;
        self.observation.right_valid = false;
        self.observation.event_time_valid = false;
        self.observation.receive_time_valid = false;
        self.stats.discontinuities = self.stats.discontinuities.wrapping_add(1)
    }
    pub fn feed(&mut self, samples: AdcBatch<'_>, received_us: u64) {
        if self
            .last_dma
            .is_some_and(|last| received_us < last || received_us - last > 20_000)
        {
            self.discontinuity();
            self.stats.gaps = self.stats.gaps.wrapping_add(1)
        }
        for pair in samples.0.chunks_exact(2) {
            self.left.process(pair[0], true);
            self.right.process(pair[1], false)
        }
        self.last_dma = Some(received_us);
        self.stats.batches = self.stats.batches.wrapping_add(1);
        self.update(received_us)
    }
    fn update(&mut self, received_us: u64) {
        let l = self.left;
        let r = self.right;
        let lv = l.valid();
        let rv = r.valid();
        let ls = if lv { l.speed() } else { 0. };
        let rs = if rv { r.speed() } else { 0. };
        let mut v = RawWheel {
            source_id: 30,
            source_epoch: self.epoch,
            source_sequence: l.count,
            received_tick_us: received_us,
            receive_age_ms: 0,
            left_mps: ls,
            right_mps: rs,
            left_pulse_count: l.pulses,
            right_pulse_count: r.pulses,
            left_age_ms: l.age(),
            right_age_ms: r.age(),
            left_valid: lv,
            right_valid: rv,
            direction_mismatch: lv && rv && ((ls > 0.) != (rs > 0.)),
            receive_time_valid: true,
            ..RawWheel::default()
        };
        if let Some(origin) = self.origin {
            if lv || rv {
                let (li, le) = l.interval();
                let (ri, re) = r.interval();
                let start = if lv && rv {
                    li.min(ri)
                } else if lv {
                    li
                } else {
                    ri
                };
                let end = if lv && rv {
                    le.max(re)
                } else if lv {
                    le
                } else {
                    re
                };
                let interval = start
                    .checked_add(1)
                    .and_then(|s| s.checked_mul(SAMPLE_PERIOD_US))
                    .and_then(|s| origin.checked_add(s))
                    .zip(
                        end.checked_add(1)
                            .and_then(|e| e.checked_mul(SAMPLE_PERIOD_US))
                            .and_then(|e| origin.checked_add(e)),
                    );
                if let Some((start, end)) = interval {
                    if end >= start && end <= received_us {
                        v.interval_start_tick_us = start;
                        v.interval_end_tick_us = end;
                        v.event_time_valid = true
                    }
                }
            }
        }
        self.observation = v;
    }
    pub fn snapshot(&self, counter: u32, now: u64) -> RawWheel {
        let mut v = self.observation;
        v.counter_epoch = counter;
        let age = if v.source_sequence != 0 {
            now.checked_sub(v.received_tick_us)
                .map(|age| (age / 1000).min(u32::MAX as u64) as u32)
                .unwrap_or(u32::MAX)
        } else {
            u32::MAX
        };
        v.receive_age_ms = age;
        if v.source_sequence == 0 {
            v.left_mps = f32::NAN;
            v.right_mps = f32::NAN;
        }
        let live = age <= 20;
        v.left_valid &= live && v.left_age_ms < 1000 && age < 1000 - v.left_age_ms;
        v.right_valid &= live && v.right_age_ms < 1000 && age < 1000 - v.right_age_ms;
        v.direction_mismatch &= v.left_valid && v.right_valid;
        v.event_time_valid &= live && (v.left_valid || v.right_valid);
        v
    }
}
