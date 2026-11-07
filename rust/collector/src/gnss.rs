//! GPIO-bound u-blox observation collector. UID is diagnostic data, never admission.
//! Epoch ordering, loss-of-fix revocation and three-epoch clock-domain recovery
//! follow the production C driver. Received time is validation, not acquisition.
use h743_protocol::{DualGnss, GnssPvt};
pub const WEEK_MS: u32 = 604_800_000;
pub const MAX_AGE_US: u64 = 1_500_000;
pub const UBX_MAX_PAYLOAD: usize = 8 + 12 * 255;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Receiver {
    A,
    B,
}
impl Receiver {
    pub const fn source_id(self) -> u32 {
        match self {
            Self::A => 10,
            Self::B => 11,
        }
    }
    pub const fn index(self) -> usize {
        match self {
            Self::A => 0,
            Self::B => 1,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct UbxFrame<'a> {
    pub class: u8,
    pub id: u8,
    pub payload: &'a [u8],
    pub received_tick_us: u64,
    pub source_epoch: u32,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ParserStats {
    pub bytes: u32,
    pub valid: u32,
    pub checksum: u32,
    pub length: u32,
    pub timeout: u32,
    pub discontinuities: u32,
}
pub struct UbxParser {
    state: u8,
    class: u8,
    id: u8,
    length: usize,
    used: usize,
    payload: [u8; UBX_MAX_PAYLOAD],
    ca: u8,
    cb: u8,
    last_byte: Option<u64>,
    pub stats: ParserStats,
}
impl Default for UbxParser {
    fn default() -> Self {
        Self::new()
    }
}
impl UbxParser {
    pub const fn new() -> Self {
        Self {
            state: 0,
            class: 0,
            id: 0,
            length: 0,
            used: 0,
            payload: [0; UBX_MAX_PAYLOAD],
            ca: 0,
            cb: 0,
            last_byte: None,
            stats: ParserStats {
                bytes: 0,
                valid: 0,
                checksum: 0,
                length: 0,
                timeout: 0,
                discontinuities: 0,
            },
        }
    }
    pub fn discontinuity(&mut self) {
        self.state = 0;
        self.last_byte = None;
        self.stats.discontinuities = self.stats.discontinuities.wrapping_add(1)
    }
    fn sum(&mut self, b: u8) {
        self.ca = self.ca.wrapping_add(b);
        self.cb = self.cb.wrapping_add(self.ca)
    }
    pub fn feed(&mut self, b: u8, now: u64) -> Option<UbxFrame<'_>> {
        if self.state != 0
            && self
                .last_byte
                .is_some_and(|last| now.saturating_sub(last) > 100_000)
        {
            self.state = 0;
            self.stats.timeout = self.stats.timeout.wrapping_add(1)
        }
        self.last_byte = Some(now);
        self.stats.bytes = self.stats.bytes.wrapping_add(1);
        match self.state {
            0 => self.state = if b == 0xb5 { 1 } else { 0 },
            1 => {
                self.state = if b == 0x62 {
                    2
                } else if b == 0xb5 {
                    1
                } else {
                    0
                }
            }
            2 => {
                self.class = b;
                self.ca = b;
                self.cb = b;
                self.state = 3
            }
            3 => {
                self.id = b;
                self.sum(b);
                self.state = 4
            }
            4 => {
                self.length = b as usize;
                self.sum(b);
                self.state = 5
            }
            5 => {
                self.length |= (b as usize) << 8;
                self.sum(b);
                self.used = 0;
                if self.length > UBX_MAX_PAYLOAD {
                    self.stats.length = self.stats.length.wrapping_add(1);
                    self.state = if b == 0xb5 { 1 } else { 0 }
                } else {
                    self.state = if self.length == 0 { 7 } else { 6 }
                }
            }
            6 => {
                self.payload[self.used] = b;
                self.used += 1;
                self.sum(b);
                if self.used == self.length {
                    self.state = 7
                }
            }
            7 => {
                if b == self.ca {
                    self.state = 8
                } else {
                    self.stats.checksum = self.stats.checksum.wrapping_add(1);
                    self.state = if b == 0xb5 { 1 } else { 0 }
                }
            }
            8 => {
                self.state = 0;
                if b == self.cb {
                    self.stats.valid = self.stats.valid.wrapping_add(1);
                    return Some(UbxFrame {
                        class: self.class,
                        id: self.id,
                        payload: &self.payload[..self.length],
                        received_tick_us: now,
                        source_epoch: 0,
                    });
                }
                self.stats.checksum = self.stats.checksum.wrapping_add(1);
                self.state = if b == 0xb5 { 1 } else { 0 }
            }
            _ => unreachable!(),
        }
        None
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub pvt: u32,
    pub relpos: u32,
    pub invalid: u32,
    pub length: u32,
    pub duplicate: u32,
    pub out_of_order: u32,
    pub resync: u32,
    pub status: u32,
    pub sat: [u16; 4],
}
#[derive(Clone, Copy, Debug, Default)]
struct Resync {
    count: u8,
    first_itow: u32,
    first_us: u64,
    itow: u32,
    received: u64,
}
#[derive(Clone, Copy, Debug, Default)]
struct Relative {
    itow: Option<u32>,
    accepted_received: u64,
    raw_itow: u32,
    received: u64,
    raw_count: u32,
    flags: u32,
    raw_baseline: u32,
    raw_heading: i32,
    accuracy: u32,
    reject: u32,
    heading: i32,
    valid: bool,
    valid_count: u32,
    last_valid_tick: u64,
    last_baseline: u32,
    last_heading: i32,
    last_carrier: u32,
    carrier: u32,
    moving: bool,
}
pub struct Gnss {
    parser: UbxParser,
    state: State,
}
struct State {
    epoch: u32,
    pvt: GnssPvt,
    pvt_seen: bool,
    pvt_time_resolved: bool,
    invalid_fix: Option<u32>,
    resync: Resync,
    epoch_resynced: bool,
    relative: Relative,
    stats: Stats,
}
impl Gnss {
    pub fn new(source: Receiver) -> Self {
        Self {
            parser: UbxParser::new(),
            state: State {
                epoch: 1,
                pvt: GnssPvt {
                    source_id: source.source_id(),
                    source_epoch: 1,
                    latitude_deg: f64::NAN,
                    longitude_deg: f64::NAN,
                    ellipsoid_height_m: f64::NAN,
                    velocity_east_mps: f32::NAN,
                    velocity_north_mps: f32::NAN,
                    velocity_up_mps: f32::NAN,
                    horizontal_accuracy_m: f32::NAN,
                    vertical_accuracy_m: f32::NAN,
                    speed_accuracy_mps: f32::NAN,
                    ..GnssPvt::default()
                },
                pvt_seen: false,
                pvt_time_resolved: false,
                invalid_fix: None,
                resync: Resync::default(),
                epoch_resynced: false,
                relative: Relative::default(),
                stats: Stats::default(),
            },
        }
    }
    pub fn feed(&mut self, byte: u8, now: u64) -> Option<UbxFrame<'_>> {
        let mut frame = self.parser.feed(byte, now)?;
        self.state.consume(frame);
        frame.source_epoch = self.state.epoch;
        Some(frame)
    }
    pub fn discontinuity(&mut self) {
        self.parser.discontinuity();
        self.state.new_epoch(false);
        self.state.relative.reject |= 1 << 10;
    }
    pub fn epoch(&self) -> u32 {
        self.state.epoch
    }
    pub fn stats(&self) -> &Stats {
        &self.state.stats
    }
    pub fn parser_stats(&self) -> &ParserStats {
        &self.parser.stats
    }
    pub fn snapshot(&self, counter: u32, now: u64) -> GnssPvt {
        let mut v = self.state.pvt;
        v.counter_epoch = counter;
        v.receive_age_ms = if v.source_sequence != 0 {
            age_ms(now, v.received_tick_us)
        } else {
            u32::MAX
        };
        if v.source_sequence == 0 {
            v.itow_ms = 0;
            v.latitude_deg = f64::NAN;
            v.longitude_deg = f64::NAN;
            v.ellipsoid_height_m = f64::NAN;
            v.velocity_east_mps = f32::NAN;
            v.velocity_north_mps = f32::NAN;
            v.velocity_up_mps = f32::NAN;
            v.horizontal_accuracy_m = f32::NAN;
            v.vertical_accuracy_m = f32::NAN;
            v.speed_accuracy_mps = f32::NAN;
        }
        v.position_valid &= v.source_sequence != 0 && v.receive_age_ms <= 1500;
        v.velocity_valid &= v.position_valid;
        if !v.position_valid {
            v.rtk_status = 0;
        }
        v
    }
    pub fn relative_snapshot(&self, now: u64) -> DualGnss {
        let r = &self.state.relative;
        let raw_age = if r.raw_count != 0 {
            age_ms(now, r.received)
        } else {
            u32::MAX
        };
        let valid_age = if r.valid_count != 0 {
            age_ms(now, r.last_valid_tick)
        } else {
            u32::MAX
        };
        DualGnss {
            count: self.state.stats.relpos,
            valid_count: r.valid_count,
            current_rel_valid: r.valid && age_ms(now, r.accepted_received) <= 1500,
            current_heading_valid: r.valid && age_ms(now, r.accepted_received) <= 1500,
            current_is_moving: r.moving,
            current_carr: r.carrier,
            baseline_mm: r.last_baseline,
            rel_heading_1e5deg: r.last_heading,
            vehicle_heading_1e5deg: if r.valid_count != 0 {
                normalize(r.last_heading as i64 + 18_000_000)
            } else {
                0
            },
            last_valid_carr: r.last_carrier,
            age_ms: valid_age,
            fresh: r.valid_count != 0 && valid_age <= 1500,
            raw_count: r.raw_count,
            raw_flags: r.flags,
            raw_baseline_mm: r.raw_baseline,
            raw_rel_heading_1e5deg: r.raw_heading,
            raw_acc_heading_1e5deg: r.accuracy,
            raw_itow_ms: r.raw_itow,
            raw_age_ms: raw_age,
            reject_reason: r.reject
                | if r.raw_count != 0 && raw_age > 1500 {
                    1 << 12
                } else {
                    0
                },
        }
    }
}
fn u32at(p: &[u8], i: usize) -> u32 {
    u32::from_le_bytes([p[i], p[i + 1], p[i + 2], p[i + 3]])
}
fn i32at(p: &[u8], i: usize) -> i32 {
    u32at(p, i) as i32
}
fn age_ms(now: u64, then: u64) -> u32 {
    now.checked_sub(then)
        .map(|age| (age / 1000).min(u32::MAX as u64) as u32)
        .unwrap_or(u32::MAX)
}
fn delta(a: u32, b: u32) -> u32 {
    if a >= b {
        a - b
    } else {
        WEEK_MS - b + a
    }
}
fn order(a: u32, b: u32) -> i8 {
    let d = delta(a, b);
    if d == 0 {
        0
    } else if d < WEEK_MS / 2 {
        1
    } else {
        -1
    }
}
fn near(a: u32, b: u32) -> bool {
    delta(a, b) <= 1500 || delta(b, a) <= 1500
}
fn timing(advance: u32, elapsed: u32) -> bool {
    advance > 0 && advance.abs_diff(elapsed) <= 500
}
fn normalize(h: i64) -> i32 {
    h.rem_euclid(36_000_000) as i32
}
impl State {
    fn invalidate(&mut self) {
        self.pvt.position_valid = false;
        self.pvt.velocity_valid = false;
        self.pvt.rtk_status = 0;
    }
    fn new_epoch(&mut self, reset_order: bool) {
        self.epoch = self.epoch.wrapping_add(1);
        self.pvt.source_epoch = self.epoch;
        self.pvt.source_sequence = 0;
        self.pvt.receive_time_valid = false;
        if reset_order {
            self.pvt_seen = false;
            self.pvt_time_resolved = false;
            self.invalid_fix = None;
            self.relative.itow = None;
        }
        self.resync = Resync::default();
        self.relative.valid = false;
        self.invalidate()
    }
    fn note_invalid(&mut self, itow: u32) {
        if itow < WEEK_MS
            && (!self.pvt_seen || order(itow, self.pvt.itow_ms) >= 0)
            && self.invalid_fix.is_none_or(|old| order(itow, old) >= 0)
        {
            self.invalid_fix = Some(itow);
            self.invalidate();
            if self.relative.itow.is_none_or(|old| order(itow, old) >= 0) {
                self.relative.valid = false
            }
        }
    }
    fn allowed(&self, itow: u32) -> bool {
        self.invalid_fix.is_none_or(|old| order(itow, old) > 0)
    }
    fn accept(&mut self, itow: u32, previous: Option<u32>) -> bool {
        if itow >= WEEK_MS {
            self.stats.invalid = self.stats.invalid.wrapping_add(1);
            return false;
        }
        match previous.map(|old| order(itow, old)) {
            Some(0) => {
                self.stats.duplicate = self.stats.duplicate.wrapping_add(1);
                false
            }
            Some(-1) => {
                self.stats.out_of_order = self.stats.out_of_order.wrapping_add(1);
                false
            }
            _ => true,
        }
    }
    fn recover_epoch(&mut self, itow: u32, now: u64, good: bool, resolved: bool) -> bool {
        if !good
            || !resolved
            || itow >= WEEK_MS
            || now.saturating_sub(self.pvt.received_tick_us) <= MAX_AGE_US
        {
            self.resync.count = 0;
            return false;
        }
        let c = &mut self.resync;
        if c.count > 0 && now.saturating_sub(c.received) > MAX_AGE_US {
            c.count = 0
        }
        if c.count > 0 && itow == c.itow {
            return false;
        }
        if c.count == 0
            || delta(itow, c.itow) > 1500
            || !timing(delta(itow, c.itow), age_ms(now, c.received))
            || !timing(delta(itow, c.first_itow), age_ms(now, c.first_us))
        {
            c.count = 1;
            c.first_itow = itow;
            c.first_us = now
        } else {
            c.count += 1
        }
        c.itow = itow;
        c.received = now;
        if c.count < 3 {
            return false;
        }
        self.new_epoch(true);
        self.epoch_resynced = true;
        self.stats.resync = self.stats.resync.wrapping_add(1);
        true
    }
    fn parse_pvt(&mut self, p: &[u8], now: u64) {
        self.stats.pvt = self.stats.pvt.wrapping_add(1);
        let itow = u32at(p, 0);
        let flags = p[21];
        let lon = i32at(p, 24);
        let lat = i32at(p, 28);
        let good = flags & 1 != 0
            && matches!(p[20], 3 | 4)
            && p[78] & 1 == 0
            && flags >> 6 != 3
            && (-1_800_000_000..=1_800_000_000).contains(&lon)
            && (-900_000_000..=900_000_000).contains(&lat)
            && u32at(p, 40) != u32::MAX
            && u32at(p, 44) != u32::MAX;
        let discontinuous = self.pvt_seen
            && itow < WEEK_MS
            && order(itow, self.pvt.itow_ms) < 0;
        // PVT receipt is a software validation event, not a fixed-delay clock
        // observation. Moving-base solution latency can change between epochs;
        // compressed arrivals must not fabricate a new GNSS domain. Absolute
        // time qualification belongs to the independent PPS/cohort evidence.
        if discontinuous {
            if !self.recover_epoch(itow, now, good, p[11] & 7 == 7) {
                self.stats.out_of_order = self.stats.out_of_order.wrapping_add(1);
                if !good {
                    self.invalidate();
                    self.relative.valid = false
                }
                return;
            }
        } else {
            self.resync.count = 0
        }
        if !good {
            self.note_invalid(itow)
        }
        if !self.accept(
            itow,
            if self.pvt_seen {
                Some(self.pvt.itow_ms)
            } else {
                None
            },
        ) {
            return;
        }
        let valid = good && self.allowed(itow);
        self.pvt_seen = true;
        self.pvt_time_resolved = p[11] & 7 == 7;
        let s = &mut self.pvt;
        s.source_epoch = self.epoch;
        s.source_sequence = s.source_sequence.wrapping_add(1);
        s.itow_ms = itow;
        s.received_tick_us = now;
        s.receive_time_valid = true;
        s.latitude_deg = lat as f64 * 1e-7;
        s.longitude_deg = lon as f64 * 1e-7;
        s.ellipsoid_height_m = i32at(p, 32) as f64 * 0.001;
        s.horizontal_accuracy_m = u32at(p, 40) as f32 * 0.001;
        s.vertical_accuracy_m = u32at(p, 44) as f32 * 0.001;
        s.fix_type = p[20] as u32;
        s.num_sv = p[23] as u32;
        s.fix_ok = flags & 1 != 0;
        s.differential = flags & 2 != 0;
        s.position_valid = valid;
        // Retain the previous decoded velocity on invalid fixes, independently flagged.
        if valid {
            s.velocity_east_mps = i32at(p, 52) as f32 * 0.001;
            s.velocity_north_mps = i32at(p, 48) as f32 * 0.001;
            s.velocity_up_mps = -(i32at(p, 56) as f32) * 0.001;
            s.speed_accuracy_mps = u32at(p, 68) as f32 * 0.001;
            s.velocity_valid = i32at(p, 60) >= 0 && u32at(p, 68) != u32::MAX;
            s.rtk_status = if s.differential && flags >> 6 == 1 {
                2
            } else if s.differential && flags >> 6 == 2 {
                3
            } else {
                1
            };
        } else {
            self.stats.invalid = self.stats.invalid.wrapping_add(1);
            self.invalidate()
        }
    }
    fn relative_mm(p: &[u8], i: usize, fine: usize) -> Option<i32> {
        let fine = p[fine] as i8 as i64;
        if !(-99..=99).contains(&fine) {
            return None;
        }
        let mm = i32at(p, i) as i64 * 100 + fine;
        let rounded = (mm + if mm < 0 { -5 } else { 5 }) / 10;
        i32::try_from(rounded).ok()
    }
    fn pvt_proves(&self, itow: u32, now: u64) -> bool {
        self.pvt_seen
            && self.pvt_time_resolved
            && self.pvt.position_valid
            && age_ms(now, self.pvt.received_tick_us) <= 1500
            && near(itow, self.pvt.itow_ms)
    }
    fn parse_relative(&mut self, p: &[u8], now: u64) {
        let itow = u32at(p, 4);
        let flags = u32at(p, 60);
        let carrier = (flags >> 3) & 3;
        let coordinates = [
            Self::relative_mm(p, 8, 32),
            Self::relative_mm(p, 12, 33),
            Self::relative_mm(p, 16, 34),
            Self::relative_mm(p, 20, 35),
        ];
        let length = coordinates[3].unwrap_or(0);
        let mut reason = 0;
        if p[0] != 1 {
            reason |= 1
        }
        if coordinates.iter().any(Option::is_none) {
            reason |= 2
        }
        if !(2400..=4300).contains(&length) {
            reason |= 4
        }
        if u32at(p, 52) > 18_000_000 {
            reason |= 8
        }
        if flags & 0x127 != 0x127 {
            reason |= 16
        }
        if flags & 0xc0 != 0 {
            reason |= 32
        }
        if !matches!(carrier, 1 | 2) {
            reason |= 64
        }
        if !self.allowed(itow) {
            reason |= 128
        }
        let r = &mut self.relative;
        r.raw_count = r.raw_count.wrapping_add(1);
        r.flags = flags;
        r.raw_baseline = length.max(0) as u32;
        r.raw_heading = i32at(p, 24);
        r.accuracy = u32at(p, 52);
        r.received = now;
        r.raw_itow = itow;
        r.reject = reason;
        // Validate any recovered GNSS domain against independently accepted PVT.
        if self.epoch_resynced
            && self.pvt_seen
            && itow < WEEK_MS
            && !self.pvt_proves(itow, now)
        {
            self.stats.out_of_order = self.stats.out_of_order.wrapping_add(1);
            self.relative.reject |= 256;
            return;
        }
        self.stats.relpos = self.stats.relpos.wrapping_add(1);
        if reason != 0
            && itow < WEEK_MS
            && self.relative.itow.is_none_or(|old| order(itow, old) >= 0)
        {
            self.relative.valid = false
        }
        if !self.accept(itow, self.relative.itow) {
            self.relative.reject |= 512;
            return;
        }
        let r = &mut self.relative;
        r.itow = Some(itow);
        r.accepted_received = now;
        r.heading = normalize(i32at(p, 24) as i64);
        r.carrier = carrier;
        r.moving = flags & 0x20 != 0;
        r.valid = reason == 0;
        if reason != 0 {
            self.stats.invalid = self.stats.invalid.wrapping_add(1);
            return;
        }
        r.valid_count = r.valid_count.wrapping_add(1);
        r.last_valid_tick = now;
        r.last_baseline = r.raw_baseline;
        r.last_heading = r.heading;
        r.last_carrier = carrier;
    }
    fn consume(&mut self, f: UbxFrame<'_>) {
        if f.class != 1 {
            return;
        }
        let p = f.payload;
        match f.id {
            7 => {
                if p.len() == 92 {
                    self.parse_pvt(p, f.received_tick_us)
                } else {
                    self.stats.length = self.stats.length.wrapping_add(1);
                    self.invalidate()
                }
            }
            3 => {
                if p.len() == 16 {
                    self.stats.status = self.stats.status.wrapping_add(1);
                    let itow = u32at(p, 0);
                    let stale = self.epoch_resynced
                        && self.pvt_seen
                        && itow < WEEK_MS
                        && !near(itow, self.pvt.itow_ms)
                        && self.relative.itow.is_none_or(|rel| !near(itow, rel));
                    if !stale && (p[5] & 1 == 0 || !matches!(p[4], 3 | 4)) {
                        self.note_invalid(itow)
                    }
                } else {
                    self.stats.length = self.stats.length.wrapping_add(1)
                }
            }
            0x3c => {
                if p.len() == 64 {
                    self.parse_relative(p, f.received_tick_us)
                } else {
                    self.stats.length = self.stats.length.wrapping_add(1);
                    self.relative.valid = false
                }
            }
            0x35 => {
                if p.len() < 8 || p.len() != 8 + 12 * p[5] as usize {
                    self.stats.length = self.stats.length.wrapping_add(1)
                } else if p[4] != 1 {
                    self.stats.invalid = self.stats.invalid.wrapping_add(1)
                } else {
                    self.stats.sat = [0; 4];
                    for record in p[8..].chunks_exact(12) {
                        let slot = match record[0] {
                            0 => Some(0),
                            3 => Some(1),
                            6 => Some(2),
                            2 => Some(3),
                            _ => None,
                        };
                        if let Some(i) = slot {
                            self.stats.sat[i] += 1
                        }
                    }
                }
            }
            _ => {}
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn packet(class: u8, id: u8, p: &[u8], out: &mut [u8]) -> usize {
        out[..6].copy_from_slice(&[0xb5, 0x62, class, id, p.len() as u8, (p.len() >> 8) as u8]);
        out[6..6 + p.len()].copy_from_slice(p);
        let (mut a, mut b) = (0u8, 0u8);
        for &v in &out[2..6 + p.len()] {
            a = a.wrapping_add(v);
            b = b.wrapping_add(a)
        }
        out[6 + p.len()] = a;
        out[7 + p.len()] = b;
        p.len() + 8
    }
    fn pvt(itow: u32) -> [u8; 92] {
        let mut p = [0u8; 92];
        p[..4].copy_from_slice(&itow.to_le_bytes());
        p[11] = 7;
        p[20] = 3;
        p[21] = 0x83;
        p[23] = 20;
        p[24..28].copy_from_slice(&123456789i32.to_le_bytes());
        p[28..32].copy_from_slice(&(-234567890i32).to_le_bytes());
        p[40..44].copy_from_slice(&12u32.to_le_bytes());
        p[44..48].copy_from_slice(&24u32.to_le_bytes());
        p[48..52].copy_from_slice(&3000i32.to_le_bytes());
        p[52..56].copy_from_slice(&(-4000i32).to_le_bytes());
        p[56..60].copy_from_slice(&(-5000i32).to_le_bytes());
        p[60..64].copy_from_slice(&7000i32.to_le_bytes());
        p[68..72].copy_from_slice(&10u32.to_le_bytes());
        p
    }
    fn feed(d: &mut Gnss, id: u8, p: &[u8], t: u64) {
        let mut b = [0; 128];
        let n = packet(1, id, p, &mut b);
        for &v in &b[..n] {
            d.feed(v, t);
        }
    }
    #[test]
    fn pvt_axes_quality_duplicates_and_loss() {
        let mut d = Gnss::new(Receiver::B);
        let mut p = pvt(1000);
        feed(&mut d, 7, &p, 1_000_000);
        let v = d.snapshot(8, 1_000_000);
        assert_eq!(v.source_id, 11);
        assert_eq!(v.source_sequence, 1);
        assert_eq!(v.counter_epoch, 8);
        assert!(v.position_valid && v.velocity_valid);
        assert_eq!(v.rtk_status, 3);
        assert!((v.latitude_deg + 23.456789).abs() < 1e-9);
        assert!((v.longitude_deg - 12.3456789).abs() < 1e-9);
        assert!((v.velocity_east_mps + 4.).abs() < 1e-6);
        assert!((v.velocity_up_mps - 5.).abs() < 1e-6);
        feed(&mut d, 7, &p, 1_100_000);
        assert_eq!(d.snapshot(8, 1_100_000).source_sequence, 1);
        assert_eq!(d.snapshot(8, 1_100_000).received_tick_us, 1_000_000);
        p[21] = 0;
        feed(&mut d, 7, &p, 1_200_000);
        let lost = d.snapshot(8, 1_200_000);
        assert!(!lost.position_valid);
        assert_eq!(lost.source_sequence, 1);
        assert_eq!(lost.received_tick_us, 1_000_000);
    }
    #[test]
    fn uart_restart_cannot_relabel_old_epoch_as_a_new_measurement() {
        let mut decoder = Gnss::new(Receiver::A);
        feed(&mut decoder, 7, &pvt(1000), 1_000_000);
        decoder.discontinuity();
        feed(&mut decoder, 7, &pvt(1000), 1_100_000);
        let lost = decoder.snapshot(1, 1_100_000);
        assert_eq!(lost.source_epoch, 2);
        assert_eq!(lost.source_sequence, 0);
        assert!(!lost.position_valid && !lost.receive_time_valid);
        assert!(lost.latitude_deg.is_nan());
        feed(&mut decoder, 7, &pvt(1200), 1_200_000);
        let next = decoder.snapshot(1, 1_200_000);
        assert_eq!(next.source_sequence, 1);
        assert!(next.position_valid);
    }
    #[test]
    fn timeout_does_not_refresh_or_fabricate() {
        let mut d = Gnss::new(Receiver::A);
        feed(&mut d, 7, &pvt(0), 0);
        let stale = d.snapshot(1, 1_501_000);
        assert!(!stale.position_valid);
        assert_eq!(stale.source_sequence, 1);
        assert_eq!(stale.received_tick_us, 0);
        d.discontinuity();
        assert_eq!(d.snapshot(1, 1_501_000).source_sequence, 0);
        assert_eq!(d.epoch(), 2);
    }
    #[test]
    fn epoch_week_wrap_and_resolved_clock_recovery() {
        let mut d = Gnss::new(Receiver::A);
        feed(&mut d, 7, &pvt(WEEK_MS - 100), 0);
        feed(&mut d, 7, &pvt(100), 200_000);
        assert_eq!(d.snapshot(1, 200_000).source_sequence, 2);
        // A forward iTOW leap alone cannot prove a changed GNSS domain from
        // software arrival intervals. It remains a raw, receipt-timed PVT.
        feed(&mut d, 7, &pvt(10_000), 2_000_000);
        feed(&mut d, 7, &pvt(11_000), 3_000_000);
        feed(&mut d, 7, &pvt(12_000), 4_000_000);
        assert_eq!(d.epoch(), 1);
        assert_eq!(d.snapshot(1, 4_000_000).source_sequence, 5);
        assert_eq!(d.snapshot(1, 4_000_000).itow_ms, 12_000);
        // A backwards source clock still requires the existing three
        // independent resolved, sequential recovery observations.
        feed(&mut d, 7, &pvt(1_000), 6_000_000);
        feed(&mut d, 7, &pvt(2_000), 7_000_000);
        assert_eq!(d.epoch(), 1);
        feed(&mut d, 7, &pvt(3_000), 8_000_000);
        assert_eq!(d.epoch(), 2);
        assert_eq!(d.snapshot(1, 8_000_000).source_sequence, 1);
        assert!(d.snapshot(1, 8_000_000).position_valid);
    }
    #[test]
    fn moving_base_receipt_phase_changes_do_not_reset_source_epoch() {
        let mut d = Gnss::new(Receiver::B);
        // Independent 1Hz epochs may arrive close together when the receiver
        // changes from waiting for base observations to a shorter solve delay.
        for (index, (itow, tick)) in [
            (1000, 1_000_000),
            (2000, 1_100_000),
            (3000, 2_100_000),
            (4000, 4_000_000),
            (5000, 4_010_000),
        ].into_iter().enumerate() {
            feed(&mut d, 7, &pvt(itow), tick);
            let v = d.snapshot(1, tick);
            assert_eq!(d.epoch(), 1);
            assert_eq!(v.source_sequence, index as u64 + 1);
            assert_eq!(v.itow_ms, itow);
            assert_eq!(v.received_tick_us, tick);
            assert!(v.position_valid);
        }
        assert_eq!(d.stats().resync, 0);
        // Neither duplicate nor backwards/replayed iTOW refreshes receipt.
        feed(&mut d, 7, &pvt(5000), 4_020_000);
        feed(&mut d, 7, &pvt(4000), 4_030_000);
        let v = d.snapshot(1, 4_030_000);
        assert_eq!(v.source_sequence, 5);
        assert_eq!(v.received_tick_us, 4_010_000);
        assert_eq!(d.epoch(), 1);
        assert!(!d.snapshot(1, 5_511_000).position_valid);
    }
    #[test]
    fn recovered_relative_domain_uses_pvt_epoch_not_arrival_rate() {
        let mut d = Gnss::new(Receiver::B);
        feed(&mut d, 7, &pvt(10_000), 0);
        for (itow, tick) in [(1000, 2_000_000), (2000, 3_000_000), (3000, 4_000_000)] {
            feed(&mut d, 7, &pvt(itow), tick);
        }
        assert_eq!(d.epoch(), 2);
        let mut rel = [0u8; 64];
        rel[0] = 1;
        rel[20..24].copy_from_slice(&300i32.to_le_bytes());
        rel[52..56].copy_from_slice(&20_000u32.to_le_bytes());
        rel[60..64].copy_from_slice(&0x12fu32.to_le_bytes());
        rel[4..8].copy_from_slice(&3000u32.to_le_bytes());
        feed(&mut d, 0x3c, &rel, 4_100_000);
        assert!(d.relative_snapshot(4_100_000).current_heading_valid);
        feed(&mut d, 7, &pvt(4000), 4_120_000);
        rel[4..8].copy_from_slice(&4000u32.to_le_bytes());
        feed(&mut d, 0x3c, &rel, 4_130_000);
        let accepted = d.relative_snapshot(4_130_000);
        assert!(accepted.current_heading_valid);
        assert_eq!(accepted.valid_count, 2);
        assert_eq!(d.epoch(), 2);
        // The original 1500ms same-source epoch neighbourhood is unchanged.
        rel[4..8].copy_from_slice(&6000u32.to_le_bytes());
        feed(&mut d, 0x3c, &rel, 4_140_000);
        assert_eq!(d.relative_snapshot(4_140_000).reject_reason & 256, 256);
        assert_eq!(d.relative_snapshot(4_140_000).valid_count, 2);
        // Even a near epoch cannot borrow a stale PVT as recovery evidence.
        rel[4..8].copy_from_slice(&5000u32.to_le_bytes());
        feed(&mut d, 0x3c, &rel, 5_621_000);
        assert_eq!(d.relative_snapshot(5_621_000).reject_reason & 256, 256);
        assert_eq!(d.relative_snapshot(5_621_000).valid_count, 2);
    }
    #[test]
    fn parser_checksum_lengths_and_interbyte_recovery() {
        let mut d = UbxParser::new();
        let mut b = [0; 128];
        let n = packet(1, 7, &pvt(1), &mut b);
        b[n - 1] ^= 1;
        for &v in &b[..n] {
            assert!(d.feed(v, 0).is_none())
        }
        assert_eq!(d.stats.checksum, 1);
        d.feed(0xb5, 1);
        let n = packet(1, 7, &pvt(2), &mut b);
        let mut frames = 0;
        for &v in &b[..n] {
            if d.feed(v, 100_002).is_some() {
                frames += 1
            }
        }
        assert_eq!(d.stats.timeout, 1);
        assert_eq!(frames, 1);
    }
    #[test]
    fn raw_bad_relpos_not_hidden() {
        let mut d = Gnss::new(Receiver::B);
        let mut p = [0u8; 64];
        p[0] = 1;
        p[4..8].copy_from_slice(&1000u32.to_le_bytes());
        p[20..24].copy_from_slice(&300i32.to_le_bytes());
        p[24..28].copy_from_slice(&(-100i32).to_le_bytes());
        p[52..56].copy_from_slice(&20u32.to_le_bytes());
        p[60..64].copy_from_slice(&0x137u32.to_le_bytes());
        feed(&mut d, 0x3c, &p, 1_000);
        let v = d.relative_snapshot(1_000);
        assert!(v.current_heading_valid);
        assert_eq!(v.raw_baseline_mm, 3000);
        assert_eq!(v.vehicle_heading_1e5deg, 17_999_900);
        p[32] = 100;
        p[4..8].copy_from_slice(&2000u32.to_le_bytes());
        feed(&mut d, 0x3c, &p, 1_001_000);
        let v = d.relative_snapshot(1_001_000);
        assert_eq!(v.raw_count, 2);
        assert_ne!(v.reject_reason & 2, 0);
        assert!(!v.current_heading_valid);
        assert_eq!(v.valid_count, 1);
    }
}
