//! YB-MRA02 parser. Vendor packets use an additive checksum (not a CRC).
//! No axis remapping, attitude fusion, heading policy or calibration is applied.
use h743_protocol::{RawImu, RawMag};
const TIMEOUT_US: u64 = 100_000;
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub bytes: u32,
    pub valid: u32,
    pub raw: u32,
    pub checksum: u32,
    pub length: u32,
    pub unsupported: u32,
    pub values: u32,
    pub partial_timeout: u32,
    pub discontinuities: u32,
}
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Event {
    Raw,
    Quaternion([f32; 4]),
    Euler([f32; 3]),
}
pub struct Imu {
    frame: [u8; 64],
    used: usize,
    length: usize,
    last_byte: Option<u64>,
    pub stats: Stats,
    epoch: u32,
    sequence: u64,
    received: u64,
    accel: [f32; 3],
    gyro: [f32; 3],
    mag: [f32; 3],
}
impl Imu {
    pub const fn new() -> Self {
        Self {
            frame: [0; 64],
            used: 0,
            length: 0,
            last_byte: None,
            stats: Stats {
                bytes: 0,
                valid: 0,
                raw: 0,
                checksum: 0,
                length: 0,
                unsupported: 0,
                values: 0,
                partial_timeout: 0,
                discontinuities: 0,
            },
            epoch: 1,
            sequence: 0,
            received: 0,
            accel: [f32::NAN; 3],
            gyro: [f32::NAN; 3],
            mag: [f32::NAN; 3],
        }
    }
    pub fn discontinuity(&mut self) {
        self.used = 0;
        self.last_byte = None;
        self.epoch = self.epoch.wrapping_add(1);
        self.sequence = 0;
        self.stats.discontinuities = self.stats.discontinuities.wrapping_add(1)
    }
    pub fn feed(&mut self, b: u8, now: u64) -> Option<Event> {
        if self.used != 0
            && self
                .last_byte
                .is_some_and(|last| now.saturating_sub(last) > TIMEOUT_US)
        {
            self.used = 0;
            self.stats.partial_timeout = self.stats.partial_timeout.wrapping_add(1)
        }
        self.last_byte = Some(now);
        self.stats.bytes = self.stats.bytes.wrapping_add(1);
        match self.used {
            0 => {
                if b == 0x7e {
                    self.frame[0] = b;
                    self.used = 1
                }
                return None;
            }
            1 => {
                if b == 0x23 {
                    self.frame[1] = b;
                    self.used = 2
                } else {
                    self.used = usize::from(b == 0x7e)
                }
                return None;
            }
            2 => {
                if !(5..=64).contains(&b) {
                    self.stats.length = self.stats.length.wrapping_add(1);
                    self.used = usize::from(b == 0x7e);
                    return None;
                }
                self.length = b as usize;
                self.frame[2] = b;
                self.used = 3;
                return None;
            }
            _ => {
                self.frame[self.used] = b;
                self.used += 1;
            }
        }
        if self.used < self.length {
            return None;
        }
        self.used = 0;
        let sum = self.frame[..self.length - 1]
            .iter()
            .fold(0u8, |sum, &x| sum.wrapping_add(x));
        if sum != b {
            self.stats.checksum = self.stats.checksum.wrapping_add(1);
            self.used = usize::from(b == 0x7e);
            return None;
        }
        let p = &self.frame[4..self.length - 1];
        let event = match (self.frame[3], self.length) {
            (4, 23) => {
                for axis in 0..3 {
                    let read = |i| i16::from_le_bytes([p[i], p[i + 1]]) as f32;
                    self.accel[axis] = read(2 * axis) * (16.0 / 32767.0) * 9.80665;
                    self.gyro[axis] =
                        read(6 + 2 * axis) * (2000.0 / 32767.0) * (core::f32::consts::PI / 180.0);
                    self.mag[axis] = read(12 + 2 * axis) * (800.0 / 32767.0);
                }
                self.sequence = self.sequence.wrapping_add(1);
                self.received = now;
                self.stats.raw = self.stats.raw.wrapping_add(1);
                Event::Raw
            }
            (0x16, 21) => {
                let mut q = [0.; 4];
                for (i, v) in q.iter_mut().enumerate() {
                    *v = read_float(&p[i * 4..i * 4 + 4])
                }
                let norm = q.iter().map(|v| v * v).sum::<f32>();
                if !norm.is_finite() || !(0.25..=2.25).contains(&norm) {
                    self.stats.values = self.stats.values.wrapping_add(1);
                    return None;
                }
                Event::Quaternion(q)
            }
            (0x26, 17) => {
                let mut e = [0.; 3];
                for (i, v) in e.iter_mut().enumerate() {
                    *v = read_float(&p[i * 4..i * 4 + 4])
                }
                if e.iter()
                    .any(|v| !v.is_finite() || v.abs() > 4.0 * core::f32::consts::PI)
                {
                    self.stats.values = self.stats.values.wrapping_add(1);
                    return None;
                }
                Event::Euler(e)
            }
            (4 | 0x16 | 0x26, _) => {
                self.stats.length = self.stats.length.wrapping_add(1);
                return None;
            }
            _ => {
                self.stats.unsupported = self.stats.unsupported.wrapping_add(1);
                return None;
            }
        };
        self.stats.valid = self.stats.valid.wrapping_add(1);
        Some(event)
    }
    pub fn snapshot(&self, counter_epoch: u32, now: u64) -> RawImu {
        let seen = self.sequence != 0;
        let age = if seen {
            now.checked_sub(self.received)
                .map(|age| (age / 1000).min(u32::MAX as u64) as u32)
                .unwrap_or(u32::MAX)
        } else {
            u32::MAX
        };
        RawImu {
            source_id: 20,
            counter_epoch,
            source_epoch: self.epoch,
            source_sequence: self.sequence,
            received_tick_us: self.received,
            receive_age_ms: age,
            accel_x_mps2: if seen { self.accel[0] } else { f32::NAN },
            accel_y_mps2: if seen { self.accel[1] } else { f32::NAN },
            accel_z_mps2: if seen { self.accel[2] } else { f32::NAN },
            gyro_x_rps: if seen { self.gyro[0] } else { f32::NAN },
            gyro_y_rps: if seen { self.gyro[1] } else { f32::NAN },
            gyro_z_rps: if seen { self.gyro[2] } else { f32::NAN },
            raw_valid: seen && age <= 100,
            receive_time_valid: seen,
        }
    }
    /// The slower magnetic stream retains the exact RAW packet identity and
    /// timestamp shared with 100 Hz accel/gyro; this is uncalibrated sensor axes.
    pub fn magnetic_snapshot(&self, counter_epoch: u32, now: u64) -> RawMag {
        let raw = self.snapshot(counter_epoch, now);
        let mag = self.magnetic_ut();
        RawMag {
            source_id: raw.source_id,
            counter_epoch: raw.counter_epoch,
            source_epoch: raw.source_epoch,
            source_sequence: raw.source_sequence,
            received_tick_us: raw.received_tick_us,
            receive_age_ms: raw.receive_age_ms,
            mag_x_ut: mag[0],
            mag_y_ut: mag[1],
            mag_z_ut: mag[2],
            raw_valid: raw.raw_valid,
            receive_time_valid: raw.receive_time_valid,
        }
    }
    pub fn magnetic_ut(&self) -> [f32; 3] {
        if self.sequence != 0 {
            self.mag
        } else {
            [f32::NAN; 3]
        }
    }
}
impl Default for Imu {
    fn default() -> Self {
        Self::new()
    }
}
fn read_float(p: &[u8]) -> f32 {
    f32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
#[cfg(test)]
mod tests {
    use super::*;
    fn raw() -> [u8; 23] {
        let mut p = [0; 23];
        p[..4].copy_from_slice(&[0x7e, 0x23, 23, 4]);
        for (i, v) in [32767i16, -32767, 0, 32767, -32767, 0, 32767, -32767, 0]
            .iter()
            .enumerate()
        {
            p[4 + i * 2..6 + i * 2].copy_from_slice(&v.to_le_bytes());
        }
        p[22] = p[..22].iter().fold(0u8, |a, &b| a.wrapping_add(b));
        p
    }
    #[test]
    fn raw_axes_si_identity_and_stale() {
        let mut d = Imu::new();
        for b in raw() {
            d.feed(b, 120_000);
        }
        let v = d.snapshot(7, 120_000);
        assert!(v.raw_valid);
        assert_eq!(v.source_sequence, 1);
        assert_eq!(v.received_tick_us, 120_000);
        assert!((v.accel_x_mps2 - 16. * 9.80665).abs() < 0.001);
        assert!((v.accel_y_mps2 + 16. * 9.80665).abs() < 0.001);
        assert!((v.gyro_x_rps - 2000. * core::f32::consts::PI / 180.).abs() < 0.0001);
        assert_eq!(d.magnetic_ut()[0], 800.);
        let expired = d.snapshot(7, 221_000);
        assert!(!expired.raw_valid);
        assert_eq!(expired.source_sequence, v.source_sequence);
        assert_eq!(expired.received_tick_us, v.received_tick_us);
    }
    #[test]
    fn bad_checksum_and_partial_recover() {
        let mut p = raw();
        p[22] ^= 1;
        let mut d = Imu::new();
        for b in p {
            d.feed(b, 0);
        }
        assert_eq!(d.stats.checksum, 1);
        d.feed(0x7e, 0);
        for b in raw() {
            d.feed(b, 100_001);
        }
        assert_eq!(d.stats.partial_timeout, 1);
        assert_eq!(d.snapshot(1, 100_001).source_sequence, 1);
        d.discontinuity();
        assert_eq!(d.snapshot(1, 100_001).source_sequence, 0);
        assert_eq!(d.snapshot(1, 100_001).source_epoch, 2);
    }
}
