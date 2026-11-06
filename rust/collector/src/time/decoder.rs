//! Fresh same-source GPS/UTC/leap/timepulse cohort, preserving original receive deadlines.
use super::{Support, TimeRef, gps_tai, reason};
#[derive(Clone, Debug, Default)]
pub struct Decoder {
    pub source_epoch: u32,
    pub tow_ms: u32,
    pub pvt_tow_ms: u32,
    pub accuracy_ns: u32,
    pub week: i32,
    pub fraction_ns: i32,
    pub gps_minus_utc: i32,
    pub gps_tai_ns: i64,
    pub pvt_utc_ns: i64,
    pub gps_sequence: u64,
    pub tp_sequence: u64,
    pub gps_received_us: u64,
    pub pvt_received_us: u64,
    pub leap_received_us: u64,
    pub gps_valid: bool,
    pub leap_offset_valid: bool,
    pub pvt_utc_valid: bool,
    pub ls_valid: bool,
    pub ls_event_valid: bool,
    pub leap_state: i16,
    pub leap_event_seconds: i32,
    pub current_ls: i32,
    pub rejected: u64,
    pub duplicates: u64,
    pub tp_received_us: u64,
    pub tp_payload: [u8; 16],
    pub have_tp: bool,
    pub tp_bound: bool,
    pub tp_bound_gps_sequence: u64,
    pub support_expires_us: u64,
    pub support_tai_minus_utc: i32,
    pub support_valid: bool,
    pub ls_seen: bool,
    pub ls_tow_ms: u32,
    pub ls_raw_received_us: u64,
    pub ls_candidate_received_us: u64,
    pub ls_raw_tow_ms: u32,
    pub ls_raw_count: u32,
    pub ls_resync_count: u32,
    pub ls_candidate_tow_ms: u32,
    pub ls_candidate_current_ls: i32,
    pub ls_candidate_event_seconds: i32,
    pub ls_raw_version: u8,
    pub ls_raw_valid_flags: u8,
    pub ls_raw_current_ls: u8,
    pub ls_raw_change: u8,
    pub ls_raw_disposition: u8,
    pub ls_candidate_seen: bool,
    pub ls_resync_pending: bool,
    pub ls_reference_qualified: bool,
}
fn u32le(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
fn fresh(now: u64, then: u64) -> bool {
    now >= then && now - then <= 2_000_000
}
fn calendar_ns(p: &[u8]) -> Option<i64> {
    let y = u16::from_le_bytes([p[4], p[5]]) as u32;
    let m = p[6] as u32;
    let d = p[7] as u32;
    let nano = u32le(&p[16..]) as i32;
    if !(1980..=2250).contains(&y)
        || !(1..=12).contains(&m)
        || d == 0
        || p[8] > 23
        || p[9] > 59
        || p[10] > 59
        || !(-999_999_999..=999_999_999).contains(&nano)
    {
        return None;
    }
    let days_month = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31];
    let leap = y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400));
    let max = days_month[m as usize - 1] + (m == 2 && leap) as u32;
    if d > max {
        return None;
    }
    let previous = y - 1;
    let mut days = previous as i64 * 365 + (previous / 4) as i64 - (previous / 100) as i64
        + (previous / 400) as i64
        - 719162;
    for i in 1..m {
        days += days_month[i as usize - 1] as i64 + (i == 2 && leap) as i64;
    }
    days += d as i64 - 1;
    Some(
        (days * 86400 + p[8] as i64 * 3600 + p[9] as i64 * 60 + p[10] as i64) * 1_000_000_000
            + nano as i64,
    )
}
impl Decoder {
    fn reject(&mut self, why: u32, reference: Option<&mut TimeRef>) {
        self.rejected = self.rejected.wrapping_add(1);
        self.support_valid = false;
        if let Some(r) = reference {
            r.invalidate(why);
        }
    }
    fn nav_cohort(&self, now: u64) -> bool {
        if !self.gps_valid
            || !self.leap_offset_valid
            || !self.pvt_utc_valid
            || self.pvt_tow_ms != self.tow_ms
            || !fresh(now, self.gps_received_us)
            || !fresh(now, self.pvt_received_us)
        {
            return false;
        }
        let delta =
            self.gps_tai_ns - (self.gps_minus_utc + 19) as i64 * 1_000_000_000 - self.pvt_utc_ns;
        (-200_000..=200_000).contains(&delta)
    }
    fn try_ls_resync(&mut self, now: u64) -> bool {
        if !self.ls_resync_pending {
            return false;
        }
        if !fresh(now, self.ls_candidate_received_us) {
            self.ls_resync_pending = false;
            return false;
        }
        if self.ls_reference_qualified
            || (self.ls_valid && self.ls_event_valid)
            || !self.nav_cohort(now)
            || self.ls_candidate_tow_ms != self.tow_ms
            || self.ls_candidate_current_ls != self.gps_minus_utc
        {
            return false;
        }
        self.ls_seen = true;
        self.ls_tow_ms = self.ls_candidate_tow_ms;
        self.leap_received_us = self.ls_candidate_received_us;
        self.current_ls = self.ls_candidate_current_ls;
        self.leap_event_seconds = self.ls_candidate_event_seconds;
        self.ls_valid = true;
        self.ls_event_valid = true;
        self.leap_state = 0;
        self.ls_reference_qualified = true;
        self.ls_resync_pending = false;
        self.ls_resync_count = self.ls_resync_count.wrapping_add(1);
        self.ls_raw_disposition = 5;
        true
    }
    fn accept_ls(&mut self, p: &[u8], rx: u64) {
        self.ls_seen = true;
        self.ls_tow_ms = u32le(p);
        self.leap_received_us = rx;
        self.current_ls = p[9] as i8 as i32;
        self.leap_event_seconds = u32le(&p[12..]) as i32;
        let change = p[11] as i8 as i16;
        self.ls_valid = p[4] == 0 && p[23] & 1 != 0 && p[23] & 0xfc == 0;
        self.ls_event_valid = p[23] & 2 != 0;
        self.leap_state = if (-1..=1).contains(&change) {
            change
        } else {
            2
        };
        if self.leap_state == 2 {
            self.ls_valid = false;
        }
        self.ls_raw_disposition = 1;
    }
    pub fn verify_label(&mut self, now: u64, reference: Option<&mut TimeRef>) {
        if !self.have_tp
            || !self.gps_valid
            || !fresh(now, self.gps_received_us)
            || now < self.tp_received_us
            || now - self.tp_received_us > 980_000
        {
            return;
        }
        let p = self.tp_payload;
        let Some(tai) = gps_tai(u16::from_le_bytes([p[12], p[13]]) as i32, u32le(&p), 0) else {
            return;
        };
        if self.tp_bound && self.gps_sequence != self.tp_bound_gps_sequence {
            return;
        }
        let delta = tai - self.gps_tai_ns;
        if delta > 1_002_000_000 {
            return;
        }
        if delta <= 0 {
            self.have_tp = false;
            self.rejected = self.rejected.wrapping_add(1);
            return;
        }
        self.tp_bound = true;
        self.tp_bound_gps_sequence = self.gps_sequence;
        // label_next requires previously qualified support and an independently seeded integer identity.
        if let Some(r) = reference {
            r.label_next(
                now,
                tai,
                self.source_epoch,
                self.gps_sequence,
                self.tp_sequence,
                self.gps_minus_utc + 19,
                if self.ls_valid { self.leap_state } else { 2 },
                u32le(&p[8..]) as i32,
                p[14] & 0x10 == 0,
            );
        }
    }
    /// Pass a reference only for physical receiver A. Receiver B remains diagnostic.
    // Keep the independently versioned evidence dimensions explicit at this state-machine boundary.
    #[allow(clippy::too_many_arguments)]
    pub fn observe(
        &mut self,
        class: u8,
        id: u8,
        p: &[u8],
        rx: u64,
        time_valid: bool,
        epoch: u32,
        mut reference: Option<&mut TimeRef>,
    ) {
        if (self.source_epoch != 0 && self.source_epoch != epoch) || (class == 0xff && id == 0xff) {
            *self = Self::default();
            if let Some(r) = reference.as_deref_mut() {
                r.invalidate(reason::SOURCE_RESET);
            }
        }
        self.source_epoch = epoch;
        if !time_valid {
            return;
        }
        if class == 1 && id == 0x20 && p.len() == 16 {
            let tow = u32le(p);
            let acc = u32le(&p[12..]);
            let frac = u32le(&p[4..]) as i32;
            let week = i16::from_le_bytes([p[8], p[9]]) as i32;
            let tai = gps_tai(week, tow, frac).filter(|_| {
                p[11] & 3 == 3 && p[11] & 0xf8 == 0 && (-500_000..=500_000).contains(&frac)
            });
            let Some(tai) = tai else {
                self.gps_valid = false;
                self.reject(reason::NO_LABEL, reference);
                return;
            };
            if self.gps_valid && tai <= self.gps_tai_ns {
                if tai == self.gps_tai_ns {
                    self.duplicates = self.duplicates.wrapping_add(1);
                } else {
                    self.reject(reason::TIME_JUMP, reference);
                }
                return;
            }
            self.tow_ms = tow;
            self.week = week;
            self.fraction_ns = frac;
            self.gps_tai_ns = tai;
            self.accuracy_ns = acc;
            self.gps_received_us = rx;
            self.gps_sequence = self.gps_sequence.wrapping_add(1);
            self.gps_valid = true;
            self.leap_offset_valid = p[11] & 4 != 0;
            self.gps_minus_utc = p[10] as i8 as i32;
            if !(-64..=64).contains(&self.gps_minus_utc) {
                self.leap_offset_valid = false;
            }
        } else if class == 1 && id == 7 && p.len() == 92 {
            self.pvt_tow_ms = u32le(p);
            self.pvt_received_us = rx;
            match (p[11] & 7 == 7, calendar_ns(p)) {
                (true, Some(utc_ns)) => {
                    self.pvt_utc_valid = true;
                    self.pvt_utc_ns = utc_ns;
                }
                _ => {
                    self.pvt_utc_valid = false;
                    self.support_valid = false;
                }
            }
        } else if class == 1 && id == 0x26 && p.len() == 24 {
            let tow = u32le(p);
            self.ls_raw_received_us = rx;
            self.ls_raw_tow_ms = tow;
            self.ls_raw_count = self.ls_raw_count.wrapping_add(1);
            self.ls_raw_version = p[4];
            self.ls_raw_valid_flags = p[23];
            self.ls_raw_current_ls = p[9];
            self.ls_raw_change = p[11];
            self.ls_raw_disposition = 0;
            if tow >= 604_800_000 {
                self.support_valid = false;
                self.rejected = self.rejected.wrapping_add(1);
                self.ls_resync_pending = false;
                self.ls_raw_disposition = 6;
                return;
            }
            if p[4] != 0
                || p[23] != 3
                || p[11] as i8 != 0
                || (self.leap_offset_valid && p[9] as i8 as i32 != self.gps_minus_utc)
            {
                self.ls_resync_pending = false;
            }
            if self.ls_seen {
                let advance = (tow + 604_800_000 - self.ls_tow_ms) % 604_800_000;
                if advance == 0 {
                    self.duplicates = self.duplicates.wrapping_add(1);
                    self.ls_raw_disposition = 2;
                    return;
                }
                if advance >= 302_400_000 {
                    self.ls_raw_disposition = 3;
                    let ahead = (tow + 604_800_000 - self.tow_ms) % 604_800_000;
                    let ca = (tow + 604_800_000 - self.ls_candidate_tow_ms) % 604_800_000;
                    if !self.ls_reference_qualified
                        && (!self.ls_valid || !self.ls_event_valid)
                        && p[4] == 0
                        && p[23] == 3
                        && p[11] as i8 == 0
                        && self.gps_valid
                        && self.leap_offset_valid
                        && fresh(rx, self.gps_received_us)
                        && p[9] as i8 as i32 == self.gps_minus_utc
                        && ahead <= 1000
                        && (!self.ls_candidate_seen || (ca != 0 && ca < 302_400_000))
                    {
                        self.ls_candidate_tow_ms = tow;
                        self.ls_candidate_received_us = rx;
                        self.ls_candidate_current_ls = p[9] as i8 as i32;
                        self.ls_candidate_event_seconds = u32le(&p[12..]) as i32;
                        self.ls_candidate_seen = true;
                        self.ls_resync_pending = true;
                        self.ls_raw_disposition = 4;
                    }
                    if !self.try_ls_resync(rx) {
                        self.duplicates = self.duplicates.wrapping_add(1);
                        if self.ls_reference_qualified {
                            self.ls_valid = false;
                            self.reject(reason::TIME_JUMP, reference);
                        }
                        return;
                    }
                } else {
                    self.accept_ls(p, rx);
                }
            } else {
                self.accept_ls(p, rx);
            }
            if !self.ls_valid
                || !self.ls_event_valid
                || self.leap_state != 0
                || (self.leap_offset_valid && self.current_ls != self.gps_minus_utc)
            {
                self.support_valid = false;
            }
        } else if class == 0x0d && id == 1 && p.len() == 16 {
            let tow = u32le(p);
            let flags = p[14];
            let rf = p[15];
            if flags & 0x21 != 0
                || flags & 0xc0 != 0
                || rf & 15 != 0
                || tow >= 604_800_000
                || !tow.is_multiple_of(1000)
                || u32le(&p[4..]) != 0
            {
                self.have_tp = false;
                self.reject(reason::NO_LABEL, reference);
                return;
            }
            let Some(label) = gps_tai(u16::from_le_bytes([p[12], p[13]]) as i32, tow, 0) else {
                self.support_valid = false;
                self.rejected = self.rejected.wrapping_add(1);
                return;
            };
            let previous = gps_tai(
                u16::from_le_bytes([self.tp_payload[12], self.tp_payload[13]]) as i32,
                u32le(&self.tp_payload),
                0,
            );
            if self.tp_sequence != 0 && previous.is_some_and(|v| label <= v) {
                self.duplicates = self.duplicates.wrapping_add(1);
                return;
            }
            self.tp_payload.copy_from_slice(p);
            self.tp_bound = false;
            self.tp_sequence = self.tp_sequence.wrapping_add(1);
            self.tp_received_us = rx;
            self.have_tp = true;
        }
        self.try_ls_resync(rx);
        if self.ls_seen
            && self.ls_valid
            && self.ls_event_valid
            && self.leap_state == 0
            && self.ls_tow_ms == self.tow_ms
            && self.current_ls == self.gps_minus_utc
            && fresh(rx, self.leap_received_us)
            && self.nav_cohort(rx)
        {
            self.ls_reference_qualified = true;
        }
        if !self.leap_offset_valid
            || (self.support_valid && self.support_tai_minus_utc != self.gps_minus_utc + 19)
        {
            self.support_valid = false;
        }
        if self.gps_valid
            && self.leap_offset_valid
            && self.pvt_utc_valid
            && self.pvt_tow_ms == self.tow_ms
            && self.ls_valid
            && self.ls_event_valid
            && self.leap_state == 0
            && self.current_ls == self.gps_minus_utc
            && self.have_tp
            && fresh(rx, self.gps_received_us)
            && fresh(rx, self.pvt_received_us)
            && fresh(rx, self.leap_received_us)
            && fresh(rx, self.tp_received_us)
        {
            let delta = self.gps_tai_ns
                - (self.gps_minus_utc + 19) as i64 * 1_000_000_000
                - self.pvt_utc_ns;
            if (-200_000..=200_000).contains(&delta) {
                let oldest = self
                    .gps_received_us
                    .min(self.pvt_received_us)
                    .min(self.leap_received_us)
                    .min(self.tp_received_us);
                self.support_expires_us = oldest.saturating_add(2_000_000);
                self.support_tai_minus_utc = self.gps_minus_utc + 19;
                self.support_valid = true;
            } else {
                self.support_valid = false;
            }
        }
        self.verify_label(rx, reference);
    }
    pub fn measurement(&self, tow: u32, now: u64) -> Option<i64> {
        (self.gps_valid && fresh(now, self.gps_received_us) && tow == self.tow_ms)
            .then_some(self.gps_tai_ns)
    }
    /// Caller fills counter/config epochs and intersects this with fresh Config phase evidence.
    pub fn support(&self, now: u64) -> Support {
        Support {
            source_epoch: self.source_epoch,
            tai_minus_utc_s: self.support_tai_minus_utc,
            leap_state: self.leap_state,
            expires_tick_us: self.support_expires_us,
            qualified: self.support_valid && now < self.support_expires_us,
            ..Support::default()
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn gps(tow: u32) -> [u8; 16] {
        let mut p = [0; 16];
        p[..4].copy_from_slice(&tow.to_le_bytes());
        p[8..10].copy_from_slice(&2441u16.to_le_bytes());
        p[10] = 18;
        p[11] = 7;
        p[12..16].copy_from_slice(&40u32.to_le_bytes());
        p
    }
    fn tp(tow: u32, flags: u8) -> [u8; 16] {
        let mut p = [0; 16];
        p[..4].copy_from_slice(&tow.to_le_bytes());
        p[12..14].copy_from_slice(&2441u16.to_le_bytes());
        p[14] = flags;
        p
    }
    fn ls(tow: u32) -> [u8; 24] {
        let mut p = [0; 24];
        p[..4].copy_from_slice(&tow.to_le_bytes());
        p[9] = 18;
        p[23] = 3;
        p
    }
    fn pvt(second: u32) -> [u8; 92] {
        let mut p = [0; 92];
        p[..4].copy_from_slice(&(second * 1000).to_le_bytes());
        p[4..6].copy_from_slice(&2026u16.to_le_bytes());
        p[6] = 10;
        p[7] = 17;
        p[8] = 23;
        p[9] = 59;
        p[10] = (42 + second) as u8;
        p[11] = 7;
        p
    }
    #[test]
    fn cohort_order_original_deadline_and_qerr_invalid_not_total_error() {
        let mut d = Decoder::default();
        let mut r = TimeRef::new(1);
        r.pps(0, 0, false);
        let base = 315_964_800i64 + 2441 * 604800;
        for pulse in 0..6u32 {
            let tick = pulse as u64 * 1_000_000;
            d.observe(
                0x0d,
                1,
                &tp((pulse + 1) * 1000, 0x10),
                tick + 100_000,
                true,
                1,
                Some(&mut r),
            );
            d.observe(
                1,
                0x26,
                &ls(pulse * 1000),
                tick + 101_000,
                true,
                1,
                Some(&mut r),
            );
            d.observe(
                1,
                0x20,
                &gps(pulse * 1000),
                tick + 102_000,
                true,
                1,
                Some(&mut r),
            );
            d.observe(1, 7, &pvt(pulse), tick + 103_000, true, 1, Some(&mut r));
            let mut proof = d.support(tick + 103_000);
            assert!(proof.qualified);
            assert_eq!(proof.expires_tick_us, tick + 2_100_000);
            proof.counter_epoch = 1;
            proof.config_epoch = 22;
            r.support(tick + 103_000, Some(proof));
            for sub in 1..=8u32 {
                let now = tick + 100_000 + sub as u64 * 100_000;
                d.observe(
                    1,
                    0x20,
                    &gps(pulse * 1000 + sub * 100),
                    now,
                    true,
                    1,
                    Some(&mut r),
                );
                let mut proof = d.support(now);
                assert_eq!(proof.expires_tick_us, tick + 2_100_000);
                proof.counter_epoch = 1;
                proof.config_epoch = 22;
                r.support(now, Some(proof));
                if pulse == 2 && sub == 5 {
                    assert!(r.coarse_seed(
                        now,
                        2_500_000,
                        (base - 18 + 2) * 1_000_000_000 + 400_000_000,
                        200_000_000,
                        1,
                        1,
                        22
                    ));
                }
            }
            r.pps(tick + 1_000_000, pulse + 1, false);
            assert_eq!(r.tai_valid, pulse >= 2);
        }
        assert_eq!(d.gps_sequence, 54);
        assert_eq!(r.anchor_tai_ns, (base + 19 + 6) * 1_000_000_000);
        assert_eq!(r.anchor_tick_us, 6_000_000);
        assert!(!r.qerr_valid);
        assert!(!r.uncertainty_known);
    }
    #[test]
    fn timels_cold_start_resync_needs_independent_matching_utc() {
        let mut d = Decoder::default();
        let mut first = ls(16000);
        first[23] = 0;
        d.observe(1, 0x26, &first, 16_798_674, true, 1, None);
        assert!(!d.ls_valid);
        let mut g = gps(447_498_000);
        g[8..10].copy_from_slice(&2442u16.to_le_bytes());
        g[4..8].copy_from_slice(&236_802i32.to_le_bytes());
        let mut p = [0; 92];
        p[..4].copy_from_slice(&447_498_000u32.to_le_bytes());
        p[4..6].copy_from_slice(&2026u16.to_le_bytes());
        p[6] = 10;
        p[7] = 30;
        p[8] = 4;
        p[9] = 18;
        p[11] = 7;
        p[16..20].copy_from_slice(&236_802i32.to_le_bytes());
        let now = 97_089_123_228;
        d.observe(1, 0x20, &g, now, true, 1, None);
        let l = ls(447_498_000);
        d.observe(1, 0x26, &l, now + 1000, true, 1, None);
        assert!(d.ls_resync_pending);
        assert_eq!(d.ls_resync_count, 0);
        d.observe(1, 0x26, &l, now + 500_000, true, 1, None);
        assert_eq!(d.ls_candidate_received_us, now + 1000);
        d.observe(1, 7, &p, now + 501_000, true, 1, None);
        assert_eq!(d.ls_resync_count, 1);
        assert!(d.ls_reference_qualified);
        assert_eq!(d.leap_received_us, now + 1000);
        let mut t = tp(447_499_000, 0x1a);
        t[12..14].copy_from_slice(&2442u16.to_le_bytes());
        d.observe(0x0d, 1, &t, now + 502_000, true, 1, None);
        assert!(d.support(now + 502_000).qualified);
        let expires = d.support_expires_us;
        d.observe(1, 0x26, &l, now + 503_000, true, 1, None);
        assert_eq!(d.support_expires_us, expires);
        d.observe(1, 0x26, &ls(447_497_000), now + 504_000, true, 1, None);
        assert!(!d.support(now + 504_000).qualified);
        assert!(!d.ls_valid);
    }
    #[test]
    fn unlocked_pulse_revokes_but_duplicate_does_not_extend() {
        let mut d = Decoder::default();
        d.observe(0x0d, 1, &tp(1000, 0), 100, true, 1, None);
        d.observe(0x0d, 1, &tp(1000, 0), 200, true, 1, None);
        assert_eq!(d.tp_received_us, 100);
        assert_eq!(d.duplicates, 1);
        d.observe(0x0d, 1, &tp(2000, 0x20), 300, true, 1, None);
        assert!(!d.have_tp);
        assert!(!d.support(300).qualified);
    }
}
