//! PPS and absolute-time evidence. Integer alias resolution never implies a physical error bound.
pub const FRESH_US: u64 = 1_500_000;
const SECOND: i64 = 1_000_000_000;
pub mod reason {
    pub const NO_PPS: u32 = 1;
    pub const NO_LABEL: u32 = 2;
    pub const INTEGER_AMBIGUOUS: u32 = 4;
    pub const SEQUENCE: u32 = 8;
    pub const OVER_CAPTURE: u32 = 16;
    pub const SOURCE_RESET: u32 = 32;
    pub const TIME_JUMP: u32 = 64;
    pub const OVERFLOW: u32 = 128;
    pub const NO_SUPPORT: u32 = 256;
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum State {
    #[default]
    Unsynced = 0,
    Acquiring = 1,
    Locked = 2,
    Holdover = 3,
    Fault = 4,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Anchor {
    pub tick_us: u64,
    pub tai_ns: i64,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Support {
    pub counter_epoch: u32,
    pub source_epoch: u32,
    pub config_epoch: u32,
    pub expires_tick_us: u64,
    pub tai_minus_utc_s: i32,
    pub qualified: bool,
    pub leap_state: i16,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct TimeRef {
    pub state: State,
    pub pps_seen: bool,
    pub pending: bool,
    pub streak: u8,
    pub integer_contract_verified: bool,
    pub tai_valid: bool,
    pub utc_valid: bool,
    pub uncertainty_known: bool,
    pub rate_bound_known: bool,
    pub qerr_valid: bool,
    pub anchors_used: usize,
    pub utc_available: bool,
    pub support_seen: bool,
    pub support_qualified: bool,
    pub captures_used: usize,
    pub seed_seen: bool,
    pub counter_epoch: u32,
    pub reference_epoch: u32,
    pub mapping_epoch: u32,
    pub source_epoch: u32,
    pub config_epoch: u32,
    pub reason_flags: u32,
    pub pps_sequence: u32,
    pub rate_error_ppb: u32,
    pub map_sequence: u64,
    pub last_edge_us: u64,
    pub pending_received_us: u64,
    pub timegps_sequence: u64,
    pub timtp_sequence: u64,
    pub uncertainty_ns: u64,
    pub support_expires_tick_us: u64,
    pub seed_highwater_us: u64,
    pub pending_tai_ns: i64,
    pub anchor_tai_ns: i64,
    pub anchor_tick_us: u64,
    pub period_us: u64,
    pub tai_minus_utc_s: i32,
    pub raw_qerr_ps: i32,
    pub leap_state: i16,
    pub captures: [u64; 3],
    pub anchors: [Anchor; 8],
}
impl TimeRef {
    pub fn new(counter_epoch: u32) -> Self {
        Self {
            counter_epoch,
            reference_epoch: 1,
            mapping_epoch: 1,
            leap_state: 2,
            reason_flags: reason::NO_PPS | reason::NO_LABEL,
            ..Self::default()
        }
    }
    fn revise(&mut self) {
        self.map_sequence = self.map_sequence.wrapping_add(1).max(1);
    }
    fn state(&mut self, state: State) {
        if self.state != state {
            self.state = state;
            self.revise();
        }
    }
    fn clear(&mut self) {
        self.tai_valid = false;
        self.utc_valid = false;
        self.pending = false;
        self.streak = 0;
        self.integer_contract_verified = false;
        self.anchors_used = 0;
        self.captures_used = 0;
        self.uncertainty_known = false;
        self.rate_bound_known = false;
        self.qerr_valid = false;
    }
    pub fn invalidate(&mut self, reason: u32) {
        if self.state != State::Fault
            || self.reason_flags != reason
            || self.pending
            || self.tai_valid
            || self.captures_used != 0
        {
            self.reference_epoch = self.reference_epoch.wrapping_add(1);
            self.mapping_epoch = self.mapping_epoch.wrapping_add(1);
            if self.state == State::Fault {
                self.revise();
            }
        }
        self.clear();
        self.state(State::Fault);
        self.reason_flags = reason;
    }
    fn supported(&self, now: u64) -> bool {
        self.support_qualified && now < self.support_expires_tick_us
    }
    pub fn valid_until(&self) -> u64 {
        self.anchor_tick_us
            .saturating_add(FRESH_US)
            .min(self.support_expires_tick_us)
    }
    pub fn support(&mut self, now: u64, p: Option<Support>) {
        self.expire(now);
        let Some(p) = p else {
            if self.support_qualified || self.pending || self.tai_valid {
                self.invalidate(reason::NO_SUPPORT);
            }
            self.support_qualified = false;
            return;
        };
        let context = self.source_epoch != p.source_epoch
            || self.config_epoch != p.config_epoch
            || self.tai_minus_utc_s != p.tai_minus_utc_s
            || self.leap_state != p.leap_state;
        let changed = self.support_seen && context;
        let prior = self.map_sequence;
        let prior_until = self.valid_until();
        let valid = p.qualified
            && p.counter_epoch == self.counter_epoch
            && now < p.expires_tick_us
            && p.leap_state == 0
            && (-64..=128).contains(&p.tai_minus_utc_s);
        if changed || p.counter_epoch != self.counter_epoch {
            self.invalidate(reason::SOURCE_RESET);
            if changed && self.map_sequence == prior {
                self.reference_epoch = self.reference_epoch.wrapping_add(1);
                self.mapping_epoch = self.mapping_epoch.wrapping_add(1);
                self.revise();
            }
        } else if (!valid && (self.support_qualified || self.pending || self.tai_valid))
            || (!self.support_qualified && valid && self.captures_used != 0)
        {
            self.invalidate(reason::NO_SUPPORT);
        }
        if changed {
            self.timegps_sequence = 0;
            self.timtp_sequence = 0;
        }
        self.support_seen = true;
        self.support_qualified = valid;
        self.source_epoch = p.source_epoch;
        self.config_epoch = p.config_epoch;
        self.support_expires_tick_us = p.expires_tick_us;
        self.tai_minus_utc_s = p.tai_minus_utc_s;
        self.leap_state = p.leap_state;
        self.utc_available = valid;
        if (context || self.valid_until() != prior_until) && self.map_sequence == prior {
            self.revise();
        }
    }
    fn append(&mut self, tick: u64, tai: i64) {
        if self.anchors_used == 8 {
            self.anchors.copy_within(1..8, 0);
            self.anchors_used -= 1;
        }
        self.anchors[self.anchors_used] = Anchor {
            tick_us: tick,
            tai_ns: tai,
        };
        self.anchors_used += 1;
        self.anchor_tick_us = tick;
        self.anchor_tai_ns = tai;
        self.period_us = if self.anchors_used > 1 {
            (tick - self.anchors[0].tick_us) / (self.anchors_used as u64 - 1)
        } else {
            1_000_000
        };
        self.streak = self.streak.saturating_add(1);
        self.revise();
    }
    fn try_seed(&mut self) -> i8 {
        if !self.pending
            || self.captures_used == 0
            || self.pending_received_us > self.captures[self.captures_used - 1]
        {
            return 0;
        }
        self.pending = false;
        if self.captures_used != 3 {
            return -1;
        }
        let prev = self.captures[1];
        let next = self.captures[2];
        let m2 = self.pending_received_us;
        if m2 <= prev || m2 >= next {
            return -1;
        }
        let period = next - prev;
        let phase = m2 - prev;
        if phase * 4 < period || phase * 4 > period * 3 {
            return -1;
        }
        self.reference_epoch = self.reference_epoch.wrapping_add(1);
        self.mapping_epoch = self.mapping_epoch.wrapping_add(1);
        self.append(prev, self.pending_tai_ns);
        self.append(next, self.pending_tai_ns + SECOND);
        self.integer_contract_verified = true;
        self.tai_valid = true;
        self.utc_valid = true;
        self.state(State::Locked);
        self.reason_flags = 0;
        self.uncertainty_known = false;
        self.rate_bound_known = false;
        1
    }
    pub fn expire(&mut self, now: u64) {
        if self.support_qualified && !self.supported(now) {
            self.support_qualified = false;
            self.utc_available = false;
            self.invalidate(reason::NO_SUPPORT);
        }
        if self.pending
            && (now < self.pending_received_us || now - self.pending_received_us > FRESH_US)
        {
            self.invalidate(reason::INTEGER_AMBIGUOUS);
        }
        if !self.pps_seen {
            if self.state != State::Fault {
                self.state(State::Unsynced);
                self.reason_flags = reason::NO_PPS | reason::NO_LABEL;
            }
            return;
        }
        if (now < self.last_edge_us || now - self.last_edge_us > FRESH_US)
            && self.state != State::Holdover
        {
            self.invalidate(if now < self.last_edge_us {
                reason::TIME_JUMP
            } else {
                reason::NO_PPS
            });
            self.state(State::Holdover);
        }
    }
    /// Caller first consumes an actual-TC probe witness bound to the live boot and host nonce.
    // Keep the independently versioned evidence dimensions explicit at this state-machine boundary.
    #[allow(clippy::too_many_arguments)]
    pub fn coarse_seed(
        &mut self,
        now: u64,
        m2: u64,
        lower: i64,
        width: u64,
        counter: u32,
        source: u32,
        config: u32,
    ) -> bool {
        self.expire(now);
        if !self.supported(now)
            || counter != self.counter_epoch
            || source != self.source_epoch
            || config != self.config_epoch
            || now < m2
            || now - m2 > FRESH_US
            || lower <= 0
            || width > (i64::MAX - lower) as u64
            || (self.seed_seen && m2 <= self.seed_highwater_us)
            || self.pending
            || self.tai_valid
        {
            return false;
        }
        let upper = lower + width as i64;
        let mut second = lower / SECOND;
        if second < 315_964_800 || second != upper / SECOND {
            return false;
        }
        second += self.tai_minus_utc_s as i64;
        if second <= 0 || second > i64::MAX / SECOND - 1 {
            return false;
        }
        self.seed_seen = true;
        self.seed_highwater_us = m2;
        self.pending = true;
        self.pending_received_us = m2;
        self.pending_tai_ns = second * SECOND;
        self.state(State::Acquiring);
        self.reason_flags = reason::INTEGER_AMBIGUOUS;
        self.try_seed() >= 0
    }
    pub fn pps(&mut self, edge: u64, sequence: u32, overcapture: bool) -> bool {
        let consecutive = self.pps_seen
            && sequence.wrapping_sub(self.pps_sequence) == 1
            && edge > self.last_edge_us
            && (900_000..=1_100_000).contains(&(edge - self.last_edge_us));
        if self.support_qualified && !self.supported(edge) {
            self.support_qualified = false;
            self.utc_available = false;
            self.invalidate(reason::NO_SUPPORT);
        }
        if self.pending && edge.abs_diff(self.pending_received_us) > FRESH_US {
            self.invalidate(reason::INTEGER_AMBIGUOUS);
        }
        if self.pps_seen && !consecutive {
            self.invalidate(reason::SEQUENCE);
        }
        if overcapture {
            self.invalidate(reason::OVER_CAPTURE);
        }
        self.pps_seen = true;
        self.pps_sequence = sequence;
        self.last_edge_us = edge;
        if overcapture {
            return false;
        }
        if self.captures_used == 3 {
            self.captures.copy_within(1..3, 0);
            self.captures_used = 2;
        }
        self.captures[self.captures_used] = edge;
        self.captures_used += 1;
        if self.tai_valid {
            let Some(tai) = self.anchor_tai_ns.checked_add(SECOND) else {
                self.invalidate(reason::OVERFLOW);
                return false;
            };
            self.append(edge, tai);
            return true;
        }
        if self.supported(edge) && self.try_seed() == 1 {
            return true;
        }
        self.state(State::Acquiring);
        self.reason_flags = (self.reason_flags
            & (reason::SEQUENCE
                | reason::OVER_CAPTURE
                | reason::SOURCE_RESET
                | reason::TIME_JUMP
                | reason::OVERFLOW))
            | reason::INTEGER_AMBIGUOUS
            | if self.supported(edge) {
                0
            } else {
                reason::NO_SUPPORT
            };
        false
    }
    // Keep the independently versioned evidence dimensions explicit at this state-machine boundary.
    #[allow(clippy::too_many_arguments)]
    pub fn label_next(
        &mut self,
        rx: u64,
        tai: i64,
        epoch: u32,
        gps_seq: u64,
        tp_seq: u64,
        offset: i32,
        leap: i16,
        qerr: i32,
        qvalid: bool,
    ) -> bool {
        if !self.pps_seen || rx >= self.last_edge_us {
            self.expire(rx);
        }
        if !self.tai_valid || !self.supported(rx) {
            return false;
        }
        if self.support_seen
            && (epoch != self.source_epoch || offset != self.tai_minus_utc_s || leap != 0)
        {
            self.invalidate(reason::SOURCE_RESET);
            return false;
        }
        if tai <= 0
            || tai % SECOND != 0
            || gps_seq == 0
            || tp_seq == 0
            || tp_seq <= self.timtp_sequence
            || tai < self.anchor_tai_ns
        {
            return false;
        }
        if tai != self.anchor_tai_ns && self.anchor_tai_ns.checked_add(SECOND) != Some(tai) {
            self.invalidate(reason::TIME_JUMP);
            return false;
        }
        self.timegps_sequence = gps_seq;
        self.timtp_sequence = tp_seq;
        self.raw_qerr_ps = qerr;
        self.qerr_valid = qvalid;
        self.revise();
        true
    }
    pub fn evaluate(&self, tick: u64) -> Option<i64> {
        if !self.tai_valid
            || self.period_us == 0
            || tick < self.anchor_tick_us
            || tick - self.anchor_tick_us > FRESH_US
            || !self.supported(tick)
        {
            return None;
        }
        let ns = (tick - self.anchor_tick_us) * SECOND as u64 / self.period_us;
        self.anchor_tai_ns.checked_add(i64::try_from(ns).ok()?)
    }
    pub fn inverse(&self, tai: i64) -> Option<u64> {
        if !self.tai_valid || self.period_us == 0 || tai <= 0 {
            return None;
        }
        let delta = tai - self.anchor_tai_ns;
        if !(-1_500_000_000..=1_500_000_000).contains(&delta) {
            return None;
        }
        let magnitude = delta.unsigned_abs() * self.period_us / SECOND as u64;
        let tick = if delta < 0 {
            self.anchor_tick_us.checked_sub(magnitude)?
        } else {
            self.anchor_tick_us.checked_add(magnitude)?
        };
        self.supported(tick).then_some(tick)
    }
}
pub fn gps_tai(week: i32, tow_ms: u32, fractional_ns: i32) -> Option<i64> {
    if !(0..=14_000).contains(&week)
        || tow_ms >= 604_800_000
        || !(-999_999_999..=999_999_999).contains(&fractional_ns)
    {
        return None;
    }
    // The validated maximum is <8.784e18 ns, below i64::MAX.
    Some(
        (315_964_800i64 + week as i64 * 604_800 + 19) * SECOND
            + tow_ms as i64 * 1_000_000
            + fractional_ns as i64,
    )
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Pps {
    pub count: u32,
    pub tick_ms: u32,
    pub capture_us: u32,
    pub period_us: u32,
    pub period_ms: u32,
    pub overcapture: u32,
    pub period_reject: u32,
    pub irq_delay_us: u32,
    pub init_count: u32,
    pub seen: bool,
    pub fresh: bool,
    pub period_ok: bool,
    pub timer_ready: bool,
}
#[derive(Clone, Copy, Debug)]
pub struct PpsSnapshot {
    pub state: Pps,
    pub ts: u32,
    pub timer_now_us: u32,
    pub age_ms: u32,
    pub period_valid: bool,
}
impl Pps {
    pub const fn extend_capture(high: u32, capture: u32, now: u32) -> Option<u64> {
        if capture > now && high == 0 {
            None
        } else {
            Some((((high - (capture > now) as u32) as u64) << 32) | capture as u64)
        }
    }
    pub fn capture(&mut self, tick: u32, capture: u32, now: u32, over: bool) {
        let ms = tick.wrapping_sub(self.tick_ms);
        let us = capture.wrapping_sub(self.capture_us);
        let delay = now.wrapping_sub(capture);
        let good = self.seen
            && (900..=1100).contains(&ms)
            && (900_000..=1_100_000).contains(&us)
            && !over
            && delay <= 1500
            && self.irq_delay_us <= 1500;
        self.period_us = if self.seen { us } else { 0 };
        self.period_ms = if self.seen { ms } else { 0 };
        if self.seen && !good {
            self.period_reject = self.period_reject.wrapping_add(1);
        }
        if over {
            self.overcapture = self.overcapture.wrapping_add(1);
        }
        self.count = self.count.wrapping_add(1);
        self.tick_ms = tick;
        self.capture_us = capture;
        self.irq_delay_us = delay;
        self.period_ok = good;
        self.seen = true;
        self.fresh = delay <= 1_500_000;
    }
    pub fn snapshot(&mut self, now: u32, timer_now: u32) -> PpsSnapshot {
        let age = if self.seen {
            now.wrapping_sub(self.tick_ms)
        } else {
            u32::MAX
        };
        if age > 1500 || timer_now.wrapping_sub(self.capture_us) > 1_500_000 {
            self.fresh = false;
        }
        PpsSnapshot {
            state: *self,
            ts: now,
            timer_now_us: timer_now,
            age_ms: age,
            period_valid: self.timer_ready && self.fresh && self.period_ok,
        }
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn seed_needs_three_edges_and_central_witness() {
        let mut t = TimeRef::new(1);
        t.support(
            0,
            Some(Support {
                counter_epoch: 1,
                source_epoch: 2,
                config_epoch: 3,
                expires_tick_us: 8_000_000,
                tai_minus_utc_s: 37,
                qualified: true,
                leap_state: 0,
            }),
        );
        t.pps(1_000_000, 1, false);
        t.pps(2_000_000, 2, false);
        assert!(t.coarse_seed(
            2_500_000,
            2_500_000,
            1_700_000_000_000_000_000,
            1_000,
            1,
            2,
            3
        ));
        assert!(!t.tai_valid);
        assert!(t.pps(3_000_000, 3, false));
        assert_eq!(t.evaluate(3_000_000), Some(1_700_000_038_000_000_000));
        assert!(!t.uncertainty_known);
        t.invalidate(reason::NO_SUPPORT);
        assert_eq!(t.seed_highwater_us, 2_500_000);
    }
    #[test]
    fn raw_forward_epoch_cannot_borrow_absolute_pps_qualification() {
        let mut t = TimeRef::new(1);
        t.support(0, Some(Support {
            counter_epoch: 1, source_epoch: 2, config_epoch: 3,
            expires_tick_us: 8_000_000, tai_minus_utc_s: 37,
            qualified: true, leap_state: 0,
        }));
        t.pps(1_000_000, 1, false);
        t.pps(2_000_000, 2, false);
        assert!(t.coarse_seed(2_500_000, 2_500_000,
            1_700_000_000_000_000_000, 1000, 1, 2, 3));
        assert!(t.pps(3_000_000, 3, false));
        assert!(t.tai_valid);
        let jumped_label = t.anchor_tai_ns + 10 * SECOND;
        assert!(!t.label_next(3_100_000, jumped_label, 2, 1, 1, 37, 0, 0, false));
        assert!(!t.tai_valid);
        assert!(!t.uncertainty_known);
        assert_ne!(t.reason_flags & reason::TIME_JUMP, 0);
        assert_eq!(t.evaluate(3_100_000), None);
    }
    #[test]
    fn edge_loss_revokes_and_old_labels_do_not_refresh() {
        let mut t = TimeRef::new(1);
        t.pps(1_000_000, 1, false);
        t.pps(3_000_000, 3, false);
        assert_ne!(t.reason_flags & reason::SEQUENCE, 0);
        assert!(!t.label_next(3_100_000, 1_000_000_000, 1, 1, 1, 37, 0, 0, false));
    }
    #[test]
    fn pps_wrap_and_sticky_staleness() {
        assert_eq!(
            Pps::extend_capture(1, u32::MAX - 10, 20),
            Some((u32::MAX - 10) as u64)
        );
        assert_eq!(Pps::extend_capture(0, 100, 20), None);
        let mut p = Pps {
            timer_ready: true,
            ..Pps::default()
        };
        p.capture(1, 100, 110, false);
        p.capture(1001, 1_000_100, 1_000_110, false);
        assert!(p.snapshot(1001, 1_000_110).period_valid);
        assert!(!p.snapshot(3000, 3_000_000).period_valid);
        assert!(!p.snapshot(1001, 1_000_110).period_valid);
    }
}
#[path = "time/session.rs"]
mod session;
pub use session::{ProbeWitness, Session, SessionHeader};
#[path = "time/decoder.rs"]
mod decoder;
pub use decoder::Decoder;

#[cfg(test)]
#[path = "time/frozen.rs"]
mod frozen;
