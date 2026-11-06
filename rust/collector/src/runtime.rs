//! One-owner runtime TX, periodic deadlines and physical-completion metadata.
//! All traffic, including maintenance and RTCM acknowledgements, shares the
//! link budget; queue space and airtime are separate bounded resources.
use h743_protocol::{
    envelope::{self, Header, ENCODED_CAPACITY},
    WireMessage,
};
pub const UART_BAUD: u32 = 460_800;
pub const BYTES_PER_SECOND: u32 = UART_BAUD / 10 * 70 / 100;
pub const TX_SLOTS: usize = 4;
pub const BURST_BYTES: u64 = 1024;
const URGENT_RESERVE: u64 = 128;
pub const RELAY_BYTES_PER_SECOND: u32 = 9_353;
const RELAY_BURST_BYTES: u64 = 128;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Priority {
    Telemetry,
    Relay,
    Urgent,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum Completion {
    #[default]
    Ordinary,
    Boot {
        nonce: [u8; 16],
    },
    Probe {
        host_nonce: [u8; 16],
        m2_tick_us: u64,
    },
}
#[derive(Debug)]
pub struct TxFrame {
    data: [u8; ENCODED_CAPACITY],
    len: usize,
    header: Header,
    completion: Completion,
    queued_us: u64,
    priority: Priority,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Error {
    Payload(h743_protocol::Error),
    Wire(envelope::Error),
    Full,
    Rate,
}
impl TxFrame {
    pub fn message<M: WireMessage>(
        boot_id: [u8; 16],
        attempt_sequence: u32,
        now: u64,
        message: &M,
        completion: Completion,
    ) -> Result<Self, Error> {
        let mut payload = [0u8; 734];
        let n = message.encode(&mut payload).map_err(Error::Payload)?;
        let header = Header {
            kind: M::KIND,
            boot_id,
            attempt_sequence,
            clock_us: now,
        };
        let mut frame = Self {
            data: [0; ENCODED_CAPACITY],
            len: 0,
            header,
            completion,
            queued_us: now,
            priority: Priority::Telemetry,
        };
        frame.len =
            envelope::encode(header, &payload[..n], &mut frame.data).map_err(Error::Wire)?;
        Ok(frame)
    }
    pub fn bytes(&self) -> &[u8] {
        &self.data[..self.len]
    }
    pub fn header(&self) -> Header {
        self.header
    }
    pub(crate) fn completion(&self) -> Completion {
        self.completion
    }
    fn prepare_at_head(&mut self, now: u64) -> Result<bool, Error> {
        if let Completion::Probe {
            host_nonce,
            m2_tick_us,
        } = self.completion
        {
            let Some(delta) = now
                .checked_sub(m2_tick_us)
                .filter(|delta| *delta <= 200_000)
            else {
                return Ok(false);
            };
            let reply = h743_protocol::ProbeReply {
                echo_nonce: host_nonce,
                m2_tick_us,
                m3_delta_us: delta as u32,
            };
            let actual = Self::message(
                self.header.boot_id,
                self.header.attempt_sequence,
                now,
                &reply,
                self.completion,
            )?;
            self.data = actual.data;
            self.len = actual.len;
        }
        Ok(true)
    }
}
/// The queue remains the sole owner until physical TC or an explicit abort.
/// Only its service callback can borrow this transfer; neither it nor the frame
/// is cloneable or constructible by the hardware adapter.
pub struct ActiveTx {
    frame: TxFrame,
    cursor: usize,
    started_us: u64,
}
impl ActiveTx {
    pub fn bytes(&self) -> &[u8] {
        self.frame.bytes()
    }
    pub fn header(&self) -> Header {
        self.frame.header()
    }
    /// One bounded FIFO opportunity; no wait, retry loop, or independent cursor.
    pub fn pump(&mut self, mut write: impl FnMut(u8) -> bool) {
        for _ in 0..64 {
            let Some(&byte) = self.frame.bytes().get(self.cursor) else {
                break;
            };
            if !write(byte) {
                break;
            }
            self.cursor += 1;
        }
    }
    pub fn all_submitted(&self) -> bool {
        self.cursor == self.frame.len
    }
    /// Only a completely submitted frame can turn a hardware TC event into
    /// a successful completion; callers cannot construct that receipt directly.
    pub fn completion(&self, physical_tc: bool, at_us: u64) -> Option<TxOutcome> {
        (self.all_submitted() && physical_tc).then_some(TxOutcome {
            success: true,
            at_us,
        })
    }
    pub fn timed_out(&self, now: u64) -> bool {
        now >= self.started_us + 200_000
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TxOutcome {
    success: bool,
    at_us: u64,
}
impl TxOutcome {
    pub fn aborted(at_us: u64) -> Self {
        Self {
            success: false,
            at_us,
        }
    }
    pub(crate) fn success(self) -> bool {
        self.success
    }
    pub(crate) fn at_us(self) -> u64 {
        self.at_us
    }
}
pub(crate) struct CompletedTx {
    pub frame: TxFrame,
    pub outcome: TxOutcome,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct TxStats {
    pub accepted: u32,
    pub completed: u32,
    pub errors: u32,
    pub full: u32,
    pub rate: u32,
    pub expired: u32,
    pub max_start_age_us: u32,
}
pub struct TxQueue {
    slots: [Option<TxFrame>; TX_SLOTS],
    used: usize,
    active: Option<ActiveTx>,
    credit: u64,
    relay_credit: u64,
    last_credit_us: u64,
    pub stats: TxStats,
}
impl TxQueue {
    pub fn new(now: u64) -> Self {
        Self {
            slots: core::array::from_fn(|_| None),
            used: 0,
            active: None,
            credit: BURST_BYTES * 1_000_000,
            relay_credit: RELAY_BURST_BYTES * 1_000_000,
            last_credit_us: now,
            stats: TxStats::default(),
        }
    }
    fn refill(&mut self, now: u64) {
        let elapsed = now.saturating_sub(self.last_credit_us);
        self.credit = self
            .credit
            .saturating_add(elapsed.saturating_mul(BYTES_PER_SECOND as u64))
            .min(BURST_BYTES * 1_000_000);
        self.relay_credit = self
            .relay_credit
            .saturating_add(elapsed.saturating_mul(RELAY_BYTES_PER_SECOND as u64))
            .min(RELAY_BURST_BYTES * 1_000_000);
        self.last_credit_us = now
    }
    pub fn enqueue(
        &mut self,
        mut frame: TxFrame,
        priority: Priority,
        now: u64,
    ) -> Result<(), Error> {
        self.refill(now);
        let occupancy = self.used + usize::from(self.active.is_some());
        let limit = if priority == Priority::Urgent {
            TX_SLOTS
        } else {
            TX_SLOTS - 1
        };
        if occupancy >= limit
            || (priority == Priority::Relay
                && self.slots[..self.used]
                    .iter()
                    .flatten()
                    .any(|slot| slot.priority == Priority::Relay))
        {
            self.stats.full = self.stats.full.wrapping_add(1);
            return Err(Error::Full);
        }
        let cost = frame.len as u64 * 1_000_000;
        let reserve = if priority == Priority::Telemetry {
            URGENT_RESERVE * 1_000_000
        } else {
            0
        };
        if self.credit < cost + reserve || (priority == Priority::Relay && self.relay_credit < cost)
        {
            self.stats.rate = self.stats.rate.wrapping_add(1);
            return Err(Error::Rate);
        }
        self.credit -= cost;
        if priority == Priority::Relay {
            self.relay_credit -= cost
        }
        frame.queued_us = now;
        frame.priority = priority;
        let index = match priority {
            Priority::Urgent => 0,
            Priority::Telemetry => self.slots[..self.used]
                .iter()
                .position(|slot| slot.as_ref().is_some_and(|s| s.priority == Priority::Relay))
                .unwrap_or(self.used),
            Priority::Relay => self.used,
        };
        for i in (index..self.used).rev() {
            self.slots[i + 1] = self.slots[i].take()
        }
        self.slots[index] = Some(frame);
        self.used += 1;
        self.stats.accepted = self.stats.accepted.wrapping_add(1);
        Ok(())
    }
    fn pop(&mut self) -> TxFrame {
        let frame = self.slots[0].take().expect("used slots are occupied");
        self.used -= 1;
        for i in 0..self.used {
            self.slots[i] = self.slots[i + 1].take()
        }
        frame
    }
    pub(crate) fn service(
        &mut self,
        now: u64,
        service: impl FnOnce(&mut ActiveTx) -> Option<TxOutcome>,
    ) -> Result<Option<CompletedTx>, Error> {
        if self.active.is_none() {
            while self.used > 0 {
                let mut frame = self.pop();
                let Some(age) = now
                    .checked_sub(frame.queued_us)
                    .filter(|age| *age <= 150_000)
                else {
                    self.stats.expired = self.stats.expired.wrapping_add(1);
                    continue;
                };
                if !frame.prepare_at_head(now)? {
                    self.stats.expired = self.stats.expired.wrapping_add(1);
                    continue;
                }
                self.stats.max_start_age_us = self.stats.max_start_age_us.max(age as u32);
                self.active = Some(ActiveTx {
                    frame,
                    cursor: 0,
                    started_us: now,
                });
                break;
            }
        }
        let Some(active) = self.active.as_mut() else {
            return Ok(None);
        };
        let Some(outcome) = service(active) else {
            return Ok(None);
        };
        let active = self
            .active
            .take()
            .expect("service borrowed the active transfer");
        if outcome.success() {
            self.stats.completed = self.stats.completed.wrapping_add(1)
        } else {
            self.stats.errors = self.stats.errors.wrapping_add(1)
        }
        Ok(Some(CompletedTx {
            frame: active.frame,
            outcome,
        }))
    }
    pub fn pending(&self) -> usize {
        self.used
    }
    pub fn clear_pending(&mut self) {
        for slot in &mut self.slots {
            *slot = None
        }
        self.used = 0
    }
}
#[derive(Clone, Copy, Debug)]
pub struct Periodic {
    next: u64,
    period: u64,
    pub skipped: u32,
}
impl Periodic {
    pub const fn new(first: u64, period: u64) -> Self {
        assert!(period != 0);
        Self {
            next: first,
            period,
            skipped: 0,
        }
    }
    pub fn due(&mut self, now: u64) -> bool {
        if now < self.next {
            return false;
        }
        let intervals = (now - self.next) / self.period;
        self.skipped = self
            .skipped
            .wrapping_add(intervals.min(u32::MAX as u64) as u32);
        self.next = self
            .next
            .saturating_add((intervals + 1).saturating_mul(self.period));
        true
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    use h743_protocol::{BootEnterAck, RawImu};
    fn imu(t: u64) -> TxFrame {
        TxFrame::message(
            [1; 16],
            1,
            t,
            &RawImu {
                source_id: 20,
                ..RawImu::default()
            },
            Completion::Ordinary,
        )
        .unwrap()
    }
    fn boot(t: u64) -> TxFrame {
        TxFrame::message(
            [1; 16],
            42,
            t,
            &BootEnterAck {
                request_nonce: [7; 16],
                status: 0,
            },
            Completion::Boot { nonce: [7; 16] },
        )
        .unwrap()
    }
    fn finish(queue: &mut TxQueue, now: u64) -> CompletedTx {
        queue
            .service(now, |active| {
                while !active.all_submitted() {
                    active.pump(|_| true);
                }
                active.completion(true, now)
            })
            .unwrap()
            .unwrap()
    }
    #[test]
    fn maintenance_space_and_order_and_physical_completion() {
        let mut q = TxQueue::new(0);
        for _ in 0..3 {
            q.enqueue(imu(0), Priority::Telemetry, 0).unwrap()
        }
        assert_eq!(q.enqueue(imu(0), Priority::Telemetry, 0), Err(Error::Full));
        q.enqueue(boot(0), Priority::Urgent, 0).unwrap();
        let b = q
            .service(0, |active| {
                assert_eq!(active.header().kind, 250);
                None
            })
            .unwrap();
        assert!(b.is_none());
        let b = finish(&mut q, 0).frame;
        assert_eq!(b.header.kind, 250);
        assert_eq!(b.header.attempt_sequence, 42);
        assert_eq!(finish(&mut q, 0).frame.header.kind, 17);
    }
    #[test]
    fn every_traffic_class_shares_rate_cap() {
        let mut q = TxQueue::new(0);
        let mut bytes = 0;
        loop {
            let frame = boot(0);
            let len = frame.len;
            if q.enqueue(frame, Priority::Urgent, 0).is_err() {
                break;
            }
            bytes += len;
            finish(&mut q, 0);
        }
        assert!(bytes <= BURST_BYTES as usize);
        assert!(q.stats.rate > 0);
        assert!(q
            .enqueue(boot(1_000_000), Priority::Urgent, 1_000_000)
            .is_ok());
    }
    #[test]
    fn relay_backpressure_cannot_fill_telemetry_or_boot_reservation() {
        let mut queue = TxQueue::new(0);
        queue.enqueue(boot(0), Priority::Relay, 0).unwrap();
        assert_eq!(queue.enqueue(boot(0), Priority::Relay, 0), Err(Error::Full));
        queue.enqueue(imu(0), Priority::Telemetry, 0).unwrap();
        queue.enqueue(imu(0), Priority::Telemetry, 0).unwrap();
        queue.enqueue(boot(0), Priority::Urgent, 0).unwrap();
        assert_eq!(finish(&mut queue, 0).frame.priority, Priority::Urgent);
        assert_eq!(finish(&mut queue, 0).frame.priority, Priority::Telemetry);
        assert_eq!(finish(&mut queue, 0).frame.priority, Priority::Telemetry);
        assert_eq!(finish(&mut queue, 0).frame.priority, Priority::Relay);
    }
    #[test]
    fn relay_airtime_uses_only_slack_and_remains_in_shared_total_budget() {
        let mut queue = TxQueue::new(0);
        let mut bytes = 0u64;
        for now in (0..1_000_000).step_by(100) {
            let frame = boot(now);
            let len = frame.len as u64;
            if queue.enqueue(frame, Priority::Relay, now).is_ok() {
                bytes += len;
                finish(&mut queue, now);
            }
        }
        assert!(bytes <= RELAY_BYTES_PER_SECOND as u64 + RELAY_BURST_BYTES);
        assert!(bytes > RELAY_BYTES_PER_SECOND as u64 - 64);
        assert!(bytes <= BYTES_PER_SECOND as u64 + BURST_BYTES);
        assert!(queue.stats.rate > 0);
    }
    #[test]
    fn skip_missed_periods_without_catchup() {
        let mut d = Periodic::new(1000, 10000);
        assert!(!d.due(999));
        assert!(d.due(31000));
        assert_eq!(d.skipped, 3);
        assert!(!d.due(31000));
        assert!(d.due(41000));
    }
}
