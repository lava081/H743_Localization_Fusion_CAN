//! Runtime Boot-return transaction and RTC backup marker ABI.
pub const ENTER_KIND: u8 = 249;
pub const ACK_KIND: u8 = 250;
pub const TTL_MS: u32 = 500;
pub const MARKER_MAGIC: u32 = 0x37424c52;
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootAck {
    pub transaction_id: u32,
    pub boot_id: [u8; 16],
    pub nonce: [u8; 16],
}
#[derive(Clone, Copy)]
struct Pending {
    ack: BootAck,
    began: u32,
    queued: bool,
}
pub struct BootEnter {
    boot_id: [u8; 16],
    pending: Option<Pending>,
    history: [[u8; 16]; 16],
    used: usize,
    next: usize,
    reset_ready: bool,
}
impl BootEnter {
    pub const fn new(boot_id: [u8; 16]) -> Self {
        Self {
            boot_id,
            pending: None,
            history: [[0; 16]; 16],
            used: 0,
            next: 0,
            reset_ready: false,
        }
    }
    pub fn accept(
        &mut self,
        transaction_id: u32,
        boot_id: [u8; 16],
        nonce: [u8; 16],
        now: u32,
    ) -> bool {
        if transaction_id == 0
            || boot_id != self.boot_id
            || self.boot_id == [0; 16]
            || nonce == [0; 16]
            || self.pending.is_some()
            || self.history[..self.used].contains(&nonce)
        {
            return false;
        }
        self.history[self.next] = nonce;
        self.next = (self.next + 1) % 16;
        self.used = self.used.saturating_add(1).min(16);
        self.pending = Some(Pending {
            ack: BootAck {
                transaction_id,
                boot_id,
                nonce,
            },
            began: now,
            queued: false,
        });
        self.reset_ready = false;
        true
    }
    fn expire(&mut self, now: u32) -> bool {
        if let Some(p) = self.pending {
            if now.wrapping_sub(p.began) >= TTL_MS {
                self.pending = None;
                return true;
            }
        }
        false
    }
    pub fn pending_ack(&mut self, now: u32) -> Option<BootAck> {
        if self.expire(now) {
            return None;
        }
        self.pending.filter(|p| !p.queued).map(|p| p.ack)
    }
    pub fn mark_queued(&mut self) {
        if let Some(p) = &mut self.pending {
            p.queued = true
        }
    }
    /// Call only for a decoded ACK whose complete frame reached physical UART TC.
    pub fn completed(&mut self, ack: BootAck, now: u32, success: bool) {
        if self.expire(now) {
            return;
        }
        if let Some(p) = self.pending {
            if p.queued && p.ack == ack {
                self.pending = None;
                self.reset_ready = success
            }
        }
    }
    pub fn take_reset(&mut self) -> bool {
        core::mem::take(&mut self.reset_ready)
    }
}
pub fn marker() -> [u32; 8] {
    let mut m = [MARKER_MAGIC, !MARKER_MAGIC, 1, 0, 0, 0, 0, 0];
    m[7] = marker_checksum(&m);
    m
}
pub fn marker_checksum(words: &[u32; 8]) -> u32 {
    words[..7]
        .iter()
        .fold(0x8cf14d29u32, |s, w| s.rotate_left(5) ^ w)
}
pub fn marker_valid(words: &[u32; 8], software_reset: bool, power_or_brownout: bool) -> bool {
    software_reset && !power_or_brownout && *words == marker()
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn marker_torn_and_reset_cause() {
        let m = marker();
        assert!(marker_valid(&m, true, false));
        for i in 0..8 {
            let mut t = m;
            t[i] ^= 1;
            assert!(!marker_valid(&t, true, false))
        }
        assert!(!marker_valid(&m, true, true));
        assert!(!marker_valid(&m, false, false))
    }
    #[test]
    fn ack_deadline_replay_and_tc() {
        let mut e = BootEnter::new([3; 16]);
        assert!(e.accept(7, [3; 16], [8; 16], 0));
        assert!(!e.accept(7, [3; 16], [8; 16], 1));
        let a = e.pending_ack(1).unwrap();
        e.mark_queued();
        assert!(e.pending_ack(2).is_none());
        e.completed(a, 499, true);
        assert!(e.take_reset());
        assert!(!e.take_reset());
        assert!(!e.accept(8, [3; 16], [8; 16], 501));
        assert!(e.accept(8, [3; 16], [9; 16], 501));
        let a = e.pending_ack(502).unwrap();
        e.mark_queued();
        e.completed(a, 1001, true);
        assert!(!e.take_reset())
    }
    #[test]
    fn history_ring_has_no_lifetime_quota() {
        let mut e = BootEnter::new([3; 16]);
        for i in 1..=32 {
            assert!(e.accept(i, [3; 16], [i as u8; 16], i * 1000));
            assert!(e.pending_ack(i * 1000 + 500).is_none())
        }
        assert!(e.accept(33, [3; 16], [1; 16], 33000));
    }
}
