//! Live-boot and actual physical-TC witness ledger. Queueing is not delivery.
use h743_protocol::BootNonce;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct SessionHeader {
    pub kind: u8,
    pub boot_id: [u8; 16],
    pub attempt_sequence: u32,
    pub clock_us: u64,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct ProbeWitness {
    pub host_nonce: [u8; 16],
    pub request_id: u32,
    pub counter_epoch: u32,
    pub source_epoch: u32,
    pub config_epoch: u32,
    pub m2_us: u64,
}
pub struct Session {
    boot_nonce: Option<BootNonce>,
    pub counter_epoch: u32,
    pub barrier_pending: bool,
    pub hello_completed: bool,
    base_boot_nonce: Option<BootNonce>,
    sequence: [u32; 256],
    probe_seen: bool,
    last_host_nonce: [u8; 16],
    last_probe_ms: u32,
    last_request_id: u32,
    candidate: Option<ProbeWitness>,
    delivered: Option<ProbeWitness>,
}
impl Session {
    pub fn new(boot_nonce: Option<BootNonce>) -> Self {
        Self {
            boot_nonce,
            base_boot_nonce: boot_nonce,
            counter_epoch: 1,
            barrier_pending: true,
            hello_completed: false,
            sequence: [0; 256],
            probe_seen: false,
            last_host_nonce: [0; 16],
            last_probe_ms: 0,
            last_request_id: 0,
            candidate: None,
            delivered: None,
        }
    }
    pub fn boot_id(&self) -> [u8; 16] {
        self.boot_nonce
            .map(BootNonce::into_bytes)
            .unwrap_or([0; 16])
    }
    pub fn boot_valid(&self) -> bool {
        self.boot_nonce.is_some()
    }
    pub fn rotate_counter(&mut self, epoch: u32) -> bool {
        if epoch == 0 || epoch <= self.counter_epoch {
            self.boot_nonce = None;
            self.base_boot_nonce = None;
            return false;
        }
        let Some(base) = self.base_boot_nonce else {
            return false;
        };
        let mut nonce = base.into_bytes();
        let tail = u32::from_le_bytes([nonce[12], nonce[13], nonce[14], nonce[15]]) ^ (epoch - 1);
        nonce[12..16].copy_from_slice(&tail.to_le_bytes());
        self.boot_nonce = BootNonce::new(nonce);
        self.counter_epoch = epoch;
        self.sequence = [0; 256];
        self.probe_seen = false;
        self.barrier_pending = true;
        self.hello_completed = false;
        self.candidate = None;
        self.delivered = None;
        self.boot_valid()
    }
    /// Only call for a successful TC from the current generation, after suppressing old in-flight completions.
    pub fn tx_completed(&mut self, kind: u8) {
        if kind == 1 {
            self.hello_completed = true;
        }
        if kind == 12 && self.hello_completed {
            self.barrier_pending = false;
        }
    }
    pub fn header(&mut self, kind: u8, clock_us: u64) -> SessionHeader {
        let attempt_sequence = self.sequence[kind as usize];
        self.sequence[kind as usize] = attempt_sequence.wrapping_add(1);
        SessionHeader {
            kind,
            boot_id: self.boot_id(),
            attempt_sequence,
            clock_us,
        }
    }
    pub fn reply_header(&mut self, request_id: u32) -> SessionHeader {
        let mut h = self.header(241, 0);
        h.attempt_sequence = request_id;
        h
    }
    /// Envelope/empty ProbeReq validation belongs to the codec. m2 is the recorded receive event, never service time.
    pub fn host_changed(&self, nonce: [u8; 16]) -> bool {
        self.probe_seen && self.last_host_nonce != nonce
    }
    pub fn probe(
        &mut self,
        host_nonce: [u8; 16],
        request_id: u32,
        now_ms: u32,
        m2_us: u64,
        source_epoch: u32,
        config_epoch: u32,
    ) -> Option<ProbeWitness> {
        if !self.boot_valid()
            || self.barrier_pending
            || host_nonce == [0; 16]
            || (self.probe_seen && now_ms.wrapping_sub(self.last_probe_ms) < 450)
            || (self.probe_seen
                && host_nonce == self.last_host_nonce
                && (request_id.wrapping_sub(self.last_request_id) as i32) <= 0)
        {
            return None;
        }
        self.probe_seen = true;
        self.last_probe_ms = now_ms;
        self.last_request_id = request_id;
        self.last_host_nonce = host_nonce;
        if self.delivered.is_some_and(|p| p.host_nonce != host_nonce) {
            self.delivered = None;
        }
        let witness = ProbeWitness {
            host_nonce,
            request_id,
            counter_epoch: self.counter_epoch,
            source_epoch,
            config_epoch,
            m2_us,
        };
        self.candidate = Some(witness);
        Some(witness)
    }
    pub fn probe_delivered(&mut self, request_id: u32, m2_us: u64) {
        if self.candidate.is_some_and(|p| {
            p.request_id == request_id && p.m2_us == m2_us && p.counter_epoch == self.counter_epoch
        }) {
            self.delivered = self.candidate.take();
        }
    }
    /// Consumes a matching physical-TC witness even when downstream phase checks reject the seed.
    pub fn seed_take(
        &mut self,
        envelope_boot_id: [u8; 16],
        request_id: u32,
        echo_host_nonce: [u8; 16],
        now_us: u64,
        source_epoch: u32,
        config_epoch: u32,
    ) -> Option<ProbeWitness> {
        if !self.boot_valid()
            || self.barrier_pending
            || echo_host_nonce == [0; 16]
            || envelope_boot_id != self.boot_id()
        {
            return None;
        }
        let p = self.delivered?;
        if now_us < p.m2_us
            || now_us - p.m2_us > 1_500_000
            || p.counter_epoch != self.counter_epoch
            || p.source_epoch != source_epoch
            || p.config_epoch != config_epoch
        {
            self.delivered = None;
            return None;
        }
        if request_id != p.request_id || echo_host_nonce != p.host_nonce {
            return None;
        }
        self.delivered.take()
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn queued_reply_cannot_seed_and_replay_cannot_renew() {
        let mut s = Session::new(BootNonce::new([1; 16]));
        assert!(s.probe([2; 16], 1, 0, 1, 3, 4).is_none());
        s.tx_completed(12);
        assert!(s.barrier_pending);
        s.tx_completed(1);
        s.tx_completed(12);
        assert!(s.probe([2; 16], 1, 1000, 1_000_000, 3, 4).is_some());
        assert!(s.seed_take([1; 16], 1, [2; 16], 1_100_000, 3, 4).is_none());
        s.probe_delivered(1, 1_000_000);
        assert!(s.seed_take([1; 16], 1, [2; 16], 1_100_000, 3, 4).is_some());
        assert!(s.seed_take([1; 16], 1, [2; 16], 1_100_001, 3, 4).is_none());
        assert!(s.probe([2; 16], 1, 2000, 2_000_000, 3, 4).is_none());
    }
    #[test]
    fn new_counter_retires_inflight_completion() {
        let mut s = Session::new(BootNonce::new([1; 16]));
        s.tx_completed(1);
        s.tx_completed(12);
        s.probe([2; 16], 5, 1000, 1_000_000, 3, 4);
        assert!(s.rotate_counter(2));
        s.probe_delivered(5, 1_000_000);
        s.tx_completed(1);
        s.tx_completed(12);
        assert!(s
            .seed_take(s.boot_id(), 5, [2; 16], 1_100_000, 3, 4)
            .is_none());
    }
}
