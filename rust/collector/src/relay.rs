//! Bounded, bit-preserving host RTCM relay to GPIO-bound receiver A.
//! UID is diagnostic only. Physical UART buffers stay owned through late TC.
use crate::config::{age, checksum, mon_comms, u32le};
use crate::gnss::Receiver as Source;
const SOURCES: [Source; 2] = [Source::A, Source::B];
use core::fmt::{self, Write};
pub const FRAME_BYTES: usize = 1029;
pub const FRAGMENT_BYTES: usize = 64;
const SESSION_IDLE: u64 = 3_000_000;
const PROOF_TTL: u64 = 6_000_000;
const RESPONSE: u64 = 500_000;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum RelayState {
    #[default]
    Idle = 0,
    Assembling = 1,
    Queued = 2,
    Sending = 3,
    Complete = 4,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum Reason {
    #[default]
    Ok = 0,
    NotReady = 1,
    Busy = 2,
    Session = 3,
    Epoch = 4,
    Length = 5,
    Order = 6,
    Expired = 7,
    Crc = 8,
    TxError = 9,
    Clock = 10,
    Identity = 11,
    Duplicate = 12,
    TxStalled = 13,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum TxOwner {
    #[default]
    None = 0,
    Config = 1,
    Discovery = 2,
    Rtcm = 3,
}
#[derive(Clone, Copy, Debug)]
pub struct TxAction {
    pub source: Source,
    pub owner: TxOwner,
    pub bytes: [u8; FRAME_BYTES],
    pub len: usize,
}
impl TxAction {
    pub fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}
#[derive(Clone, Copy, Debug, Default)]
pub struct RelayStatus {
    pub target_ready: bool,
    pub target_source: u8,
    pub receiver_uart: u8,
    pub uid: [u8; 5],
    pub state: RelayState,
    pub reason: Reason,
    pub credit_bytes: u8,
    pub target_epoch: u32,
    pub source_epoch: u32,
    pub configuration_sequence: u32,
    pub frame_id: u32,
    pub next_offset: u16,
    pub total_length: u16,
    pub completed_frame_id: u32,
    pub frame_target_epoch: u32,
    pub frame_source_epoch: u32,
    pub frame_source: u8,
    pub frame_nonce: [u8; 16],
    pub fragments: u32,
    pub duplicates: u32,
    pub rejected: u32,
    pub crc_errors: u32,
    pub expired: u32,
    pub tx_started: u32,
    pub tx_completed: u32,
    pub tx_failed: u32,
    pub session_rejected: u32,
    pub epoch_rejected: u32,
    pub discovery_queries: u32,
    pub discovery_rejected: u32,
    pub session_expired: u32,
}
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
enum DiscoveryStage {
    #[default]
    Unique = 0,
    Mon = 1,
    Config = 2,
}
#[derive(Clone, Debug)]
pub struct Receiver {
    pub seen: bool,
    pub proof_valid: bool,
    stage: DiscoveryStage,
    pub awaiting: bool,
    pub receiver_uart: u8,
    pub uid: [u8; 5],
    pub rtcm_input: bool,
    pub ubx_input: bool,
    pub ubx_output: bool,
    pub moving_output: bool,
    pub moving_rate: u8,
    pub source_epoch: u32,
    pub baud: u32,
    pub proof_sequence: u32,
    pub rejected: u32,
    pub timeouts: u32,
    pub last_timeout_stage: u8,
    pub last_timeout_us: u64,
    pub query_us: u64,
    pub next_query_us: u64,
    pub verified_us: u64,
    pub raw_cfg: [u8; 48],
    pub raw_cfg_length: usize,
    pub audit_values: [[u32; 6]; 8],
    pub audit_received_us: [u64; 8],
    pub audit_next_us: u64,
    pub audit_query_us: u64,
    pub audit_rejected: u32,
    pub audit_timeouts: u32,
    pub audit_group: usize,
    pub audit_valid: u8,
    pub audit_awaiting: bool,
    pub audit_status: [u8; 8],
    pub pvt_itow: u32,
    pub pvt_received_us: u64,
    pub pvt_seen: bool,
    pub pvt_valid: bool,
    pub gga_length: usize,
    pub gga: [u8; 128],
}
impl Default for Receiver {
    fn default() -> Self {
        Self {
            seen: false,
            proof_valid: false,
            stage: DiscoveryStage::Unique,
            awaiting: false,
            receiver_uart: 0,
            uid: [0; 5],
            rtcm_input: false,
            ubx_input: false,
            ubx_output: false,
            moving_output: false,
            moving_rate: 0,
            source_epoch: 0,
            baud: 0,
            proof_sequence: 0,
            rejected: 0,
            timeouts: 0,
            last_timeout_stage: 0,
            last_timeout_us: 0,
            query_us: 0,
            next_query_us: 0,
            verified_us: 0,
            raw_cfg: [0; 48],
            raw_cfg_length: 0,
            audit_values: [[0; 6]; 8],
            audit_received_us: [0; 8],
            audit_next_us: 0,
            audit_query_us: 0,
            audit_rejected: 0,
            audit_timeouts: 0,
            audit_group: 0,
            audit_valid: 0,
            audit_awaiting: false,
            audit_status: [0; 8],
            pvt_itow: 0,
            pvt_received_us: 0,
            pvt_seen: false,
            pvt_valid: false,
            gga_length: 0,
            gga: [0; 128],
        }
    }
}
pub struct Relay {
    pub receiver: [Receiver; 2],
    pub status: RelayStatus,
    pub tx_owner: TxOwner,
    tx_source: Source,
    pub stalled: bool,
    pub open: bool,
    host_nonce: [u8; 16],
    retired_nonce: [u8; 16],
    retired_target_epoch: u32,
    frame: [u8; FRAME_BYTES],
    used: usize,
    total: usize,
    last_offset: usize,
    last_length: usize,
    last_frame_id: u32,
    crc: u32,
    last_heartbeat_id: u32,
    session_target_epoch: u32,
    have_frame_id: bool,
    deadline_us: u64,
    last_service_us: u64,
    tx_started_us: u64,
    session_progress_us: u64,
    tx_result: Option<bool>,
    discovery_source: usize,
    epoch_exhausted: bool,
    tx_audit: bool,
    audit_source: usize,
}
fn inc(n: &mut u32) {
    *n = n.saturating_add(1)
}
impl Relay {
    pub fn new(now: u64) -> Self {
        Self {
            receiver: core::array::from_fn(|_| Receiver::default()),
            status: RelayStatus {
                target_epoch: 1,
                target_source: u8::MAX,
                reason: Reason::NotReady,
                ..RelayStatus::default()
            },
            tx_owner: TxOwner::None,
            tx_source: Source::A,
            stalled: false,
            open: false,
            host_nonce: [0; 16],
            retired_nonce: [0; 16],
            retired_target_epoch: 0,
            frame: [0; FRAME_BYTES],
            used: 0,
            total: 0,
            last_offset: 0,
            last_length: 0,
            last_frame_id: 0,
            crc: 0,
            last_heartbeat_id: 0,
            session_target_epoch: 0,
            have_frame_id: false,
            deadline_us: 0,
            last_service_us: now,
            tx_started_us: 0,
            session_progress_us: 0,
            tx_result: None,
            discovery_source: 0,
            epoch_exhausted: false,
            tx_audit: false,
            audit_source: 0,
        }
    }
    fn clear_slot(&mut self) {
        self.used = 0;
        self.total = 0;
        self.last_offset = 0;
        self.last_length = 0;
        self.status.state = RelayState::Idle;
        self.status.next_offset = 0;
        self.status.total_length = 0;
    }
    fn bump_epoch(&mut self) -> bool {
        if self.status.target_epoch == u32::MAX {
            self.epoch_exhausted = true;
            self.status.target_ready = false;
            self.status.reason = Reason::Epoch;
            false
        } else {
            self.status.target_epoch += 1;
            true
        }
    }
    pub fn close(&mut self) {
        let was = self.open;
        if was {
            self.retired_nonce = self.host_nonce;
            self.retired_target_epoch = self.session_target_epoch;
        }
        self.open = false;
        self.status.credit_bytes = 0;
        if was {
            self.bump_epoch();
        }
        if self.status.state != RelayState::Sending {
            self.clear_slot();
        }
    }
    fn expire_session(&mut self, now: u64) {
        if self.open && !age(now, self.session_progress_us, SESSION_IDLE - 1) {
            self.close();
            inc(&mut self.status.session_expired);
            self.status.reason = Reason::Expired;
        }
    }
    fn refresh(&mut self, now: u64) {
        let a = &self.receiver[0];
        // External RTCM has exactly one physical destination: A. B's rover
        // discovery remains diagnostic and cannot revoke this independent route.
        let ready = !self.epoch_exhausted
            && a.proof_valid
            && age(now, a.verified_us, PROOF_TTL)
            && a.rtcm_input
            && a.ubx_input
            && a.ubx_output
            && a.baud == 115200
            && a.moving_output
            && a.moving_rate > 0;
        if self.status.target_ready
            && (!ready
                || self.status.target_source != 0
                || self.status.source_epoch != a.source_epoch
                || self.status.receiver_uart != a.receiver_uart)
        {
            self.status.target_ready = false;
            self.bump_epoch();
            self.close();
            self.status.reason = Reason::NotReady;
        }
        if ready && !self.status.target_ready && !self.epoch_exhausted {
            if !self.bump_epoch() {
                self.close();
                return;
            }
            self.status.target_ready = true;
            self.status.target_source = 0;
            self.status.receiver_uart = self.receiver[0].receiver_uart;
            self.status.source_epoch = self.receiver[0].source_epoch;
            self.status.uid = self.receiver[0].uid;
            self.close();
        }
        if ready {
            self.status.uid = self.receiver[0].uid;
            self.status.configuration_sequence = self.receiver[0].proof_sequence;
        }
    }
    fn expire_slot(&mut self, now: u64) {
        if matches!(
            self.status.state,
            RelayState::Assembling | RelayState::Queued
        ) && now >= self.deadline_us
        {
            self.clear_slot();
            inc(&mut self.status.expired);
            self.status.reason = Reason::Expired;
        }
    }
    pub fn session_nonce(&self) -> [u8; 16] {
        self.host_nonce
    }
    pub fn close_session(&mut self, nonce: [u8; 16]) -> Option<u32> {
        if self.host_nonce == [0; 16] {
            return None;
        }
        if nonce == self.host_nonce {
            let epoch = self.session_target_epoch;
            self.close();
            Some(epoch)
        } else if self.retired_nonce != [0; 16] && nonce == self.retired_nonce {
            Some(self.retired_target_epoch)
        } else {
            None
        }
    }
    pub fn config_can_service(&self) -> bool {
        matches!(self.tx_owner, TxOwner::None | TxOwner::Config)
            && self
                .receiver
                .iter()
                .all(|s| !s.awaiting && !s.audit_awaiting)
    }
    /// Claim the physical route before submitting ConfigTx to HAL. No hidden copy/lifetime.
    pub fn begin_config(&mut self, source: Source, now: u64) -> bool {
        if !self.config_can_service() || self.tx_owner != TxOwner::None {
            return false;
        }
        self.tx_owner = TxOwner::Config;
        self.tx_source = source;
        self.tx_result = None;
        self.tx_started_us = now;
        true
    }
    pub fn tx_complete(&mut self, source: Source, ok: bool) -> TxOwner {
        if source != self.tx_source || self.tx_owner == TxOwner::None {
            return TxOwner::None;
        }
        let owner = self.tx_owner;
        if owner == TxOwner::Config {
            self.tx_owner = TxOwner::None;
        } else if self.tx_result.is_none() || !ok {
            self.tx_result = Some(ok);
        }
        owner
    }
    /// Submission rejection is a completed TX failure; HAL never took ownership.
    pub fn tx_rejected(&mut self) {
        match self.tx_owner {
            TxOwner::Rtcm => self.status.tx_started = self.status.tx_started.saturating_sub(1),
            TxOwner::Discovery if !self.tx_audit => {
                self.status.discovery_queries = self.status.discovery_queries.saturating_sub(1)
            }
            _ => {}
        }
        self.tx_complete(self.tx_source, false);
    }
    fn discovery_fail(&mut self, source: Source, now: u64) {
        let s = &mut self.receiver[source.index()];
        s.awaiting = false;
        s.proof_valid = false;
        s.stage = DiscoveryStage::Unique;
        s.next_query_us = now.saturating_add(3_000_000);
        inc(&mut s.rejected);
        inc(&mut self.status.discovery_rejected);
        self.refresh(now);
    }
    fn audit_finish(&mut self, source: Source, now: u64) {
        let s = &mut self.receiver[source.index()];
        s.audit_awaiting = false;
        s.audit_group = (s.audit_group + 1) % 8;
        s.audit_next_us = now.saturating_add(if s.audit_group != 0 {
            500_000
        } else {
            5_000_000
        });
    }
    // Keep the independently versioned evidence dimensions explicit at this state-machine boundary.
    #[allow(clippy::too_many_arguments)]
    pub fn observe(
        &mut self,
        source: Source,
        class: u8,
        id: u8,
        p: &[u8],
        now: u64,
        time_valid: bool,
        epoch: u32,
    ) {
        self.expire_session(now);
        let s = &mut self.receiver[source.index()];
        if !s.seen || s.source_epoch != epoch || (class == 0xff && id == 0xff) {
            let seq = s.proof_sequence;
            *s = Receiver {
                seen: true,
                source_epoch: epoch,
                proof_sequence: seq,
                next_query_us: now.saturating_add(2_000_000),
                ..Receiver::default()
            };
            self.refresh(now);
        }
        if !time_valid {
            return;
        }
        let s = &mut self.receiver[source.index()];
        if class == 1 && id == 7 {
            pvt(s, p, now);
            return;
        }
        if s.audit_awaiting && class == 6 && id == 0x8b {
            if age(now, s.audit_query_us, RESPONSE) {
                if let Some(values) = audit_response(s.audit_group, p) {
                    s.audit_values[s.audit_group] = values;
                    s.audit_status[s.audit_group] = 2;
                    s.audit_valid |= 1 << s.audit_group;
                    s.audit_received_us[s.audit_group] = now;
                } else {
                    s.audit_status[s.audit_group] = 3;
                    inc(&mut s.audit_rejected);
                }
            } else {
                s.audit_status[s.audit_group] = 3;
                inc(&mut s.audit_rejected);
            }
            self.audit_finish(source, now);
            return;
        }
        if !s.awaiting {
            return;
        }
        let expected = match s.stage {
            DiscoveryStage::Unique => class == 0x27 && id == 3,
            DiscoveryStage::Mon => class == 0x0a && id == 0x36,
            DiscoveryStage::Config => class == 6 && id == 0x8b,
        };
        if !expected {
            return;
        }
        if s.stage != DiscoveryStage::Unique && !age(now, s.query_us, RESPONSE) {
            self.discovery_fail(source, now);
            return;
        }
        match s.stage {
            DiscoveryStage::Unique => {
                if age(now, s.query_us, RESPONSE) && p.len() == 9 && p[..4] == [1, 0, 0, 0] {
                    s.uid.copy_from_slice(&p[4..9]);
                } else {
                    s.uid = [0; 5];
                }
                s.stage = DiscoveryStage::Mon;
            }
            DiscoveryStage::Mon => {
                let Some((output, errors, uart1)) = mon_comms(p) else {
                    self.discovery_fail(source, now);
                    return;
                };
                if errors != 0 || !matches!(output, 0 | 2) || !uart1 {
                    self.discovery_fail(source, now);
                    return;
                }
                if s.proof_valid && s.receiver_uart != 1 {
                    s.proof_valid = false;
                }
                s.receiver_uart = 1;
                s.stage = DiscoveryStage::Config;
            }
            DiscoveryStage::Config => {
                if p.len() > 48 || !cfg_read(s, p) {
                    if (0..8).any(|g| audit_response(g, p).is_some()) {
                        return;
                    }
                    self.discovery_fail(source, now);
                    return;
                }
                s.raw_cfg[..p.len()].copy_from_slice(p);
                s.raw_cfg_length = p.len();
                if s.proof_sequence == u32::MAX {
                    self.discovery_fail(source, now);
                    return;
                }
                if !s.proof_valid {
                    s.audit_next_us = now.saturating_add(500_000);
                }
                s.proof_valid = true;
                s.verified_us = now;
                s.proof_sequence += 1;
                s.stage = DiscoveryStage::Unique;
                s.next_query_us = now.saturating_add(3_000_000);
                s.awaiting = false;
                self.refresh(now);
                return;
            }
        }
        s.awaiting = false;
        s.next_query_us = now;
        self.refresh(now);
    }
    /// At most one action per call. UBX response waits do not own the UART TX path.
    pub fn service(&mut self, now: u64, config_busy: bool) -> Option<TxAction> {
        if now < self.last_service_us {
            self.close();
            self.status.reason = Reason::Clock;
            for s in &mut self.receiver {
                s.proof_valid = false;
            }
            self.refresh(now);
            return None;
        }
        self.last_service_us = now;
        self.expire_session(now);
        if let Some(ok) = self.tx_result.take() {
            let owner = self.tx_owner;
            let source = self.tx_source;
            self.tx_owner = TxOwner::None;
            if owner == TxOwner::Rtcm {
                if ok && !self.stalled {
                    inc(&mut self.status.tx_completed);
                    self.status.completed_frame_id = self.status.frame_id;
                    self.status.reason = Reason::Ok;
                    self.status.state = RelayState::Complete;
                    if self.open
                        && self.status.frame_target_epoch == self.status.target_epoch
                        && self.status.frame_source_epoch == self.status.source_epoch
                        && self.status.frame_nonce == self.host_nonce
                    {
                        self.session_progress_us = now;
                    }
                } else {
                    if !self.stalled {
                        inc(&mut self.status.tx_failed);
                    }
                    self.close();
                    self.status.reason = Reason::TxError;
                    self.clear_slot();
                }
            } else if owner == TxOwner::Discovery && (!ok || self.stalled) {
                if self.tx_audit {
                    let s = &mut self.receiver[source.index()];
                    if s.audit_awaiting && s.audit_query_us == self.tx_started_us {
                        s.audit_status[s.audit_group] = 5;
                        inc(&mut s.audit_rejected);
                        self.audit_finish(source, now);
                    }
                } else {
                    self.discovery_fail(source, now);
                }
            }
            self.tx_audit = false;
            self.stalled = false;
        }
        let limit = if self.tx_owner == TxOwner::Rtcm {
            110_000
        } else {
            30_000
        };
        if matches!(self.tx_owner, TxOwner::Rtcm | TxOwner::Discovery)
            && !self.stalled
            && !age(now, self.tx_started_us, limit)
        {
            self.stalled = true;
            inc(&mut self.status.tx_failed);
            if !self.tx_audit {
                self.close();
                self.status.reason = Reason::TxStalled;
                if self.tx_owner == TxOwner::Discovery {
                    self.receiver[self.tx_source.index()].proof_valid = false;
                }
            }
        }
        for source in SOURCES {
            let i = source.index();
            let s = &mut self.receiver[i];
            if s.audit_awaiting && !age(now, s.audit_query_us, RESPONSE) {
                s.audit_status[s.audit_group] = 4;
                inc(&mut s.audit_timeouts);
                self.audit_finish(source, now);
            }
            let s = &mut self.receiver[i];
            if s.awaiting && !age(now, s.query_us, RESPONSE) {
                inc(&mut s.timeouts);
                inc(&mut s.rejected);
                inc(&mut self.status.discovery_rejected);
                s.last_timeout_stage = s.stage as u8;
                s.last_timeout_us = now;
                if s.stage == DiscoveryStage::Unique {
                    s.uid = [0; 5];
                    s.stage = DiscoveryStage::Mon;
                } else {
                    s.stage = DiscoveryStage::Unique;
                }
                s.awaiting = false;
                s.next_query_us = now.saturating_add(250_000);
            }
        }
        self.refresh(now);
        self.expire_slot(now);
        if config_busy || self.tx_owner != TxOwner::None || self.stalled {
            return None;
        }
        let no_wait = self
            .receiver
            .iter()
            .all(|s| !s.awaiting && !s.audit_awaiting);
        if no_wait {
            for n in 0..2 {
                let i = (self.discovery_source + n) % 2;
                if !self.receiver[i].seen || now < self.receiver[i].next_query_us {
                    continue;
                }
                let mut action = TxAction {
                    source: SOURCES[i],
                    owner: TxOwner::Discovery,
                    bytes: [0; FRAME_BYTES],
                    len: 0,
                };
                action.len = query(&self.receiver[i], &mut action.bytes);
                self.start(SOURCES[i], TxOwner::Discovery, now);
                self.receiver[i].query_us = now;
                self.receiver[i].awaiting = true;
                inc(&mut self.status.discovery_queries);
                self.discovery_source = (i + 1) % 2;
                return Some(action);
            }
        }
        if no_wait && self.status.state != RelayState::Queued {
            for n in 0..2 {
                let i = (self.audit_source + n) % 2;
                let s = &mut self.receiver[i];
                if !s.proof_valid || now < s.audit_next_us {
                    continue;
                }
                if s.audit_group == 0 && s.receiver_uart == 2 {
                    if let Some(values) = audit_response(0, &s.raw_cfg[..s.raw_cfg_length]) {
                        s.audit_values[0] = values;
                        s.audit_valid |= 1;
                        s.audit_status[0] = 2;
                        s.audit_received_us[0] = s.verified_us;
                        self.audit_finish(SOURCES[i], now);
                        self.audit_source = (i + 1) % 2;
                        return None;
                    }
                }
                let mut action = TxAction {
                    source: SOURCES[i],
                    owner: TxOwner::Discovery,
                    bytes: [0; FRAME_BYTES],
                    len: 0,
                };
                action.len = audit_query(s.audit_group, &mut action.bytes);
                s.audit_valid &= !(1 << s.audit_group);
                s.audit_status[s.audit_group] = 1;
                s.audit_query_us = now;
                s.audit_awaiting = true;
                self.start(SOURCES[i], TxOwner::Discovery, now);
                self.tx_audit = true;
                self.audit_source = (i + 1) % 2;
                return Some(action);
            }
        }
        if self.status.state == RelayState::Queued && self.status.target_ready && self.open {
            let wire_us = (self.total as u64 * 10_000_000).div_ceil(115200);
            if now >= self.deadline_us || wire_us >= self.deadline_us - now {
                self.clear_slot();
                inc(&mut self.status.expired);
                self.status.reason = Reason::Expired;
                return None;
            }
            self.start(Source::A, TxOwner::Rtcm, now);
            self.status.state = RelayState::Sending;
            inc(&mut self.status.tx_started);
            let mut action = TxAction {
                source: Source::A,
                owner: TxOwner::Rtcm,
                bytes: [0; FRAME_BYTES],
                len: self.total,
            };
            action.bytes[..self.total].copy_from_slice(&self.frame[..self.total]);
            return Some(action);
        }
        None
    }
    fn start(&mut self, source: Source, owner: TxOwner, now: u64) {
        self.tx_owner = owner;
        self.tx_source = source;
        self.tx_result = None;
        self.tx_started_us = now;
    }
    /// The legacy expected UID is retained in the wire schema and ignored for route admission.
    pub fn open(&mut self, nonce: [u8; 16], epoch: u32, now: u64) -> Reason {
        if nonce == [0; 16] {
            return Reason::Session;
        }
        self.expire_session(now);
        self.refresh(now);
        self.expire_slot(now);
        if self.epoch_exhausted || epoch != self.status.target_epoch {
            return Reason::Epoch;
        }
        if !self.status.target_ready {
            return Reason::NotReady;
        }
        if self.open {
            return if nonce == self.host_nonce {
                Reason::Ok
            } else {
                Reason::Busy
            };
        }
        if self.status.state == RelayState::Sending || self.stalled {
            return Reason::Busy;
        }
        if self.host_nonce != [0; 16] && nonce == self.host_nonce {
            return Reason::Session;
        }
        self.close();
        self.host_nonce = nonce;
        self.have_frame_id = false;
        self.last_heartbeat_id = 0;
        self.session_target_epoch = epoch;
        self.open = true;
        self.session_progress_us = now;
        self.status.reason = Reason::Ok;
        Reason::Ok
    }
    pub fn keepalive(&mut self, nonce: [u8; 16], epoch: u32, id: u32, now: u64) -> Reason {
        if id == 0 {
            return Reason::Session;
        }
        if now < self.session_progress_us {
            return Reason::Clock;
        }
        self.expire_session(now);
        self.refresh(now);
        if !self.open || nonce != self.host_nonce {
            return Reason::Session;
        }
        if epoch != self.status.target_epoch {
            return Reason::Epoch;
        }
        if !self.status.target_ready {
            return Reason::NotReady;
        }
        if id < self.last_heartbeat_id {
            return Reason::Order;
        }
        if id > self.last_heartbeat_id {
            self.last_heartbeat_id = id;
            self.session_progress_us = now;
        }
        Reason::Ok
    }
    // Keep the independently versioned evidence dimensions explicit at this state-machine boundary.
    #[allow(clippy::too_many_arguments)]
    pub fn fragment(
        &mut self,
        nonce: [u8; 16],
        epoch: u32,
        id: u32,
        offset: usize,
        total: usize,
        p: &[u8],
        ttl_ms: u16,
        now: u64,
    ) -> Reason {
        self.expire_session(now);
        self.refresh(now);
        self.expire_slot(now);
        if !self.open || nonce != self.host_nonce {
            inc(&mut self.status.session_rejected);
            return Reason::Session;
        }
        if !self.status.target_ready {
            return Reason::NotReady;
        }
        if epoch != self.status.target_epoch {
            inc(&mut self.status.epoch_rejected);
            return Reason::Epoch;
        }
        if p.is_empty()
            || p.len() > 64
            || !(6..=FRAME_BYTES).contains(&total)
            || offset > total
            || p.len() > total - offset
            || ttl_ms == 0
            || ttl_ms > 1000
        {
            inc(&mut self.status.rejected);
            return Reason::Length;
        }
        if self.status.state != RelayState::Idle
            && id == self.status.frame_id
            && total == self.total
            && offset == self.last_offset
            && p.len() == self.last_length
            && p == &self.frame[offset..offset + p.len()]
        {
            inc(&mut self.status.duplicates);
            return Reason::Duplicate;
        }
        if matches!(self.status.state, RelayState::Sending | RelayState::Queued) {
            inc(&mut self.status.rejected);
            return Reason::Busy;
        }
        if matches!(self.status.state, RelayState::Idle | RelayState::Complete) {
            if offset != 0 || (self.have_frame_id && id <= self.last_frame_id) {
                inc(&mut self.status.rejected);
                return Reason::Order;
            }
            self.last_frame_id = id;
            self.have_frame_id = true;
            self.status.frame_id = id;
            self.status.frame_target_epoch = self.status.target_epoch;
            self.status.frame_source_epoch = self.status.source_epoch;
            self.status.frame_source = self.status.target_source;
            self.status.frame_nonce = self.host_nonce;
            self.total = total;
            self.used = 0;
            self.crc = 0;
            self.deadline_us = now.saturating_add(ttl_ms as u64 * 1000);
            self.status.state = RelayState::Assembling;
            self.status.total_length = total as u16;
        }
        if id != self.status.frame_id || total != self.total || offset != self.used {
            inc(&mut self.status.rejected);
            return Reason::Order;
        }
        self.deadline_us = self
            .deadline_us
            .min(now.saturating_add(ttl_ms as u64 * 1000));
        self.frame[offset..offset + p.len()].copy_from_slice(p);
        self.last_offset = offset;
        self.last_length = p.len();
        for (i, b) in p.iter().enumerate() {
            if offset + i >= self.total - 3 {
                break;
            }
            self.crc = crc24q_byte(self.crc, *b);
        }
        self.used += p.len();
        self.status.next_offset = self.used as u16;
        inc(&mut self.status.fragments);
        if self.used == self.total {
            let n = self.total;
            let got = (self.frame[n - 3] as u32) << 16
                | (self.frame[n - 2] as u32) << 8
                | self.frame[n - 1] as u32;
            if self.frame[0] != 0xd3
                || self.frame[1] & 0xfc != 0
                || 6 + ((self.frame[1] as usize & 3) << 8) + self.frame[2] as usize != n
                || self.crc != got
            {
                self.clear_slot();
                inc(&mut self.status.crc_errors);
                self.status.reason = Reason::Crc;
                return Reason::Crc;
            }
            self.status.state = RelayState::Queued;
        }
        self.session_progress_us = now;
        self.status.reason = Reason::Ok;
        Reason::Ok
    }
    pub fn status(&mut self, now: u64) -> RelayStatus {
        self.expire_session(now);
        self.refresh(now);
        self.expire_slot(now);
        self.status.credit_bytes = if self.open
            && self.status.target_ready
            && matches!(
                self.status.state,
                RelayState::Idle | RelayState::Assembling | RelayState::Complete
            ) {
            64
        } else {
            0
        };
        self.status
    }
    /// Receiver UTC is used for NTRIP GGA only, and does not qualify MCU time.
    pub fn gga(&mut self, now: u64) -> Option<(&[u8], u32, u64)> {
        self.expire_session(now);
        self.refresh(now);
        if !self.status.target_ready {
            return None;
        }
        let s = &self.receiver[0];
        if !s.pvt_valid || !age(now, s.pvt_received_us, 1_500_000) {
            return None;
        }
        Some((&s.gga[..s.gga_length], s.pvt_itow, s.pvt_received_us))
    }
}
pub fn crc24q_byte(mut crc: u32, b: u8) -> u32 {
    crc ^= (b as u32) << 16;
    for _ in 0..8 {
        crc = (crc << 1) ^ if crc & 0x800000 != 0 { 0x1864cfb } else { 0 };
    }
    crc & 0xffffff
}
fn cfg_keys(uart: u8) -> [u32; 6] {
    let two = uart == 2;
    [
        if two { 0x40530001 } else { 0x40520001 },
        if two { 0x10750001 } else { 0x10730001 },
        if two { 0x10750004 } else { 0x10730004 },
        if two { 0x10760001 } else { 0x10740001 },
        0x10760004,
        0x20910300,
    ]
}
fn query(s: &Receiver, p: &mut [u8]) -> usize {
    p[..40].fill(0);
    p[0] = 0xb5;
    p[1] = 0x62;
    match s.stage {
        DiscoveryStage::Unique => {
            p[2] = 0x27;
            p[3] = 3;
            checksum(p, 6)
        }
        DiscoveryStage::Mon => {
            p[2] = 0x0a;
            p[3] = 0x36;
            checksum(p, 6)
        }
        DiscoveryStage::Config => {
            p[2] = 6;
            p[3] = 0x8b;
            p[4] = 28;
            for (i, k) in cfg_keys(s.receiver_uart).iter().enumerate() {
                p[10 + 4 * i..14 + 4 * i].copy_from_slice(&k.to_le_bytes());
            }
            checksum(p, 34)
        }
    }
}
fn cfg_read(s: &mut Receiver, p: &[u8]) -> bool {
    let Some(value) = parse_keys(&cfg_keys(s.receiver_uart), p) else {
        return false;
    };
    if value[1..5].iter().any(|v| *v > 1) {
        return false;
    }
    s.baud = value[0];
    s.ubx_input = value[1] != 0;
    s.rtcm_input = value[2] != 0;
    s.ubx_output = value[3] != 0;
    s.moving_output = value[4] != 0;
    s.moving_rate = value[5] as u8;
    true
}
pub const AUDIT_KEYS: [[u32; 6]; 8] = [
    [
        0x40530001, 0x10750001, 0x10750004, 0x10760001, 0x10760004, 0x20910300,
    ],
    [
        0x20910360, 0x20910365, 0x2091036a, 0x2091036f, 0x20910305, 0x209102bf,
    ],
    [
        0x209102ce, 0x209102d3, 0x2091031a, 0x209102d8, 0x20910383, 0x20030001,
    ],
    [
        0x1031001f, 0x10310020, 0x10310021, 0x10310022, 0x10310024, 0x10310025,
    ],
    [
        0x10310001, 0x10310003, 0x10310007, 0x1031000a, 0x1031000d, 0x1031000e,
    ],
    [
        0x10310018, 0x1031001a, 0x10310012, 0x10310014, 0x10310015, 0,
    ],
    [
        0x30210001, 0x30210002, 0x20210003, 0x30090001, 0x30090008, 0x20090009,
    ],
    [
        0x20910007, 0x20910008, 0x2091008e, 0x2091008f, 0x20910269, 0x2091026a,
    ],
];
fn parse_keys(keys: &[u32], p: &[u8]) -> Option<[u32; 6]> {
    if p.len() < 4 || p[..4] != [1, 0, 0, 0] {
        return None;
    }
    let mut values = [0; 6];
    let mut seen = 0;
    let mut pos = 4;
    while pos < p.len() {
        if p.len() - pos < 4 {
            return None;
        }
        let key = u32le(&p[pos..]);
        pos += 4;
        let i = keys.iter().position(|k| *k == key)?;
        if seen & (1 << i) != 0 {
            return None;
        }
        let size = match key >> 28 {
            4 => 4,
            3 => 2,
            _ => 1,
        };
        if p.len() - pos < size {
            return None;
        }
        let mut b = [0; 4];
        b[..size].copy_from_slice(&p[pos..pos + size]);
        let v = u32::from_le_bytes(b);
        if key >> 28 == 1 && v > 1 {
            return None;
        }
        values[i] = v;
        seen |= 1 << i;
        pos += size;
    }
    if seen != (1 << keys.len()) - 1 {
        return None;
    }
    Some(values)
}
pub fn audit_response(group: usize, p: &[u8]) -> Option<[u32; 6]> {
    if group >= 8 || p.len() > 38 {
        return None;
    }
    parse_keys(&AUDIT_KEYS[group][..if group == 5 { 5 } else { 6 }], p)
}
pub fn audit_query(group: usize, p: &mut [u8]) -> usize {
    if group >= 8 {
        return 0;
    }
    let count = if group == 5 { 5 } else { 6 };
    let n = 12 + 4 * count;
    if p.len() < n {
        return 0;
    }
    p[..n].fill(0);
    p[0] = 0xb5;
    p[1] = 0x62;
    p[2] = 6;
    p[3] = 0x8b;
    p[4] = (n - 8) as u8;
    for (i, k) in AUDIT_KEYS[group][..count].iter().enumerate() {
        p[10 + 4 * i..14 + 4 * i].copy_from_slice(&k.to_le_bytes());
    }
    checksum(p, n - 2)
}
struct Text<'a> {
    bytes: &'a mut [u8],
    len: usize,
}
impl Write for Text<'_> {
    fn write_str(&mut self, s: &str) -> fmt::Result {
        if s.len() > self.bytes.len() - self.len {
            return Err(fmt::Error);
        }
        self.bytes[self.len..self.len + s.len()].copy_from_slice(s.as_bytes());
        self.len += s.len();
        Ok(())
    }
}
fn date_valid(p: &[u8]) -> bool {
    let y = u16::from_le_bytes([p[4], p[5]]);
    let m = p[6];
    let d = p[7];
    if !(1980..=2200).contains(&y) || !(1..=12).contains(&m) || d == 0 {
        return false;
    }
    let mut max = [31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31][m as usize - 1];
    if m == 2 && y.is_multiple_of(4) && (!y.is_multiple_of(100) || y.is_multiple_of(400)) {
        max += 1;
    }
    d <= max
}
fn pvt(s: &mut Receiver, p: &[u8], now: u64) {
    if p.len() != 92 {
        s.pvt_valid = false;
        return;
    }
    let tow = u32le(p);
    let lat = u32le(&p[28..]) as i32;
    let lon = u32le(&p[24..]) as i32;
    let nano = u32le(&p[16..]) as i32;
    let flags = p[21];
    let carrier = flags >> 6;
    let valid = tow < 604_800_000
        && flags & 1 != 0
        && matches!(p[20], 3 | 4)
        && p[78] & 1 == 0
        && carrier != 3
        && (-900_000_000..=900_000_000).contains(&lat)
        && (-1_800_000_000..=1_800_000_000).contains(&lon)
        && u32le(&p[40..]) != u32::MAX
        && u32le(&p[44..]) != u32::MAX
        && p[11] & 7 == 7
        && date_valid(p)
        && p[8] < 24
        && p[9] < 60
        && p[10] < 60
        && (-999_999_999..=999_999_999).contains(&nano);
    if tow >= 604_800_000 {
        s.pvt_valid = false;
        return;
    }
    if s.pvt_seen {
        let dt = (tow + 604_800_000 - s.pvt_itow) % 604_800_000;
        if dt == 0 || dt > 302_400_000 {
            if !valid {
                s.pvt_valid = false;
            }
            return;
        }
    }
    s.pvt_seen = true;
    s.pvt_itow = tow;
    s.pvt_valid = false;
    if !valid {
        return;
    }
    let alat = lat.unsigned_abs();
    let alon = lon.unsigned_abs();
    let latmin = (alat % 10_000_000) * 60;
    let lonmin = (alon % 10_000_000) * 60;
    let mut centi =
        (p[8] as i32 * 3600 + p[9] as i32 * 60 + p[10] as i32) * 100 + nano / 10_000_000;
    if nano < 0 && nano % 10_000_000 != 0 {
        centi -= 1;
    }
    centi = centi.rem_euclid(8_640_000);
    let sec = centi / 100;
    let sub = centi % 100;
    let quality = if carrier == 2 {
        4
    } else if carrier == 1 {
        5
    } else if flags & 2 != 0 {
        2
    } else {
        1
    };
    let alt = u32le(&p[36..]) as i32 as i64;
    let geoid = u32le(&p[32..]) as i32 as i64 - alt;
    let mut body = [0; 128];
    let mut w = Text {
        bytes: &mut body,
        len: 0,
    };
    if write!(w,"GPGGA,{:02}{:02}{:02}.{:02},{:02}{:02}.{:07},{},{:03}{:02}.{:07},{},{},{:02},,{}{}.{:03},M,{}{}.{:03},M,,",sec/3600,(sec/60)%60,sec%60,sub,alat/10_000_000,latmin/10_000_000,latmin%10_000_000,if lat<0{'S'}else{'N'},alon/10_000_000,lonmin/10_000_000,lonmin%10_000_000,if lon<0{'W'}else{'E'},quality,p[23],if alt<0{"-"}else{""},alt.unsigned_abs()/1000,alt.unsigned_abs()%1000,if geoid<0{"-"}else{""},geoid.unsigned_abs()/1000,geoid.unsigned_abs()%1000).is_err(){return;}
    let len = w.len;
    if len + 6 >= 128 {
        return;
    }
    let mut sum = 0;
    for b in &body[..len] {
        sum ^= *b;
    }
    s.gga[0] = b'$';
    s.gga[1..len + 1].copy_from_slice(&body[..len]);
    let mut tail = Text {
        bytes: &mut s.gga[len + 1..],
        len: 0,
    };
    if write!(tail, "*{:02X}\r\n", sum).is_err() {
        return;
    }
    s.gga_length = len + 1 + tail.len;
    s.pvt_received_us = now;
    s.pvt_valid = true;
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn discovery_stages_are_explicit_and_missing_uid_does_not_gate_gpio() {
        let mut relay = Relay::new(1);
        for source in SOURCES {
            relay.observe(source, 1, 3, &[], 1, true, 1);
        }
        let mut now = 2_000_001;
        for (source, class, id) in [
            (Source::A, 0x27, 3),
            (Source::B, 0x27, 3),
            (Source::A, 0x0a, 0x36),
            (Source::B, 0x0a, 0x36),
            (Source::A, 6, 0x8b),
            (Source::B, 6, 0x8b),
        ] {
            let tx = relay.service(now, false).unwrap();
            assert_eq!((tx.source, tx.bytes[2], tx.bytes[3]), (source, class, id));
            assert_eq!(relay.tx_complete(source, true), TxOwner::Discovery);
            let mut payload = [0; 48];
            let length = match class {
                0x27 => {
                    // A has an all-zero diagnostic UID; B's optional reply is unsupported.
                    payload[0] = (source == Source::A) as u8;
                    9
                }
                0x0a => {
                    payload[1] = 1;
                    payload[9] = 1;
                    48
                }
                6 => {
                    payload[0] = 1;
                    let mut at = 4;
                    for (i, key) in cfg_keys(1).iter().enumerate() {
                        payload[at..at + 4].copy_from_slice(&key.to_le_bytes());
                        at += 4;
                        if i == 0 {
                            payload[at..at + 4].copy_from_slice(&115200u32.to_le_bytes());
                            at += 4;
                        } else {
                            payload[at] = if i == 5 {
                                (source == Source::A) as u8
                            } else {
                                1
                            };
                            at += 1;
                        }
                    }
                    at
                }
                _ => unreachable!(),
            };
            relay.observe(source, class, id, &payload[..length], now, true, 1);
            now += 1000;
        }
        relay.service(now, false);
        assert!(relay.status(now).target_ready);
        assert_eq!(relay.receiver[0].uid, [0; 5]);
        assert_eq!(relay.receiver[1].uid, [0; 5]);
        assert_eq!(
            relay.open([1; 16], relay.status.target_epoch, now),
            Reason::Ok
        );
    }
    fn ready(now: u64) -> Relay {
        let mut r = Relay::new(now);
        for (i, s) in r.receiver.iter_mut().enumerate() {
            s.seen = true;
            s.proof_valid = true;
            s.receiver_uart = 1;
            s.source_epoch = 1;
            s.baud = 115200;
            s.ubx_input = true;
            s.ubx_output = true;
            s.rtcm_input = true;
            s.moving_output = true;
            s.moving_rate = (i == 0) as u8;
            s.verified_us = now;
            s.next_query_us = now + 3_000_000;
            s.audit_next_us = now + 500_000;
        }
        r.refresh(now);
        r
    }
    fn rtcm(payload: usize) -> ([u8; 1029], usize) {
        let mut p = [0; 1029];
        p[0] = 0xd3;
        p[1] = (payload >> 8) as u8;
        p[2] = payload as u8;
        for i in 0..payload {
            p[i + 3] = (i * 7 + 13) as u8;
        }
        let mut crc = 0;
        for b in &p[..payload + 3] {
            crc = crc24q_byte(crc, *b);
        }
        p[payload + 3] = (crc >> 16) as u8;
        p[payload + 4] = (crc >> 8) as u8;
        p[payload + 5] = crc as u8;
        (p, payload + 6)
    }
    fn queue(r: &mut Relay, p: &[u8], id: u32, now: u64) {
        let epoch = r.status.target_epoch;
        for (at, chunk) in p.chunks(64).enumerate() {
            assert_eq!(
                r.fragment(
                    [1; 16],
                    epoch,
                    id,
                    at * 64,
                    p.len(),
                    chunk,
                    1000,
                    now + at as u64 * 100
                ),
                Reason::Ok
            );
        }
        assert_eq!(r.status.state, RelayState::Queued);
    }
    #[test]
    fn full_rtcm_unchanged_once_with_final_duplicate() {
        let now = 2_000_001;
        let mut r = ready(now);
        let epoch = r.status.target_epoch;
        assert_eq!(r.open([1; 16], epoch, now), Reason::Ok);
        let (p, n) = rtcm(1023);
        queue(&mut r, &p[..n], 7, now);
        let tx = r.service(now + 2000, false).unwrap();
        assert_eq!(tx.source, Source::A);
        assert_eq!(tx.owner, TxOwner::Rtcm);
        assert_eq!(tx.as_slice(), &p[..n]);
        assert!(!r.config_can_service());
        assert_eq!(r.tx_complete(Source::A, true), TxOwner::Rtcm);
        r.service(now + 100_000, false);
        assert_eq!(r.status.state, RelayState::Complete);
        let at = (n - 1) / 64 * 64;
        assert_eq!(
            r.fragment([1; 16], epoch, 7, at, n, &p[at..n], 1000, now + 100_001),
            Reason::Duplicate
        );
        assert_eq!(r.status.tx_started, 1);
        assert_eq!(r.status.tx_completed, 1);
    }
    #[test]
    fn crc_order_ttl_and_frame_watermark() {
        let now = 1;
        let mut r = ready(now);
        let e = r.status.target_epoch;
        r.open([1; 16], e, now);
        let (mut p, n) = rtcm(90);
        assert_eq!(
            r.fragment([1; 16], e, 1, 1, n, &p[..64], 1000, 2),
            Reason::Order
        );
        assert_eq!(
            r.fragment([1; 16], e, 1, 0, n, &p[..64], 1000, 2),
            Reason::Ok
        );
        assert_eq!(
            r.fragment([1; 16], e, 1, 0, n, &p[..64], 1000, 999_999),
            Reason::Duplicate
        );
        assert_eq!(
            r.fragment([1; 16], e, 1, 64, n, &p[64..n], 1000, 1_000_003),
            Reason::Order
        );
        assert_eq!(r.status.expired, 1);
        p[n - 1] ^= 1;
        for (at, c) in p[..n].chunks(64).enumerate() {
            let got = r.fragment([1; 16], e, 2, at * 64, n, c, 1000, 1_000_004);
            assert_eq!(got, if at == 0 { Reason::Ok } else { Reason::Crc });
        }
        assert_eq!(r.status.crc_errors, 1);
        assert_eq!(
            r.fragment([1; 16], e, 2, 0, n, &p[..64], 1000, 1_000_005),
            Reason::Order
        );
    }
    #[test]
    fn stalled_tx_retains_owned_frame_until_tc() {
        let now = 1;
        let mut r = ready(now);
        let e = r.status.target_epoch;
        r.open([1; 16], e, now);
        let (p, n) = rtcm(90);
        queue(&mut r, &p[..n], 1, 2);
        let tx = r.service(1000, false).unwrap();
        assert_eq!(tx.owner, TxOwner::Rtcm);
        assert!(r.service(111_001, false).is_none());
        assert!(r.stalled);
        assert_eq!(r.tx_owner, TxOwner::Rtcm);
        assert_eq!(r.status.state, RelayState::Sending);
        assert_eq!(&r.frame[..n], &p[..n]);
        assert!(!r.begin_config(Source::A, 111_002));
        r.tx_complete(Source::A, true);
        r.service(111_003, false);
        assert_eq!(r.status.state, RelayState::Idle);
        assert_eq!(r.status.tx_completed, 0);
        assert_eq!(r.status.tx_failed, 1);
    }
    #[test]
    fn duplicate_open_and_heartbeat_cannot_extend_lease() {
        let mut r = ready(1);
        let e = r.status.target_epoch;
        r.open([1; 16], e, 1);
        assert_eq!(r.keepalive([1; 16], e, 1, 1_000_000), Reason::Ok);
        assert_eq!(r.open([1; 16], e, 2_000_000), Reason::Ok);
        assert_eq!(r.keepalive([1; 16], e, 1, 3_999_999), Reason::Ok);
        assert_eq!(r.status(4_000_000).credit_bytes, 0);
        assert!(!r.open);
        assert_ne!(
            r.open([1; 16], r.status.target_epoch, 4_000_001),
            Reason::Ok
        );
    }
    #[test]
    fn b_absence_or_restart_cannot_revoke_a_rtcm_route() {
        let mut r = ready(1);
        let epoch = r.status.target_epoch;
        assert_eq!(r.open([1; 16], epoch, 1), Reason::Ok);
        r.receiver[1] = Receiver::default();
        assert!(r.status(2).target_ready);
        assert_eq!(r.status.target_epoch, epoch);
        assert_eq!(r.session_nonce(), [1; 16]);
        let (bytes, n) = rtcm(40);
        queue(&mut r, &bytes[..n], 1, 3);
        r.observe(Source::B, 0xff, 0xff, &[], 4, true, 2);
        assert!(r.status(4).target_ready);
        assert_eq!(r.status.target_epoch, epoch);
        assert!(r.open);
        assert_eq!(r.status.state, RelayState::Queued);
        let action = r.service(5, false).unwrap();
        assert_eq!(action.source, Source::A);
        assert_eq!(action.owner, TxOwner::Rtcm);
        assert_eq!(action.as_slice(), &bytes[..n]);
        // A B event/completion cannot take ownership of the active A DMA frame.
        r.observe(Source::B, 0xff, 0xff, &[], 6, true, 3);
        assert_eq!(r.tx_complete(Source::B, true), TxOwner::None);
        assert_eq!(r.status.state, RelayState::Sending);
        assert_eq!(&r.frame[..n], &bytes[..n]);
        assert_eq!(r.tx_complete(Source::A, true), TxOwner::Rtcm);
        r.service(7, false);
        assert_eq!(r.status.tx_completed, 1);
        assert_eq!(r.status.target_epoch, epoch);
        assert!(r.status(7).target_ready);
    }
    #[test]
    fn a_proof_and_maintenance_still_gate_the_fixed_route() {
        let mut r = ready(1);
        r.receiver[1] = Receiver::default();
        let epoch = r.status.target_epoch;
        assert_eq!(r.open([1; 16], epoch, 1), Reason::Ok);
        let (bytes, n) = rtcm(40);
        queue(&mut r, &bytes[..n], 1, 2);
        assert!(r.begin_config(Source::A, 3));
        assert!(r.service(4, false).is_none());
        assert_eq!(r.status.state, RelayState::Queued);
        assert_eq!(r.tx_complete(Source::A, true), TxOwner::Config);
        let action = r.service(5, false).unwrap();
        assert_eq!(action.source, Source::A);
        assert_eq!(action.owner, TxOwner::Rtcm);
        assert_eq!(r.tx_complete(Source::A, true), TxOwner::Rtcm);
        r.service(6, false);
        r.receiver[0].proof_valid = false;
        assert!(!r.status(7).target_ready);
        assert!(!r.open);
        assert_eq!(r.status.credit_bytes, 0);
        assert!(r.status.target_epoch > epoch);
        let mut r = ready(1);
        assert!(!r.status(PROOF_TTL + 2).target_ready);
    }
    #[test]
    fn unknown_or_swapped_uid_never_rebinds_gpio() {
        let mut r = ready(1);
        r.receiver[0].uid = [5; 5];
        r.receiver[1].uid = [5; 5];
        assert!(r.status(1).target_ready);
        assert_eq!(r.status.target_source, 0);
        r.receiver[0].moving_rate = 0;
        r.receiver[1].moving_rate = 1;
        assert!(!r.status(2).target_ready);
    }
    #[test]
    fn optional_audit_has_exact_keyset_and_width() {
        let mut p = [0u8; 48];
        p[0] = 1;
        let mut at = 4;
        for key in AUDIT_KEYS[6] {
            p[at..at + 4].copy_from_slice(&key.to_le_bytes());
            at += 4;
            let n = match key >> 28 {
                4 => 4,
                3 => 2,
                _ => 1,
            };
            p[at] = 1;
            at += n;
        }
        let values = audit_response(6, &p[..at]).unwrap();
        assert_eq!(values, [1; 6]);
        p[1] = 1;
        assert!(audit_response(6, &p[..at]).is_none());
    }
    #[test]
    fn gga_utc_negative_fraction_uses_floor_and_invalid_fix_revokes() {
        let mut r = ready(1);
        let mut p = [0; 92];
        p[..4].copy_from_slice(&1000u32.to_le_bytes());
        p[4..6].copy_from_slice(&2026u16.to_le_bytes());
        p[6] = 10;
        p[7] = 17;
        p[8] = 1;
        p[9] = 2;
        p[10] = 3;
        p[11] = 7;
        p[16..20].copy_from_slice(&(-1i32).to_le_bytes());
        p[20] = 3;
        p[21] = 0x81;
        p[23] = 9;
        p[28..32].copy_from_slice(&315_000_000i32.to_le_bytes());
        p[24..28].copy_from_slice(&(-1_215_000_000i32).to_le_bytes());
        pvt(&mut r.receiver[0], &p, 2);
        let (gga, _, _) = r.gga(2).unwrap();
        assert!(gga.starts_with(b"$GPGGA,010202.99,3130.0000000,N,12130.0000000,W,4,09,,"));
        let receipt = r.receiver[0].pvt_received_us;
        pvt(&mut r.receiver[0], &p, 1000);
        assert_eq!(r.receiver[0].pvt_received_us, receipt);
        p[21] = 0;
        pvt(&mut r.receiver[0], &p, 1001);
        assert!(r.gga(1001).is_none());
    }
}
