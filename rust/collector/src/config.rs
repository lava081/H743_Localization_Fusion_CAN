//! Receiver time-pulse RAM audit. Configuration establishes nominal semantics,
//! never a physical timing uncertainty or an inferred UART delivery bound.
pub const RESPONSE_US: u64 = 500_000;
pub const TX_US: u64 = 30_000;
pub const RECHECK_US: u64 = 5_000_000;
pub const FRESH_US: u64 = 6_000_000;
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
#[repr(u8)]
pub enum ConfigState {
    #[default]
    Observing = 0,
    PortRequired = 1,
    Reading = 2,
    Setting = 3,
    Verifying = 4,
    Ready = 5,
    Fault = 6,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct PhaseEvidence {
    pub valid: bool,
    pub reason: u8,
    pub physical_error_bound_known: bool,
    pub source_epoch: u32,
    pub configuration_epoch: u32,
    pub ram_readback_sequence: u32,
    pub tp5_sequence: u32,
    pub verified_at_us: u64,
    pub valid_until_us: u64,
    pub user_delay_ns: i32,
    pub antenna_delay_ns: i16,
    pub rf_group_delay_ns: i16,
    pub nominal_delay_sum_ns: u32,
    pub period_us: u32,
    pub flags: u32,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct ConfigStatus {
    pub state: ConfigState,
    pub reason: u8,
    pub receiver_uart: u8,
    pub port_verified: bool,
    pub tx_path_observed: bool,
    pub ram_verified: bool,
    pub required_messages_observed: bool,
    pub integer_contract_verified: bool,
    pub port_evidence_kind: u8,
    pub discovery_state: u8,
    pub mon_output_port: u8,
    pub mon_tx_errors: u8,
    pub source_epoch: u32,
    pub configuration_epoch: u32,
    pub port_evidence_id: u32,
    pub tx_started: u32,
    pub tx_rejected: u32,
    pub tx_failed: u32,
    pub timeouts: u32,
    pub naks: u32,
    pub invalid_responses: u32,
    pub rechecks: u32,
    pub readbacks: u32,
    pub changes: u32,
    pub unexpected_acks: u32,
    pub discovery_queries: u32,
    pub discovery_responses: u32,
    pub discovery_rejected: u32,
    pub discovery_unexpected: u32,
    pub discovery_source_epoch: u32,
    pub navigation_period_ms: u32,
    pub additional_max_bytes_per_second: u32,
    pub delivery_max_us: u32,
    pub delivery_evidence_id: u32,
    pub delivery_until_us: u64,
    pub configuration_confirmed_us: u64,
    pub port_observed_us: u64,
    pub discovery_started_us: u64,
    pub verified_at_us: u64,
    pub last_timegps_us: u64,
    pub last_timels_us: u64,
    pub last_timtp_us: u64,
    pub tp5_queries: u32,
    pub tp5_responses: u32,
    pub tp5_rejected: u32,
    pub tp5_timeouts: u32,
    pub tp5_naks: u32,
    pub phase: PhaseEvidence,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Key {
    pub key: u32,
    pub value: u32,
    pub desired: u32,
    pub size: u8,
    pub writable: bool,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Action {
    Get,
    Set,
    Mon,
    Tp5,
}
#[derive(Clone, Copy, Debug)]
pub struct ConfigTx {
    pub bytes: [u8; 192],
    pub len: usize,
}
impl ConfigTx {
    pub fn as_slice(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}
#[derive(Clone, Debug)]
pub struct Config {
    pub status: ConfigStatus,
    keys: [Key; 24],
    key_count: usize,
    pub tx_active: bool,
    awaiting: Option<Action>,
    pending: Option<Action>,
    monitor_only: bool,
    have_source_epoch: bool,
    restart_discovery: bool,
    have_phase_snapshot: bool,
    tx_result: Option<bool>,
    sent_us: u64,
    next_action_us: u64,
    last_service_us: u64,
    contract_from_us: u64,
    contract_until_us: u64,
    contract_epoch: u32,
    contract_max_delivery_us: u32,
    contract_evidence_id: u32,
    phase_keys: [u32; 16],
    phase_pending_ram_sequence: u32,
    phase_pending_configuration_epoch: u32,
}
pub(crate) fn u32le(p: &[u8]) -> u32 {
    u32::from_le_bytes([p[0], p[1], p[2], p[3]])
}
pub(crate) fn age(now: u64, then: u64, limit: u64) -> bool {
    now >= then && now - then <= limit
}
pub(crate) fn checksum(p: &mut [u8], n: usize) -> usize {
    let (mut a, mut b) = (0u8, 0u8);
    for x in &p[2..n] {
        a = a.wrapping_add(*x);
        b = b.wrapping_add(a);
    }
    p[n] = a;
    p[n + 1] = b;
    n + 2
}
impl Config {
    pub fn new(now: u64) -> Self {
        let mut c = Self {
            status: ConfigStatus::default(),
            keys: [Key::default(); 24],
            key_count: 0,
            tx_active: false,
            awaiting: None,
            pending: Some(Action::Mon),
            monitor_only: false,
            have_source_epoch: false,
            restart_discovery: false,
            have_phase_snapshot: false,
            tx_result: None,
            sent_us: 0,
            next_action_us: now,
            last_service_us: now,
            contract_from_us: 0,
            contract_until_us: 0,
            contract_epoch: 0,
            contract_max_delivery_us: 0,
            contract_evidence_id: 0,
            phase_keys: [0; 16],
            phase_pending_ram_sequence: 0,
            phase_pending_configuration_epoch: 0,
        };
        c.rebuild_keys();
        c
    }
    fn revoke_phase(&mut self, reason: u8) {
        self.status.phase.valid = false;
        self.status.phase.reason = reason;
    }
    fn fault(&mut self, reason: u8) {
        self.status.state = ConfigState::Fault;
        self.status.reason = reason;
        self.status.ram_verified = false;
        self.status.integer_contract_verified = false;
        self.status.required_messages_observed = false;
        self.awaiting = None;
        self.pending = None;
        self.contract_evidence_id = 0;
        self.restart_discovery = false;
        self.revoke_phase(2);
    }
    fn rebuild_keys(&mut self) {
        self.key_count = 0;
        let base = [
            (0x20050023, 1, 0, true),
            (0x20050030, 1, 1, true),
            (0x40050002, 4, 1_000_000, true),
            (0x40050003, 4, 1_000_000, true),
            (0x40050004, 4, 100_000, true),
            (0x40050005, 4, 100_000, true),
            (0x10050007, 1, 1, true),
            (0x10050008, 1, 1, true),
            (0x10050009, 1, 1, true),
            (0x1005000a, 1, 1, true),
            (0x1005000b, 1, 1, true),
            (0x2005000c, 1, 1, true),
            (0x30210001, 2, 0, false),
            (0x30210002, 2, 0, false),
            (0x30050001, 2, 0, false),
            (0x40050006, 4, 0, false),
        ];
        for (key, size, desired, writable) in base {
            self.keys[self.key_count] = Key {
                key,
                size,
                desired,
                writable,
                value: 0,
            };
            self.key_count += 1;
        }
        if self.status.port_verified {
            let two = self.status.receiver_uart == 2;
            for (key, size, desired, writable) in [
                (if two { 0x20910049 } else { 0x20910048 }, 1, 1, true),
                (if two { 0x20910062 } else { 0x20910061 }, 1, 1, true),
                (if two { 0x2091017f } else { 0x2091017e }, 1, 1, true),
                (if two { 0x40530001 } else { 0x40520001 }, 4, 0, false),
                (if two { 0x10750001 } else { 0x10730001 }, 1, 0, false),
                (if two { 0x10760001 } else { 0x10740001 }, 1, 0, false),
            ] {
                self.keys[self.key_count] = Key {
                    key,
                    size,
                    desired,
                    writable,
                    value: 0,
                };
                self.key_count += 1;
            }
        }
    }
    fn select_port(&mut self, uart: u8, evidence: u32, kind: u8, now: u64) {
        let s = &mut self.status;
        s.receiver_uart = uart;
        s.port_verified = true;
        s.port_evidence_id = evidence;
        s.port_evidence_kind = kind;
        s.port_observed_us = now;
        s.state = ConfigState::Reading;
        s.reason = 0;
        s.ram_verified = false;
        s.required_messages_observed = false;
        s.configuration_confirmed_us = 0;
        s.configuration_epoch = s.configuration_epoch.wrapping_add(1);
        self.contract_evidence_id = 0;
        self.revoke_phase(3);
        self.have_phase_snapshot = false;
        self.awaiting = None;
        self.pending = Some(Action::Get);
        self.next_action_us = now;
        self.monitor_only = false;
        self.restart_discovery = false;
        self.rebuild_keys();
    }
    pub fn set_port(&mut self, uart: u8, evidence: u32, now: u64) -> bool {
        if !matches!(uart, 1 | 2)
            || evidence == 0
            || self.tx_active
            || now < self.last_service_us
            || self.awaiting.is_some()
            || (self.status.state == ConfigState::Fault
                && (now < self.sent_us || now - self.sent_us <= 2_000_000))
        {
            return false;
        }
        self.select_port(uart, evidence, 1, now);
        true
    }
    fn build(&self, action: Action) -> ConfigTx {
        let mut tx = ConfigTx {
            bytes: [0; 192],
            len: 0,
        };
        let p = &mut tx.bytes;
        p[0] = 0xb5;
        p[1] = 0x62;
        match action {
            Action::Mon => {
                p[2] = 0x0a;
                p[3] = 0x36;
                tx.len = checksum(p, 6);
            }
            Action::Tp5 => {
                p[2] = 6;
                p[3] = 0x31;
                p[4] = 1;
                tx.len = checksum(p, 7);
            }
            _ => {
                p[2] = 6;
                p[3] = if action == Action::Set { 0x8a } else { 0x8b };
                p[7] = (action == Action::Set) as u8;
                let mut pos = 10;
                for k in &self.keys[..self.key_count] {
                    if action == Action::Set && (!k.writable || k.value == k.desired) {
                        continue;
                    }
                    p[pos..pos + 4].copy_from_slice(&k.key.to_le_bytes());
                    pos += 4;
                    if action == Action::Set {
                        let n = k.size as usize;
                        p[pos..pos + n].copy_from_slice(&k.desired.to_le_bytes()[..n]);
                        pos += n;
                    }
                }
                let n = (pos - 6) as u16;
                p[4..6].copy_from_slice(&n.to_le_bytes());
                tx.len = checksum(p, pos);
            }
        }
        tx
    }
    pub fn busy(&self, now: u64) -> bool {
        self.awaiting.is_some()
            || self.pending.is_some()
            || self.tx_active
            || (self.status.state == ConfigState::Ready && now >= self.next_action_us)
    }
    pub fn tx_complete(&mut self, ok: bool) {
        if self.tx_active {
            self.tx_result = Some(ok);
        }
    }
    pub fn tx_rejected(&mut self) {
        self.tx_active = false;
        self.status.tx_rejected = self.status.tx_rejected.saturating_add(1);
        self.fault(7);
    }
    /// Returns at most one immutable frame. The HAL must retain it until physical TC.
    pub fn service(&mut self, now: u64) -> Option<ConfigTx> {
        if now < self.last_service_us {
            self.fault(8);
            return None;
        }
        self.last_service_us = now;
        if let Some(ok) = self.tx_result.take() {
            self.tx_active = false;
            if !ok {
                self.status.tx_failed = self.status.tx_failed.saturating_add(1);
                self.fault(7);
                return None;
            }
        }
        if matches!(
            self.status.state,
            ConfigState::Fault | ConfigState::PortRequired
        ) {
            if !self.restart_discovery || self.tx_active || now < self.next_action_us {
                return None;
            }
            self.restart_discovery = false;
            self.status.state = ConfigState::Observing;
            self.status.reason = 0;
            self.pending = Some(Action::Mon);
        }
        if self.tx_active && !age(now, self.sent_us, TX_US) {
            self.status.tx_failed = self.status.tx_failed.saturating_add(1);
            self.fault(7);
            return None;
        }
        if let Some(wait) = self.awaiting {
            if !age(now, self.sent_us, RESPONSE_US) {
                self.status.timeouts = self.status.timeouts.saturating_add(1);
                match wait {
                    Action::Mon => {
                        self.status.state = ConfigState::PortRequired;
                        self.status.reason = 2;
                        self.status.discovery_state = 4;
                        self.awaiting = None;
                        self.pending = None;
                    }
                    Action::Tp5 => {
                        self.status.tp5_timeouts = self.status.tp5_timeouts.saturating_add(1);
                        self.revoke_phase(8);
                        self.finish_tp5();
                    }
                    _ => self.fault(2),
                }
                if self.status.reason == 2 {
                    let s = &mut self.status;
                    s.port_verified = false;
                    s.receiver_uart = 0;
                    s.port_evidence_id = 0;
                    s.port_evidence_kind = 0;
                    s.tx_path_observed = false;
                    s.ram_verified = false;
                    s.required_messages_observed = false;
                    s.integer_contract_verified = false;
                    self.contract_evidence_id = 0;
                    self.have_phase_snapshot = false;
                    self.revoke_phase(2);
                    if let Some(next) = now.checked_add(2_000_000) {
                        self.restart_discovery = true;
                        self.next_action_us = next;
                    }
                    self.rebuild_keys();
                }
                return None;
            }
        }
        if self.status.state == ConfigState::Ready
            && self.awaiting.is_none()
            && self.pending.is_none()
            && now >= self.next_action_us
        {
            self.monitor_only = true;
            self.pending = Some(Action::Get);
            self.status.rechecks = self.status.rechecks.saturating_add(1);
        }
        if self.status.state == ConfigState::Fault
            || self.tx_active
            || self.awaiting.is_some()
            || now < self.next_action_us
        {
            return None;
        }
        let action = self.pending.take()?;
        let tx = self.build(action);
        self.tx_active = true;
        self.sent_us = now;
        self.status.tx_started = self.status.tx_started.saturating_add(1);
        self.awaiting = Some(action);
        if action == Action::Mon {
            self.status.discovery_queries = self.status.discovery_queries.saturating_add(1);
            self.status.discovery_state = 1;
            self.status.discovery_started_us = now;
            self.status.discovery_source_epoch = self.status.source_epoch;
        }
        if action == Action::Tp5 {
            self.status.tp5_queries = self.status.tp5_queries.saturating_add(1);
            self.phase_pending_ram_sequence = self.status.readbacks;
            self.phase_pending_configuration_epoch = self.status.configuration_epoch;
        }
        Some(tx)
    }
    fn finish_tp5(&mut self) {
        self.awaiting = None;
        self.pending = None;
        self.next_action_us = self.status.verified_at_us.saturating_add(RECHECK_US);
    }
    fn observe_tp5(&mut self, p: &[u8], rx: u64) {
        if self.awaiting != Some(Action::Tp5) || !age(rx, self.sent_us, RESPONSE_US) {
            return;
        }
        if p.len() != 32 || p[0] != 0 || p[2] != 0 || p[3] != 0 {
            self.status.tp5_rejected = self.status.tp5_rejected.saturating_add(1);
            return;
        }
        if p[1] != 1 {
            self.revoke_phase(5);
            self.finish_tp5();
            return;
        }
        if !self.status.ram_verified
            || self.phase_pending_ram_sequence != self.status.readbacks
            || self.phase_pending_configuration_epoch != self.status.configuration_epoch
        {
            self.revoke_phase(3);
            self.finish_tp5();
            return;
        }
        let flags = u32le(&p[28..]);
        let k = &self.keys;
        let expected = k[6].value
            | (k[7].value << 1)
            | (k[8].value << 2)
            | (k[0].value << 3)
            | (k[1].value << 4)
            | (k[9].value << 5)
            | (k[10].value << 6)
            | (k[11].value << 7);
        if flags & !0x3fff != 0
            || ((flags >> 11) & 7) > 1
            || (flags & 0x7ff) != expected
            || u32le(&p[8..]) != k[2].value
            || u32le(&p[12..]) != k[3].value
            || u32le(&p[16..]) != k[4].value
            || u32le(&p[20..]) != k[5].value
            || u16::from_le_bytes([p[4], p[5]]) != k[14].value as u16
            || u32le(&p[24..]) != k[15].value
        {
            self.status.tp5_rejected = self.status.tp5_rejected.saturating_add(1);
            self.status.configuration_epoch = self.status.configuration_epoch.wrapping_add(1);
            self.contract_evidence_id = 0;
            self.have_phase_snapshot = false;
            self.revoke_phase(6);
            self.finish_tp5();
            return;
        }
        let user = u32le(&p[24..]) as i32;
        let ant = i16::from_le_bytes([p[4], p[5]]);
        let rf = i16::from_le_bytes([p[6], p[7]]);
        let sum = user.unsigned_abs() as u64 + ant.unsigned_abs() as u64 + rf.unsigned_abs() as u64;
        let old = self.status.phase;
        if self.have_phase_snapshot
            && old.source_epoch == self.status.source_epoch
            && old.configuration_epoch == self.status.configuration_epoch
            && (old.user_delay_ns != user
                || old.antenna_delay_ns != ant
                || old.rf_group_delay_ns != rf)
        {
            self.status.configuration_epoch = self.status.configuration_epoch.wrapping_add(1);
            self.contract_evidence_id = 0;
        }
        self.status.tp5_responses = self.status.tp5_responses.saturating_add(1);
        let valid = sum <= 1_000_000 && rx.checked_add(FRESH_US).is_some();
        self.status.phase = PhaseEvidence {
            valid,
            reason: if valid { 1 } else { 7 },
            physical_error_bound_known: false,
            source_epoch: self.status.source_epoch,
            configuration_epoch: self.status.configuration_epoch,
            ram_readback_sequence: self.status.readbacks,
            tp5_sequence: self.status.tp5_responses,
            verified_at_us: rx,
            valid_until_us: if valid {
                self.status.verified_at_us + FRESH_US
            } else {
                0
            },
            user_delay_ns: user,
            antenna_delay_ns: ant,
            rf_group_delay_ns: rf,
            nominal_delay_sum_ns: sum as u32,
            period_us: self.keys[2].value,
            flags,
        };
        for i in 0..16 {
            self.phase_keys[i] = self.keys[i].value;
        }
        self.have_phase_snapshot = true;
        self.finish_tp5();
    }
    fn unsupported(&mut self, reason: u8) {
        self.status.state = ConfigState::PortRequired;
        self.status.reason = reason;
        self.status.discovery_state = 3;
        self.awaiting = None;
        self.pending = None;
    }
    fn observe_mon(&mut self, p: &[u8], rx: u64) {
        if self.awaiting != Some(Action::Mon) || !age(rx, self.sent_us, RESPONSE_US) {
            self.status.discovery_unexpected = self.status.discovery_unexpected.saturating_add(1);
            return;
        }
        if p.len() >= 8 && p[0] != 0 {
            self.unsupported(9);
            return;
        }
        let Some((output, errors, uart1)) = mon_comms(p) else {
            self.status.discovery_rejected = self.status.discovery_rejected.saturating_add(1);
            self.status.invalid_responses = self.status.invalid_responses.saturating_add(1);
            return;
        };
        self.status.mon_tx_errors = errors;
        self.status.mon_output_port = output;
        if output != 2 && output != 3 && !(output == 0 && uart1) {
            self.unsupported(9);
            return;
        }
        if errors != 0 {
            self.unsupported(10);
            return;
        }
        self.status.discovery_responses = self.status.discovery_responses.saturating_add(1);
        self.status.discovery_state = 2;
        self.status.discovery_source_epoch = self.status.source_epoch;
        self.select_port(
            if output == 0 { 1 } else { output - 1 },
            self.status.discovery_queries,
            if output == 0 { 3 } else { 2 },
            rx,
        );
    }
    fn parse_values(&mut self, p: &[u8]) -> bool {
        if p.len() < 4 || p[..4] != [1, 0, 0, 0] {
            return false;
        }
        let mut values = [0u32; 24];
        let mut seen = 0u32;
        let mut pos = 4;
        for _ in 0..self.key_count {
            if p.len() - pos < 4 {
                return false;
            }
            let key = u32le(&p[pos..]);
            pos += 4;
            let Some(i) = self.keys[..self.key_count]
                .iter()
                .position(|k| k.key == key)
            else {
                return false;
            };
            let n = self.keys[i].size as usize;
            if seen & (1 << i) != 0 || p.len() - pos < n {
                return false;
            }
            let mut value = [0; 4];
            value[..n].copy_from_slice(&p[pos..pos + n]);
            values[i] = u32::from_le_bytes(value);
            pos += n;
            seen |= 1 << i;
        }
        // Exactly key_count known, distinct keys were consumed above.
        if pos != p.len() {
            return false;
        }
        for (i, value) in values.iter().enumerate().take(self.key_count) {
            self.keys[i].value = *value;
        }
        true
    }
    fn check_rates(&mut self) -> bool {
        let meas = self.keys[12].value;
        let nav = self.keys[13].value;
        if meas == 0 || nav == 0 || nav > 127 {
            return false;
        }
        // Both private key values came from U2 readback. With nav <=127,
        // meas*nav <=65535*127 and fits u32.
        let period = meas * nav;
        if period > 1000 || 1000 % period != 0 {
            return false;
        }
        self.status.navigation_period_ms = period;
        if self.status.port_verified {
            let divider = 1000 / period;
            if divider > 255 {
                return false;
            }
            self.keys[16].desired = divider;
            self.keys[17].desired = divider;
            self.keys[18].desired = 1;
            self.status.additional_max_bytes_per_second = 56 + 24000 / period;
            if self.keys[19].value != 115200 || self.keys[20].value != 1 || self.keys[21].value != 1
            {
                return false;
            }
        }
        true
    }
    /// One instance belongs to one physical GPIO/UART route. UID is deliberately absent.
    pub fn observe(&mut self, class: u8, id: u8, p: &[u8], rx: u64, time_valid: bool, epoch: u32) {
        if self.have_source_epoch
            && epoch != self.status.source_epoch
            && epoch.wrapping_sub(self.status.source_epoch) >= 0x8000_0000
        {
            self.status.invalid_responses = self.status.invalid_responses.saturating_add(1);
            return;
        }
        if (class == 0xff && id == 0xff)
            || (self.have_source_epoch && epoch != self.status.source_epoch)
        {
            self.status.source_epoch = epoch;
            self.status.configuration_epoch = self.status.configuration_epoch.wrapping_add(1);
            self.fault(5);
            let s = &mut self.status;
            s.port_verified = false;
            s.receiver_uart = 0;
            s.port_evidence_id = 0;
            s.port_evidence_kind = 0;
            s.tx_path_observed = false;
            s.discovery_state = 5;
            s.last_timegps_us = 0;
            s.last_timels_us = 0;
            s.last_timtp_us = 0;
            self.have_source_epoch = true;
            if time_valid && rx >= self.last_service_us {
                if let Some(next) = rx.checked_add(2_000_000) {
                    self.restart_discovery = true;
                    self.next_action_us = next;
                }
            }
            return;
        }
        self.status.source_epoch = epoch;
        self.have_source_epoch = true;
        if !time_valid || rx < self.last_service_us {
            return;
        }
        if class == 0x0a && id == 0x36 {
            self.observe_mon(p, rx);
            return;
        }
        if class == 6 && id == 0x31 {
            self.observe_tp5(p, rx);
            return;
        }
        if class == 1 && id == 0x20 && p.len() == 16 {
            self.status.last_timegps_us = rx;
        }
        if class == 1 && id == 0x26 && p.len() == 24 {
            self.status.last_timels_us = rx;
        }
        if class == 0x0d && id == 1 && p.len() == 16 {
            self.status.last_timtp_us = rx;
        }
        if class == 5
            && matches!(id, 0 | 1)
            && p.len() == 2
            && ((p[0] == 6 && matches!(p[1], 0x8a | 0x8b | 0x31)) || (p[0] == 0x0a && p[1] == 0x36))
        {
            if self.awaiting.is_none() || !age(rx, self.sent_us, RESPONSE_US) {
                self.status.unexpected_acks = self.status.unexpected_acks.saturating_add(1);
                return;
            }
            if id == 0 && self.awaiting == Some(Action::Tp5) && p == [6, 0x31] {
                self.status.tp5_naks = self.status.tp5_naks.saturating_add(1);
                self.revoke_phase(9);
                self.finish_tp5();
                return;
            }
            if id == 0 && self.awaiting == Some(Action::Mon) && p == [0x0a, 0x36] {
                self.status.naks = self.status.naks.saturating_add(1);
                self.unsupported(3);
                return;
            }
            if id == 0
                && p[0] == 6
                && ((self.awaiting == Some(Action::Get) && p[1] == 0x8b)
                    || (self.awaiting == Some(Action::Set) && p[1] == 0x8a))
            {
                self.status.naks = self.status.naks.saturating_add(1);
                self.fault(3);
                return;
            }
            if id == 1 && p == [6, 0x8a] && self.awaiting == Some(Action::Set) {
                self.status.tx_path_observed = true;
                self.awaiting = None;
                self.pending = Some(Action::Get);
                self.status.state = ConfigState::Verifying;
                self.next_action_us = rx;
                return;
            }
            self.status.unexpected_acks = self.status.unexpected_acks.saturating_add(1);
            return;
        }
        if class != 6
            || id != 0x8b
            || self.awaiting != Some(Action::Get)
            || !age(rx, self.sent_us, RESPONSE_US)
        {
            return;
        }
        if !self.parse_values(p) {
            self.status.invalid_responses = self.status.invalid_responses.saturating_add(1);
            return;
        }
        self.status.tx_path_observed = true;
        self.awaiting = None;
        self.status.readbacks = self.status.readbacks.saturating_add(1);
        if !self.check_rates() {
            self.fault(6);
            return;
        }
        if !self.status.port_verified {
            self.status.state = ConfigState::PortRequired;
            self.status.reason = 1;
            return;
        }
        let changes = self.keys[..self.key_count]
            .iter()
            .filter(|k| k.writable && k.value != k.desired)
            .count() as u32;
        if changes != 0 {
            if self.status.state == ConfigState::Verifying || self.monitor_only {
                self.fault(4);
                return;
            }
            self.status.changes = changes;
            self.status.state = ConfigState::Setting;
            self.pending = Some(Action::Set);
            self.next_action_us = rx;
            return;
        }
        self.status.state = ConfigState::Ready;
        self.status.reason = 0;
        if self.have_phase_snapshot && (0..16).any(|i| self.phase_keys[i] != self.keys[i].value) {
            self.status.configuration_epoch = self.status.configuration_epoch.wrapping_add(1);
            self.contract_evidence_id = 0;
            self.have_phase_snapshot = false;
            self.revoke_phase(3);
        }
        if !self.status.ram_verified {
            self.status.configuration_confirmed_us = rx;
        }
        self.status.ram_verified = true;
        self.status.verified_at_us = rx;
        if rx.checked_add(RECHECK_US).is_none() {
            self.fault(8);
            return;
        }
        self.pending = Some(Action::Tp5);
        self.next_action_us = rx;
    }
    pub fn delivery_contract(
        &mut self,
        epoch: u32,
        from: u64,
        until: u64,
        bound: u32,
        evidence: u32,
        now: u64,
    ) -> bool {
        if evidence == 0
            || epoch != self.status.source_epoch
            || bound == 0
            || bound >= 1_000_000
            || from > now
            || now >= until
            || until - from > 60_000_000
            || self.status.state != ConfigState::Ready
        {
            return false;
        }
        self.contract_epoch = epoch;
        self.contract_from_us = from;
        self.contract_until_us = until;
        self.contract_max_delivery_us = bound;
        self.contract_evidence_id = evidence;
        true
    }
    pub fn integer_proof(&self, now: u64) -> bool {
        let s = &self.status;
        s.state == ConfigState::Ready
            && s.ram_verified
            && s.port_verified
            && s.tx_path_observed
            && self.contract_evidence_id != 0
            && self.contract_epoch == s.source_epoch
            && now >= self.contract_from_us
            && now < self.contract_until_us
            && age(now, s.verified_at_us, FRESH_US)
            && s.last_timegps_us >= s.configuration_confirmed_us
            && s.last_timels_us >= s.configuration_confirmed_us
            && s.last_timtp_us >= s.configuration_confirmed_us
            && age(now, s.last_timegps_us, 2_000_000)
            && age(now, s.last_timels_us, 2_000_000)
            && age(now, s.last_timtp_us, 2_000_000)
    }
    pub fn phase_evidence(&self, now: u64) -> PhaseEvidence {
        let mut p = self.status.phase;
        p.physical_error_bound_known = false;
        if p.valid {
            if self.status.state != ConfigState::Ready || !self.status.ram_verified {
                p.valid = false;
                p.reason = 2;
            } else if p.source_epoch != self.status.source_epoch
                || p.configuration_epoch != self.status.configuration_epoch
            {
                p.valid = false;
                p.reason = 3;
            } else if !age(now, p.verified_at_us, FRESH_US)
                || !age(now, self.status.verified_at_us, FRESH_US)
                || now >= p.valid_until_us
            {
                p.valid = false;
                p.reason = 4;
            }
        }
        p
    }
    pub fn status(&self, now: u64) -> ConfigStatus {
        let mut s = self.status;
        if !age(now, s.verified_at_us, FRESH_US) {
            s.ram_verified = false;
        }
        s.required_messages_observed = s.ram_verified
            && s.last_timegps_us >= s.configuration_confirmed_us
            && s.last_timels_us >= s.configuration_confirmed_us
            && s.last_timtp_us >= s.configuration_confirmed_us
            && age(now, s.last_timegps_us, 2_000_000)
            && age(now, s.last_timels_us, 2_000_000)
            && age(now, s.last_timtp_us, 2_000_000);
        s.integer_contract_verified = self.integer_proof(now);
        s.delivery_max_us = if s.integer_contract_verified {
            self.contract_max_delivery_us
        } else {
            0
        };
        s.delivery_evidence_id = if s.integer_contract_verified {
            self.contract_evidence_id
        } else {
            0
        };
        s.delivery_until_us = if s.integer_contract_verified {
            self.contract_until_us
        } else {
            0
        };
        s.phase = self.phase_evidence(now);
        s
    }
}
/// MON-COMMS version0 exact groups with unique port identifiers and reserved bytes.
pub(crate) fn mon_comms(p: &[u8]) -> Option<(u8, u8, bool)> {
    if p.len() < 8
        || p[0] != 0
        || p[1] == 0
        || p[1] > 8
        || p.len() != 8 + 40 * p[1] as usize
        || p[3] != 0
        || p[2] & 0xe0 != 0
    {
        return None;
    }
    let mut uart1 = false;
    for i in 0..p[1] as usize {
        let g = &p[8 + 40 * i..8 + 40 * (i + 1)];
        uart1 |= g[..2] == [0, 1];
        if g[28..36].iter().any(|x| *x != 0) {
            return None;
        }
        for j in 0..i {
            if g[..2] == p[8 + 40 * j..10 + 40 * j] {
                return None;
            }
        }
    }
    Some(((p[2] >> 2) & 7, p[2] & 3, uart1))
}
#[cfg(test)]
mod tests {
    use super::*;
    fn values(c: &Config, grid_bad: bool, period: u32) -> ([u8; 192], usize) {
        let mut p = [0; 192];
        p[0] = 1;
        let mut at = 4;
        for k in &c.keys[..c.key_count] {
            let mut v = k.desired;
            match k.key {
                0x30210001 => v = period,
                0x30210002 => v = 1,
                0x40520001 | 0x40530001 => v = 115200,
                0x10730001 | 0x10740001 | 0x10750001 | 0x10760001 => v = 1,
                0x2005000c if grid_bad => v = 0,
                0x20910048 | 0x20910049 | 0x20910061 | 0x20910062
                    if period != 0 && 1000 % period == 0 =>
                {
                    v = 1000 / period
                }
                _ => {}
            }
            p[at..at + 4].copy_from_slice(&k.key.to_le_bytes());
            at += 4;
            let n = k.size as usize;
            p[at..at + n].copy_from_slice(&v.to_le_bytes()[..n]);
            at += n;
        }
        (p, at)
    }
    fn reply(c: &mut Config, now: u64, bad: bool, period: u32) {
        let (p, n) = values(c, bad, period);
        c.tx_complete(true);
        c.observe(6, 0x8b, &p[..n], now, true, 1);
    }
    fn tp5(c: &Config) -> [u8; 32] {
        let mut p = [0; 32];
        p[1] = 1;
        p[4..6].copy_from_slice(&(c.keys[14].value as u16).to_le_bytes());
        for (i, k) in [2, 3, 4, 5, 15].iter().enumerate() {
            p[8 + 4 * i..12 + 4 * i].copy_from_slice(&c.keys[*k].value.to_le_bytes());
        }
        let k = &c.keys;
        let flags = k[6].value
            | (k[7].value << 1)
            | (k[8].value << 2)
            | (k[0].value << 3)
            | (k[1].value << 4)
            | (k[9].value << 5)
            | (k[10].value << 6)
            | (k[11].value << 7);
        p[28..32].copy_from_slice(&flags.to_le_bytes());
        p
    }
    fn ready() -> Config {
        let mut c = Config::new(0);
        assert!(c.set_port(1, 123, 0));
        c.service(0).unwrap();
        reply(&mut c, 1000, false, 1000);
        assert_eq!(c.status.state, ConfigState::Ready);
        assert_eq!(
            c.service(1001).unwrap().as_slice(),
            [0xb5, 0x62, 6, 0x31, 1, 0, 0, 0x38, 0xe5]
        );
        let p = tp5(&c);
        c.tx_complete(true);
        c.observe(6, 0x31, &p, 1002, true, 1);
        c.service(1003);
        c
    }
    #[test]
    fn exact_ram_write_readback_and_phase_are_separate() {
        let mut c = Config::new(0);
        assert_eq!(
            c.service(0).unwrap().as_slice(),
            [0xb5, 0x62, 0x0a, 0x36, 0, 0, 0x40, 0xca]
        );
        c.tx_complete(true);
        c.service(1);
        let mut mon = [0; 48];
        mon[1] = 1;
        mon[9] = 1;
        c.observe(0x0a, 0x36, &mon, 100, true, 1);
        assert_eq!(c.status.port_evidence_kind, 3);
        assert_eq!(c.status.receiver_uart, 1);
        assert!(!c.status.tx_path_observed);
        c.service(101).unwrap();
        reply(&mut c, 1000, true, 1000);
        assert_eq!(c.status.state, ConfigState::Setting);
        let tx = c.service(1001).unwrap();
        assert_eq!(tx.len, 17);
        assert_eq!(u32le(&tx.bytes[10..]), 0x2005000c);
        assert_eq!(tx.bytes[14], 1);
        c.observe(5, 1, &[6, 0x8b], 1100, true, 1);
        assert_eq!(c.status.unexpected_acks, 1);
        c.tx_complete(true);
        c.observe(5, 1, &[6, 0x8a], 1200, true, 1);
        c.service(1201).unwrap();
        reply(&mut c, 1300, false, 1000);
        assert!(c.status.ram_verified);
        assert!(!c.phase_evidence(1300).valid);
        c.service(1301);
        let p = tp5(&c);
        c.tx_complete(true);
        c.observe(6, 0x31, &p, 1302, true, 1);
        assert!(c.phase_evidence(1302).valid);
        assert!(!c.phase_evidence(1302).physical_error_bound_known);
        assert!(!c.integer_proof(1302));
        assert!(!c.phase_evidence(6_001_300).valid);
    }
    #[test]
    fn physical_tc_timeout_does_not_release_or_retry() {
        let mut c = Config::new(0);
        let original = c.service(0).unwrap();
        assert!(c.service(30_001).is_none());
        assert!(c.tx_active);
        assert_eq!(c.status.reason, 7);
        assert!(!c.set_port(1, 9, 9_000_000));
        c.tx_complete(true);
        assert!(c.service(9_000_001).is_none());
        assert!(c.set_port(1, 9, 9_000_002));
        assert_eq!(original.len, 8);
    }
    #[test]
    fn rate_and_delivery_qualification_not_inferred() {
        let mut c = ready();
        assert!(!c.delivery_contract(1, 0, 9_000_000, 1_000_000, 9, 2000));
        assert!(c.delivery_contract(1, 0, 9_000_000, 10000, 9, 2000));
        assert!(!c.integer_proof(2000));
        for (cl, id, n) in [(1, 0x20, 16), (1, 0x26, 24), (0x0d, 1, 16)] {
            c.observe(cl, id, &[0; 24][..n], 2100, true, 1);
        }
        assert!(c.integer_proof(2100));
        assert!(!c.integer_proof(2_002_101));
        c.observe(0xff, 0xff, &[], 3000, true, 2);
        assert!(!c.phase_evidence(3000).valid);
        assert!(!c.integer_proof(3000));
        let mut c = Config::new(0);
        c.set_port(1, 9, 0);
        c.service(0);
        reply(&mut c, 1000, false, 333);
        assert_eq!(c.status.reason, 6);
    }
    #[test]
    fn duplicate_and_wrong_layer_ram_responses_do_not_commit() {
        let mut c = Config::new(0);
        c.set_port(1, 9, 0);
        c.service(0);
        let (mut p, n) = values(&c, false, 1000);
        p[1] = 1;
        c.observe(6, 0x8b, &p[..n], 1000, true, 1);
        assert_eq!(c.status.invalid_responses, 1);
        assert!(!c.status.ram_verified);
        p[1] = 0;
        let key: [u8; 4] = p[4..8].try_into().unwrap();
        p[9..13].copy_from_slice(&key);
        c.observe(6, 0x8b, &p[..n], 1001, true, 1);
        assert_eq!(c.status.invalid_responses, 2);
        assert_eq!(c.status.readbacks, 0);
    }
}
