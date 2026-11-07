//! APP_A event adapter. Hardware ownership stays in h743-platform; all decoded
//! sensor, session and queued-transmit state has one main-loop owner here.
use crate::{
    config::Config,
    gnss::{Gnss, Receiver},
    imu::Imu,
    relay::{Reason, Relay, RelayState, TxOwner},
    runtime::{self, ActiveTx, Completion, Periodic, Priority, TxFrame, TxOutcome, TxQueue},
    time::{Decoder, Pps, Session, TimeRef},
    wheel::{self, Wheel},
};
use h743_boot_contract::runtime::{BootAck, BootEnter};
use h743_protocol::{
    self as pb,
    envelope::{self, Stream},
    BootNonce, Bytes, Message, WireMessage,
};
const BUILD: &[u8] = match option_env!("H743_BUILD") {
    Some(build) => build.as_bytes(),
    None => b"h743-rust-collector-v1",
};
// Release provenance is a build input, so reject malformed input at compile
// time instead of silently failing every periodic HELLO at runtime.
const _: () = {
    assert!(
        !BUILD.is_empty() && BUILD.len() <= 63,
        "H743_BUILD must contain 1..63 printable ASCII bytes"
    );
    let mut i = 0;
    while i < BUILD.len() {
        assert!(
            BUILD[i] >= 32 && BUILD[i] <= 126,
            "H743_BUILD must contain printable ASCII"
        );
        i += 1;
    }
};
#[derive(Clone, Copy, Debug)]
pub struct Identity {
    pub boot_nonce: Option<BootNonce>,
    pub device_uid: [u8; 12],
}
#[derive(Clone, Copy, Debug)]
pub enum Input {
    Host,
    Imu,
    Gnss(Receiver),
    Wheel,
}
#[derive(Clone, Copy, Debug)]
pub struct PpsCapture {
    pub sequence: u32,
    pub edge_us: u64,
    pub irq_delay_us: u32,
    pub overcapture: bool,
}
#[derive(Clone, Copy, Debug, Default)]
pub struct Stats {
    pub rx_rejected: u32,
    pub rx_overrun: u32,
    pub payload_rejected: u32,
    pub report_invalid: u32,
    pub host_unknown: u32,
    pub max_loop_us: u32,
}
pub struct Collector {
    gnss: [Gnss; 2],
    imu: Imu,
    wheel: Wheel,
    pps_state: Pps,
    time_ref: TimeRef,
    config: Config,
    relay: Relay,
    decoder: [Decoder; 2],
    session: Session,
    tx: TxQueue,
    pub stats: Stats,
    identity: Identity,
    host_rx: Stream,
    boot: BootEnter,
    schedule: [Periodic; 15],
    report_cursor: usize,
    next_boot_attempt: u64,
    pending_ack: Option<PendingAck>,
    next_ack_attempt: u64,
    observed_relay: crate::relay::RelayStatus,
    audit_cursor: usize,
    status_source: usize,
    relay_retry: [Option<u64>; 2],
    last_gga_valid: bool,
}
impl Collector {
    pub fn new(identity: Identity, now: u64) -> Self {
        let period = [
            10_000, 50_000, 50_000, 200_000, 200_000, 1_000_000, 1_000_000, 1_000_000, 1_000_000,
            1_000_000, 1_000_000, 1_000_000, 500_000, 1_000_000, 100_000,
        ];
        let phase = [
            0, 3_000, 6_000, 8_000, 108_000, 20_000, 120_000, 220_000, 320_000, 420_000, 520_000,
            620_000, 720_000, 820_000, 73_000,
        ];
        Self {
            gnss: [Gnss::new(Receiver::A), Gnss::new(Receiver::B)],
            imu: Imu::new(),
            wheel: Wheel::new(),
            pps_state: Pps {
                timer_ready: true,
                init_count: 1,
                ..Pps::default()
            },
            time_ref: TimeRef::new(1),
            config: Config::new(now),
            relay: Relay::new(now),
            decoder: [Decoder::default(), Decoder::default()],
            session: Session::new(identity.boot_nonce),
            tx: TxQueue::new(now),
            stats: Stats::default(),
            identity,
            host_rx: Stream::default(),
            boot: BootEnter::new(
                identity
                    .boot_nonce
                    .map(BootNonce::into_bytes)
                    .unwrap_or([0; 16]),
            ),
            schedule: core::array::from_fn(|i| Periodic::new(now + phase[i], period[i])),
            report_cursor: 0,
            next_boot_attempt: now,
            pending_ack: None,
            next_ack_attempt: now,
            observed_relay: crate::relay::RelayStatus::default(),
            audit_cursor: 0,
            status_source: 0,
            relay_retry: [None; 2],
            last_gga_valid: false,
        }
    }
    pub fn feed_imu(&mut self, byte: u8, now: u64) {
        self.imu.feed(byte, now);
    }
    pub fn feed_gnss(&mut self, source: Receiver, byte: u8, now: u64) {
        let i = source.index();
        if let Some(frame) = self.gnss[i].feed(byte, now) {
            if i == 0 {
                self.config.observe(
                    frame.class,
                    frame.id,
                    frame.payload,
                    frame.received_tick_us,
                    true,
                    frame.source_epoch,
                );
            }
            self.relay.observe(
                source,
                frame.class,
                frame.id,
                frame.payload,
                frame.received_tick_us,
                true,
                frame.source_epoch,
            );
            self.decoder[i].observe(
                frame.class,
                frame.id,
                frame.payload,
                frame.received_tick_us,
                true,
                frame.source_epoch,
                if i == 0 {
                    Some(&mut self.time_ref)
                } else {
                    None
                },
            );
        }
    }
    pub fn feed_adc(&mut self, samples: &[u16], received_us: u64) -> Result<(), wheel::Error> {
        let batch = wheel::AdcBatch::new(samples)?;
        self.wheel.feed(batch, received_us);
        Ok(())
    }
    pub fn start_adc_timeline(&mut self, origin_us: u64) {
        self.wheel.start_timeline(origin_us)
    }
    pub fn discontinuity(&mut self, input: Input, now: u64) {
        self.stats.rx_overrun = self.stats.rx_overrun.wrapping_add(1);
        match input {
            Input::Host => self.host_rx.discontinuity(),
            Input::Imu => self.imu.discontinuity(),
            Input::Wheel => self.wheel.discontinuity(),
            Input::Gnss(source) => {
                let i = source.index();
                self.gnss[i].discontinuity();
                if i == 0 {
                    self.config
                        .observe(0xff, 0xff, &[], now, true, self.gnss[i].epoch());
                }
                self.relay
                    .observe(source, 0xff, 0xff, &[], now, true, self.gnss[i].epoch());
                self.decoder[i].observe(
                    0xff,
                    0xff,
                    &[],
                    now,
                    true,
                    self.gnss[i].epoch(),
                    if i == 0 {
                        Some(&mut self.time_ref)
                    } else {
                        None
                    },
                );
                if source == Receiver::A {
                    self.time_ref.invalidate(crate::time::reason::SOURCE_RESET)
                }
            }
        }
    }
    pub fn pps(&mut self, capture: PpsCapture) {
        let edge = capture.edge_us;
        self.pps_state.capture(
            (edge / 1000) as u32,
            edge as u32,
            (edge as u32).wrapping_add(capture.irq_delay_us),
            capture.overcapture,
        );
        self.time_ref
            .pps(edge, capture.sequence, capture.overcapture);
    }
    pub fn feed_host(&mut self, byte: u8, now: u64) {
        let command = match self.host_rx.feed(byte) {
            Ok(Some(frame)) => HostCommand::decode(frame.header, frame.payload),
            Ok(None) => return,
            Err(_) => {
                self.stats.rx_rejected = self.stats.rx_rejected.wrapping_add(1);
                return;
            }
        };
        match command {
            Ok(command) => self.consume_host(command, now),
            Err(_) => self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1),
        }
    }
    fn queue_message<M: WireMessage>(
        &mut self,
        message: &M,
        priority: Priority,
        completion: Completion,
        now: u64,
    ) -> Result<(), runtime::Error> {
        let header = self.session.header(M::KIND, now);
        let frame = TxFrame::message(
            header.boot_id,
            header.attempt_sequence,
            now,
            message,
            completion,
        )?;
        self.tx.enqueue(frame, priority, now)
    }
    fn service_boot(&mut self, now: u64) {
        let Some(ack) = self.boot.pending_ack((now / 1000) as u32) else {
            return;
        };
        if now < self.next_boot_attempt {
            return;
        }
        self.next_boot_attempt = now.saturating_add(5_000);
        let request = pb::BootEnterAck {
            request_nonce: ack.nonce,
            status: 0,
        };
        let frame = TxFrame::message(
            ack.boot_id,
            ack.transaction_id,
            now,
            &request,
            Completion::Boot { nonce: ack.nonce },
        );
        match frame {
            Ok(frame) => {
                if self.tx.enqueue(frame, Priority::Urgent, now).is_ok() {
                    self.boot.mark_queued()
                }
            }
            Err(_) => self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1),
        }
    }
    pub fn poll(&mut self, now: u64) {
        self.update_time_support(now);
        self.service_boot(now);
        self.service_relay_ack(now);
        if self.last_gga_valid && self.relay.open && self.relay_retry[1].is_none() {
            let status = self.relay.status(now);
            if status.target_source < 2 {
                let receiver = &self.relay.receiver[status.target_source as usize];
                if !status.target_ready
                    || !receiver.pvt_valid
                    || now < receiver.pvt_received_us
                    || now - receiver.pvt_received_us > 1_500_000
                {
                    self.relay_retry[1] = Some(now);
                }
            }
        }
        for n in 0..self.schedule.len() {
            let i = (self.report_cursor + n) % self.schedule.len();
            if self.schedule[i].due(now) {
                self.report_cursor = (i + 1) % self.schedule.len();
                self.attempt_periodic(i, now);
                return;
            }
        }
        for retry in 0..2 {
            if self.relay_retry[retry].is_some_and(|next| now >= next) {
                self.attempt_periodic(retry + 12, now);
                return;
            }
        }
    }
    fn attempt_periodic(&mut self, index: usize, now: u64) {
        let result = self.report(index, now);
        if (12..=13).contains(&index) {
            self.relay_retry[index - 12] =
                if matches!(result, Err(runtime::Error::Full | runtime::Error::Rate)) {
                    Some(now.saturating_add(5_000))
                } else {
                    None
                };
        }
        if matches!(
            result,
            Err(runtime::Error::Payload(_) | runtime::Error::Wire(_))
        ) {
            self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1);
        }
    }
    fn report(&mut self, index: usize, now: u64) -> Result<(), runtime::Error> {
        let ts = (now / 1000) as u32;
        let priority = Priority::Telemetry;
        let ordinary = Completion::Ordinary;
        match index {
            0 => self.queue_message(
                &self.imu.snapshot(self.session.counter_epoch, now),
                priority,
                ordinary,
                now,
            ),
            1 => self.queue_message(
                &self.wheel.snapshot(self.session.counter_epoch, now),
                priority,
                ordinary,
                now,
            ),
            2 => {
                let reference = self.clock_reference(now);
                self.queue_message(&reference, priority, Completion::Ordinary, now)
            }
            3 | 4 => self.queue_message(
                &self.gnss[index - 3].snapshot(self.session.counter_epoch, now),
                priority,
                ordinary,
                now,
            ),
            5 => {
                let hello = pb::Hello {
                    boot_valid: self.session.boot_valid(),
                    device_uid: self.identity.device_uid,
                    build: Bytes::new(BUILD).expect("build identifier must be ASCII1..63"),
                    uart_baud: runtime::UART_BAUD,
                    tick_hz: 1_000_000,
                    capabilities: 3,
                    clock_provenance: 1,
                    init_status: 0,
                };
                self.queue_message(&hello, priority, Completion::Ordinary, now)
            }
            6 => {
                let v = pb::RuntimeDiag {
                    ts,
                    protocol: 3,
                    build: Bytes::new(BUILD).expect("build identifier must be ASCII1..63"),
                    tx_ok: self.tx.stats.completed,
                    tx_full: self.tx.stats.full,
                    tx_stale: self.tx.stats.expired,
                    tx_rate: self.tx.stats.rate,
                    tx_invalid: self.stats.report_invalid,
                    tx_error: self.tx.stats.errors,
                    tx_age_max: self.tx.stats.max_start_age_us / 1000,
                    fusion_skip: 0,
                    wheel_skip: self.schedule[1].skipped,
                    loc_skip: self.schedule[0].skipped,
                    report_skip: self.schedule[6].skipped,
                    rx_budget: 0,
                    rx_overrun: self.stats.rx_overrun,
                    loop_us_max: self.stats.max_loop_us,
                    fusion_us_max: 0,
                    dwt_invalid: 0,
                    debug_build: cfg!(debug_assertions),
                };
                self.queue_message(&v, priority, ordinary, now)
            }
            7 => {
                let a = self.gnss[0].snapshot(self.session.counter_epoch, now);
                let b = self.gnss[1].snapshot(self.session.counter_epoch, now);
                let ap = self.gnss[0].parser_stats();
                let bp = self.gnss[1].parser_stats();
                let v = pb::F9PDiag {
                    a_bytes: ap.bytes,
                    a_pvt: self.gnss[0].stats().pvt,
                    a_err: ap.checksum,
                    a_restart: ap.discontinuities,
                    a_age: a.receive_age_ms,
                    a_pvt_age: a.receive_age_ms,
                    b_bytes: bp.bytes,
                    b_pvt: self.gnss[1].stats().pvt,
                    b_err: bp.checksum,
                    b_restart: bp.discontinuities,
                    b_age: b.receive_age_ms,
                    b_pvt_age: b.receive_age_ms,
                    a_hacc: a.horizontal_accuracy_m,
                    b_hacc: b.horizontal_accuracy_m,
                    a_sv: a.num_sv,
                    b_sv: b.num_sv,
                };
                self.queue_message(&v, priority, ordinary, now)
            }
            8 => {
                let a = self.gnss[0].snapshot(self.session.counter_epoch, now);
                let b = self.gnss[1].snapshot(self.session.counter_epoch, now);
                let v = pb::RtkDiag {
                    a_pvt: self.gnss[0].stats().pvt,
                    a_fix: a.fix_type,
                    a_ok: a.fix_ok,
                    a_diff: a.differential,
                    a_carr: match a.rtk_status {
                        2 => 1,
                        3 => 2,
                        _ => 0,
                    },
                    a_state: a.rtk_status,
                    a_age: a.receive_age_ms,
                    b_pvt: self.gnss[1].stats().pvt,
                    b_fix: b.fix_type,
                    b_ok: b.fix_ok,
                    b_diff: b.differential,
                    b_carr: match b.rtk_status {
                        2 => 1,
                        3 => 2,
                        _ => 0,
                    },
                    b_state: b.rtk_status,
                    b_age: b.receive_age_ms,
                };
                self.queue_message(&v, priority, ordinary, now)
            }
            9 => self.queue_message(
                &self.gnss[1].relative_snapshot(now),
                priority,
                ordinary,
                now,
            ),
            10 => {
                let p = self.pps_state.snapshot(ts, now as u32);
                let s = p.state;
                let v = pb::TimeDiag {
                    ts,
                    pps_count: s.count,
                    pps_tick_ms: s.tick_ms,
                    pps_age_ms: p.age_ms,
                    period_ms: s.period_ms,
                    period_valid: p.period_valid,
                    capture_mode: 1,
                    source: 1,
                    utc_valid: self.time_ref.utc_valid,
                    protocol: 3,
                    pps_capture_us: s.capture_us,
                    timer_hz: 1_000_000,
                    timer_now_us: now as u32,
                    period_us: s.period_us,
                    pps_seen: s.seen,
                    pps_fresh: s.fresh,
                    overcapture: s.overcapture,
                    period_reject: s.period_reject,
                    timer_ready: s.timer_ready,
                    init_count: s.init_count,
                    pps_irq_delay_us: s.irq_delay_us,
                };
                self.queue_message(&v, priority, ordinary, now)
            }
            11 => self.report_audit(now),
            12 => self.report_relay_status(now),
            13 => self.report_gga(now),
            14 => self.queue_message(
                &self.imu.magnetic_snapshot(self.session.counter_epoch, now),
                priority,
                ordinary,
                now,
            ),
            _ => unreachable!(),
        }
    }
    pub fn clock_reference(&self, now: u64) -> pb::ClockRef {
        let t = self.time_ref;
        let valid = t.tai_valid && t.evaluate(now).is_some();
        pb::ClockRef {
            counter_epoch: t.counter_epoch,
            reference_id: 10,
            reference_epoch: t.reference_epoch,
            mapping_epoch: t.mapping_epoch,
            map_sequence: t.map_sequence,
            anchor_tick_us: t.anchor_tick_us,
            anchor_tai_ns: t.anchor_tai_ns,
            tick_hz: 1_000_000,
            rate_correction_ppb: if t.period_us != 0 {
                ((1_000_000i64 - t.period_us as i64) * 1_000_000_000) / t.period_us as i64
            } else {
                0
            },
            rate_bound_known: t.rate_bound_known,
            rate_error_ppb: t.rate_error_ppb,
            valid_from_tick_us: t.anchor_tick_us.saturating_sub(500_000),
            valid_until_tick_us: t.valid_until(),
            tai_valid: valid,
            utc_valid: valid && t.utc_valid,
            tai_minus_utc_s: t.tai_minus_utc_s,
            leap_state: t.leap_state as i32,
            uncertainty_known: t.uncertainty_known,
            uncertainty_ns: t.uncertainty_ns,
            qualification: if valid { 1 } else { 0 },
            state: t.state as u32,
            reason_flags: t.reason_flags,
            pps_sequence: t.pps_sequence,
            association_streak: t.streak as u32,
            source_epoch: t.source_epoch,
            timegps_sequence: t.timegps_sequence,
            timtp_sequence: t.timtp_sequence,
            raw_qerr_ps: t.raw_qerr_ps,
            qerr_valid: t.qerr_valid,
            integer_second_qualified: valid && t.integer_contract_verified,
        }
    }
    /// The queue owns the sole active frame; the hardware callback pumps its
    /// FIFO and reports actual USART TC or an explicitly completed abort.
    pub fn service_tx(
        &mut self,
        now: u64,
        service: impl FnOnce(&mut ActiveTx) -> Option<TxOutcome>,
    ) -> Result<(), runtime::Error> {
        let Some(completed) = self.tx.service(now, service)? else {
            return Ok(());
        };
        let success = completed.outcome.success();
        let completed_us = completed.outcome.at_us();
        let header = completed.frame.header();
        if success && header.boot_id == self.session.boot_id() {
            self.session.tx_completed(header.kind);
        }
        match completed.frame.completion() {
            Completion::Boot { nonce } => self.boot.completed(
                BootAck {
                    transaction_id: header.attempt_sequence,
                    boot_id: header.boot_id,
                    nonce,
                },
                (completed_us / 1000) as u32,
                success,
            ),
            Completion::Probe { m2_tick_us, .. } => {
                if success && header.boot_id == self.session.boot_id() {
                    self.session
                        .probe_delivered(header.attempt_sequence, m2_tick_us)
                }
            }
            Completion::Ordinary => {}
        }
        Ok(())
    }
    pub fn take_reset(&mut self) -> bool {
        self.boot.take_reset()
    }
}
#[derive(Clone, Copy, Debug)]
struct PendingAck {
    message: pb::GnssRelayAck,
    id: u32,
}
#[derive(Debug)]
enum HostCommand {
    Boot(envelope::Header, pb::BootEnterReq),
    Probe(envelope::Header),
    Seed(envelope::Header, pb::CoarseUtcSeed),
    Open(envelope::Header, pb::GnssRelayOpen),
    Fragment(envelope::Header, pb::GnssRtcmFragment),
    Close(envelope::Header, pb::GnssRelayClose),
    Unknown,
}
impl HostCommand {
    fn decode(header: envelope::Header, payload: &[u8]) -> Result<Self, pb::Error> {
        Ok(match header.kind {
            249 => Self::Boot(header, pb::BootEnterReq::decode(payload)?),
            240 => {
                if !payload.is_empty() {
                    return Err(pb::Error::Domain);
                }
                Self::Probe(header)
            }
            242 => Self::Seed(header, pb::CoarseUtcSeed::decode(payload)?),
            243 => Self::Open(header, pb::GnssRelayOpen::decode(payload)?),
            244 => Self::Fragment(header, pb::GnssRtcmFragment::decode(payload)?),
            248 => Self::Close(header, pb::GnssRelayClose::decode(payload)?),
            _ => Self::Unknown,
        })
    }
}
#[derive(Debug)]
pub struct GnssTx {
    source: Receiver,
    bytes: [u8; 1029],
    len: usize,
    deadline_us: u64,
}
impl GnssTx {
    pub fn source(&self) -> Receiver {
        self.source
    }
    pub fn deadline_us(&self) -> u64 {
        self.deadline_us
    }
    pub fn bytes(&self) -> &[u8] {
        &self.bytes[..self.len]
    }
}
impl Collector {
    fn update_time_support(&mut self, now: u64) {
        let mut proof = self.decoder[0].support(now);
        let phase = self.config.phase_evidence(now);
        proof.counter_epoch = self.time_ref.counter_epoch;
        proof.config_epoch = phase.configuration_epoch;
        proof.qualified &= phase.valid && phase.source_epoch == proof.source_epoch;
        proof.expires_tick_us = proof.expires_tick_us.min(phase.valid_until_us);
        self.time_ref.support(now, Some(proof));
        self.decoder[0].verify_label(now, Some(&mut self.time_ref));
    }
    fn consume_host(&mut self, command: HostCommand, now: u64) {
        match command {
            HostCommand::Boot(header, p) => {
                if !self.boot.accept(
                    header.attempt_sequence,
                    header.boot_id,
                    p.request_nonce,
                    (now / 1000) as u32,
                ) {
                    self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1)
                }
            }
            HostCommand::Probe(header) => {
                let host_changed = self.session.host_changed(header.boot_id);
                let source = self.gnss[0].epoch();
                let config = self.config.status.configuration_epoch;
                if let Some(witness) = self.session.probe(
                    header.boot_id,
                    header.attempt_sequence,
                    (now / 1000) as u32,
                    now,
                    source,
                    config,
                ) {
                    if host_changed {
                        self.time_ref.invalidate(crate::time::reason::SOURCE_RESET);
                        self.relay.close();
                        self.pending_ack = None;
                    }
                    let reply = pb::ProbeReply {
                        echo_nonce: witness.host_nonce,
                        m2_tick_us: now,
                        m3_delta_us: 200_000,
                    };
                    match TxFrame::message(
                        self.session.boot_id(),
                        witness.request_id,
                        now,
                        &reply,
                        Completion::Probe {
                            host_nonce: witness.host_nonce,
                            m2_tick_us: now,
                        },
                    ) {
                        Ok(frame) => {
                            let _ = self.tx.enqueue(frame, Priority::Urgent, now);
                        }
                        Err(_) => {
                            self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1)
                        }
                    }
                }
            }
            HostCommand::Seed(header, seed) => {
                self.update_time_support(now);
                if let Some(witness) = self.session.seed_take(
                    header.boot_id,
                    header.attempt_sequence,
                    seed.echo_host_nonce,
                    now,
                    self.gnss[0].epoch(),
                    self.config.status.configuration_epoch,
                ) {
                    if !self.time_ref.coarse_seed(
                        now,
                        witness.m2_us,
                        seed.utc_lower_ns,
                        seed.interval_width_ns as u64,
                        witness.counter_epoch,
                        witness.source_epoch,
                        witness.config_epoch,
                    ) {
                        self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1)
                    }
                } else {
                    self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1)
                }
            }
            HostCommand::Open(header, p) => {
                if !self.relay_command_allowed(header) {
                    return;
                }
                let nonce = p.relay_nonce;
                let reason = if header.attempt_sequence == 0 {
                    self.relay.open(nonce, p.target_epoch, now)
                } else {
                    self.relay
                        .keepalive(nonce, p.target_epoch, header.attempt_sequence, now)
                };
                let status = self.relay.status(now);
                self.ack(
                    AckRoute {
                        nonce,
                        epoch: p.target_epoch,
                        id: header.attempt_sequence,
                    },
                    if reason == Reason::Ok { 0 } else { 5 },
                    reason,
                    0,
                    if reason == Reason::Ok {
                        status.credit_bytes
                    } else {
                        0
                    },
                );
            }
            HostCommand::Fragment(header, p) => {
                if !self.relay_command_allowed(header) || header.attempt_sequence == 0 {
                    return;
                }
                let nonce = p.relay_nonce;
                let reason = self.relay.fragment(
                    nonce,
                    p.target_epoch,
                    header.attempt_sequence,
                    p.offset as usize,
                    p.total_length as usize,
                    p.data.as_slice(),
                    p.remaining_ttl_ms as u16,
                    now,
                );
                let status = self.relay.status(now);
                let accepted = matches!(reason, Reason::Ok | Reason::Duplicate);
                self.ack(
                    AckRoute {
                        nonce,
                        epoch: p.target_epoch,
                        id: header.attempt_sequence,
                    },
                    if accepted { status.state as u32 } else { 5 },
                    reason,
                    if accepted { status.next_offset } else { 0 },
                    if accepted { status.credit_bytes } else { 0 },
                );
            }
            HostCommand::Close(header, p) => {
                if !self.relay_command_allowed(header) || header.attempt_sequence != 0 {
                    return;
                }
                let nonce = p.relay_nonce;
                if let Some(epoch) = self.relay.close_session(nonce) {
                    self.ack(
                        AckRoute {
                            nonce,
                            epoch,
                            id: 0,
                        },
                        6,
                        Reason::Ok,
                        0,
                        0,
                    )
                }
            }
            HostCommand::Unknown => {
                self.stats.host_unknown = self.stats.host_unknown.wrapping_add(1)
            }
        }
    }
    fn relay_command_allowed(&mut self, header: envelope::Header) -> bool {
        let allowed = self.session.boot_valid()
            && !self.session.barrier_pending
            && header.boot_id == self.session.boot_id();
        if !allowed {
            self.stats.payload_rejected = self.stats.payload_rejected.wrapping_add(1)
        }
        allowed
    }
    fn ack(&mut self, route: AckRoute, state: u32, reason: Reason, offset: u16, credit: u8) {
        self.pending_ack = Some(PendingAck {
            message: pb::GnssRelayAck {
                relay_nonce: route.nonce,
                target_epoch: route.epoch,
                next_offset: offset as u32,
                credit_bytes: credit as u32,
                state,
                reason: reason as u32,
            },
            id: route.id,
        });
    }
    fn service_relay_ack(&mut self, now: u64) {
        let status = self.relay.status(now);
        let old = self.observed_relay;
        if status.frame_id != 0
            && (status.tx_completed != old.tx_completed
                || (status.tx_failed != old.tx_failed && old.state == RelayState::Sending)
                || (status.state != old.state && status.frame_id == old.frame_id))
        {
            if matches!(
                status.state,
                RelayState::Complete | RelayState::Sending | RelayState::Queued
            ) {
                self.ack(
                    AckRoute {
                        nonce: status.frame_nonce,
                        epoch: status.frame_target_epoch,
                        id: status.frame_id,
                    },
                    status.state as u32,
                    status.reason,
                    status.next_offset,
                    status.credit_bytes,
                )
            } else if status.tx_failed != old.tx_failed {
                self.ack(
                    AckRoute {
                        nonce: status.frame_nonce,
                        epoch: status.frame_target_epoch,
                        id: status.frame_id,
                    },
                    5,
                    status.reason,
                    0,
                    0,
                )
            }
        }
        self.observed_relay = status;
        if now < self.next_ack_attempt {
            return;
        }
        if let Some(ack) = self.pending_ack {
            self.next_ack_attempt = now.saturating_add(5_000);
            match TxFrame::message(
                self.session.boot_id(),
                ack.id,
                now,
                &ack.message,
                Completion::Ordinary,
            ) {
                Ok(frame) => {
                    if self.tx.enqueue(frame, Priority::Relay, now).is_ok() {
                        self.pending_ack = None
                    }
                }
                Err(_) => self.stats.report_invalid = self.stats.report_invalid.wrapping_add(1),
            }
        }
    }
    /// Arbiter returns a single owned physical UART action. Query response waits
    /// and TC are separate. RTCM goes only to A; discovery can address A or B.
    pub fn take_gnss_tx(&mut self, now: u64) -> Option<GnssTx> {
        let config_busy = self.config.busy(now);
        if let Some(action) = self.relay.service(now, config_busy) {
            return Some(GnssTx {
                source: action.source,
                bytes: action.bytes,
                len: action.len,
                deadline_us: now.saturating_add(if action.owner == TxOwner::Rtcm {
                    110_000
                } else {
                    30_000
                }),
            });
        }
        if self.relay.config_can_service() {
            if let Some(action) = self.config.service(now) {
                if self.relay.begin_config(Receiver::A, now) {
                    let mut bytes = [0; 1029];
                    bytes[..action.len].copy_from_slice(action.as_slice());
                    return Some(GnssTx {
                        source: Receiver::A,
                        bytes,
                        len: action.len,
                        deadline_us: now.saturating_add(30_000),
                    });
                }
                self.config.tx_rejected();
            }
        }
        None
    }
    pub fn gnss_tx_completed(&mut self, frame: GnssTx, success: bool, _now: u64) {
        if self.relay.tx_complete(frame.source, success) == TxOwner::Config {
            self.config.tx_complete(success)
        }
    }
    fn report_audit(&mut self, now: u64) -> Result<(), runtime::Error> {
        let source = self.audit_cursor % 2;
        let group = self.audit_cursor / 2;
        let r = &self.relay.receiver[source];
        let status = r.audit_status[group] as u32;
        let valid = status == 2 && r.audit_valid & (1 << group) != 0;
        let age = if valid && now >= r.audit_received_us[group] {
            ((now - r.audit_received_us[group]) / 1000).min(u32::MAX as u64) as u32
        } else {
            u32::MAX
        };
        let values = r.audit_values[group];
        let message = pb::GnssConfigAudit {
            source_id: 10 + source as u32,
            source_epoch: r.source_epoch,
            group: group as u32,
            status,
            age_ms: age,
            valid_mask: if valid {
                if group == 5 {
                    31
                } else {
                    63
                }
            } else {
                0
            },
            value0: values[0],
            value1: values[1],
            value2: values[2],
            value3: values[3],
            value4: values[4],
            value5: values[5],
        };
        let result = self.queue_message(&message, Priority::Telemetry, Completion::Ordinary, now);
        if result.is_ok() {
            self.audit_cursor = (self.audit_cursor + 1) % 16
        }
        result
    }
    fn report_relay_status(&mut self, now: u64) -> Result<(), runtime::Error> {
        let source = self.status_source;
        let status = self.relay.status(now);
        let r = &self.relay.receiver[source];
        let fresh = r.proof_valid && now >= r.verified_us && now - r.verified_us <= 6_000_000;
        let mut flags = if r.uid != [0; 5] { 1 } else { 0 };
        if fresh {
            flags |= 2;
            if r.rtcm_input {
                flags |= 4
            }
            if r.ubx_input {
                flags |= 8
            }
            if r.ubx_output {
                flags |= 16
            }
            if r.moving_output {
                flags |= 32
            }
            if r.pvt_valid && now >= r.pvt_received_us && now - r.pvt_received_us <= 1_500_000 {
                flags |= 128
            }
        }
        if status.target_ready && status.target_source as usize == source {
            flags |= 64
        }
        let message = pb::GnssRelayStatus {
            source_id: 10 + source as u32,
            source_epoch: r.source_epoch,
            target_epoch: status.target_epoch,
            receiver_uid: r.uid,
            receiver_uart: r.receiver_uart as u32,
            uart_baud: r.baud,
            proof_flags: flags,
            moving_rate: r.moving_rate as u32,
            configuration_sequence: r.proof_sequence,
            proof_age_ms: if r.proof_valid && now >= r.verified_us {
                ((now - r.verified_us) / 1000).min(u32::MAX as u64) as u32
            } else {
                u32::MAX
            },
            role: if fresh {
                if source == 0 {
                    1
                } else {
                    2
                }
            } else {
                0
            },
            reason: status.reason as u32,
            tx_completed_frames: status.tx_completed,
            tx_failed_frames: status.tx_failed,
        };
        let result = self.queue_message(&message, Priority::Telemetry, Completion::Ordinary, now);
        if result.is_ok() {
            self.status_source ^= 1
        }
        result
    }
    fn report_gga(&mut self, now: u64) -> Result<(), runtime::Error> {
        if !self.relay.open {
            self.last_gga_valid = false;
            return Ok(());
        }
        let status = self.relay.status(now);
        if status.target_source > 1 {
            return Ok(());
        }
        let nonce = self.relay.session_nonce();
        let mut message = pb::GnssGga {
            relay_nonce: nonce,
            target_epoch: status.target_epoch,
            target_source_id: 10 + status.target_source as u32,
            target_uid: status.uid,
            source_epoch: status.source_epoch,
            configuration_sequence: status.configuration_sequence,
            ..pb::GnssGga::default()
        };
        if let Some((gga, itow, received)) = self.relay.gga(now) {
            if now >= received && now - received <= 1_500_000 {
                message.pvt_valid = true;
                message.pvt_itow_ms = itow;
                message.pvt_received_tick_us = received;
                message.pvt_receive_age_ms = ((now - received) / 1000) as u32;
                message.gga = Bytes::new(gga).map_err(runtime::Error::Payload)?;
            }
        }
        let result = self.queue_message(&message, Priority::Telemetry, Completion::Ordinary, now);
        if result.is_ok() {
            self.last_gga_valid = message.pvt_valid;
        }
        result
    }
}

#[derive(Clone, Copy)]
struct AckRoute {
    nonce: [u8; 16],
    epoch: u32,
    id: u32,
}

#[cfg(test)]
mod tests {
    use super::*;
    fn app() -> Collector {
        Collector::new(
            Identity {
                boot_nonce: BootNonce::new([3; 16]),
                device_uid: [2; 12],
            },
            0,
        )
    }
    fn host<M: WireMessage>(app: &mut Collector, nonce: [u8; 16], id: u32, message: &M, now: u64) {
        let frame = TxFrame::message(nonce, id, now, message, Completion::Ordinary).unwrap();
        for &byte in frame.bytes() {
            app.feed_host(byte, now)
        }
    }
    struct Capture {
        data: [u8; 774],
        len: usize,
        header: envelope::Header,
    }
    fn take(c: &mut Collector, now: u64) -> Option<Capture> {
        let mut captured = None;
        c.service_tx(now, |active| {
            let mut data = [0; 774];
            let bytes = active.bytes();
            data[..bytes.len()].copy_from_slice(bytes);
            captured = Some(Capture {
                data,
                len: bytes.len(),
                header: active.header(),
            });
            while !active.all_submitted() {
                active.pump(|_| true);
            }
            None
        })
        .unwrap();
        captured
    }
    fn complete(c: &mut Collector, success: bool, now: u64) {
        c.service_tx(now, |active| {
            if success {
                active.completion(true, now)
            } else {
                Some(TxOutcome::aborted(now))
            }
        })
        .unwrap();
    }
    #[test]
    fn physical_uart_simulation_preserves_rates_and_session_barrier() {
        let mut c = app();
        let mut counts = [0u32; 256];
        let mut active: Option<(Capture, u64)> = None;
        for now in (0..2_000_000u64).step_by(50) {
            if active.as_ref().is_some_and(|(_, done)| now >= *done) {
                let (frame, _) = active.take().unwrap();
                counts[frame.header.kind as usize] += 1;
                complete(&mut c, true, now);
            }
            c.poll(now);
            if active.is_none() {
                if let Some(frame) = take(&mut c, now) {
                    let done =
                        now + (frame.len as u64 * 10_000_000).div_ceil(runtime::UART_BAUD as u64);
                    active = Some((frame, done));
                }
            }
        }
        assert_eq!(counts[17], 200);
        assert_eq!(counts[19], 20);
        assert_eq!(counts[18], 40);
        assert_eq!(counts[16], 20);
        assert_eq!(counts[12], 40);
        assert_eq!(counts[1], 2);
        assert_eq!(c.tx.stats.full, 0);
        assert_eq!(c.tx.stats.rate, 0);
        assert_eq!(c.tx.stats.expired, 0);
        assert_eq!(c.stats.report_invalid, 0);
        assert!(!c.session.barrier_pending);
        assert_eq!(c.schedule[0].skipped, 0);
    }
    #[test]
    fn relay_status_defers_with_bounded_retry_without_advancing_source() {
        let mut c = app();
        c.schedule = core::array::from_fn(|_| Periodic::new(u64::MAX, 1));
        for _ in 0..3 {
            c.queue_message(
                &pb::RawImu {
                    source_id: 20,
                    ..pb::RawImu::default()
                },
                Priority::Telemetry,
                Completion::Ordinary,
                0,
            )
            .unwrap();
        }
        c.attempt_periodic(12, 0);
        assert_eq!(c.status_source, 0);
        assert_eq!(c.relay_retry[0], Some(5_000));
        c.tx.clear_pending();
        c.poll(4_999);
        assert_eq!(c.tx.pending(), 0);
        c.poll(5_000);
        assert_eq!(c.tx.pending(), 1);
        assert_eq!(c.status_source, 1);
        assert_eq!(c.relay_retry[0], None);
    }
    #[test]
    fn invalid_pvt_sends_gga_revocation_before_next_period() {
        let mut c = app();
        c.schedule = core::array::from_fn(|_| Periodic::new(u64::MAX, 1));
        for (i, r) in c.relay.receiver.iter_mut().enumerate() {
            r.proof_valid = true;
            r.verified_us = 10_000;
            r.baud = 115200;
            r.receiver_uart = 1;
            r.source_epoch = 1;
            r.ubx_input = true;
            r.ubx_output = true;
            r.rtcm_input = i == 0;
            r.moving_output = i == 0;
            r.moving_rate = if i == 0 { 1 } else { 0 };
        }
        let epoch = c.relay.status(10_000).target_epoch;
        assert_eq!(c.relay.open([7; 16], epoch, 10_000), Reason::Ok);
        c.relay.receiver[0].pvt_valid = true;
        c.relay.receiver[0].pvt_received_us = 10_000;
        let gga = b"$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n";
        c.relay.receiver[0].gga[..gga.len()].copy_from_slice(gga);
        c.relay.receiver[0].gga_length = gga.len();
        c.report_gga(10_000).unwrap();
        assert!(c.last_gga_valid);
        c.tx.clear_pending();
        c.relay.receiver[0].pvt_valid = false;
        c.poll(11_000);
        let frame = take(&mut c, 11_000).unwrap();
        assert_eq!(frame.header.kind, 246);
        let mut raw = [0; envelope::RAW_CAPACITY];
        let decoded = envelope::decode(&frame.data[..frame.len - 1], &mut raw).unwrap();
        let message = pb::GnssGga::decode(decoded.payload).unwrap();
        assert!(!message.pvt_valid);
        assert!(message.gga.is_empty());
        assert!(!c.last_gga_valid);
    }
    #[test]
    fn boot_command_requires_crc_current_boot_and_exact_physical_ack() {
        let mut c = app();
        let request = pb::BootEnterReq {
            request_nonce: [9; 16],
        };
        host(&mut c, [8; 16], 7, &request, 1000);
        c.poll(1000);
        let frame = take(&mut c, 1000).unwrap();
        assert_ne!(frame.header.kind, 250);
        complete(&mut c, true, 1000);
        assert!(!c.take_reset());
        host(&mut c, [3; 16], 8, &request, 2000);
        c.poll(2000);
        let ack = take(&mut c, 2000).unwrap();
        assert_eq!(ack.header.kind, 250);
        assert_eq!(ack.header.attempt_sequence, 8);
        assert!(!c.take_reset());
        complete(&mut c, true, 2500);
        assert!(c.take_reset());
        assert!(!c.take_reset());
        host(&mut c, [3; 16], 9, &request, 3000);
        assert!(c.boot.pending_ack(3).is_none());
    }
    #[test]
    fn probe_m3_is_queue_head_and_seed_waits_for_tc() {
        let mut c = app();
        c.session.tx_completed(1);
        c.session.tx_completed(12);
        host(&mut c, [7; 16], 11, &pb::ProbeReq::default(), 1_000_000);
        assert!(c
            .session
            .seed_take([3; 16], 11, [7; 16], 1_005_000, 1, 0)
            .is_none());
        let reply = take(&mut c, 1_005_000).unwrap();
        let mut raw = [0; envelope::RAW_CAPACITY];
        let frame = envelope::decode(&reply.data[..reply.len - 1], &mut raw).unwrap();
        assert_eq!(frame.header.kind, 241);
        assert_eq!(frame.header.attempt_sequence, 11);
        let message = pb::ProbeReply::decode(frame.payload).unwrap();
        assert_eq!(message.m2_tick_us, 1_000_000);
        assert_eq!(message.m3_delta_us, 5000);
        complete(&mut c, true, 1_007_000);
        assert!(c
            .session
            .seed_take([3; 16], 11, [7; 16], 1_008_000, 1, 0)
            .is_some());
        assert!(c
            .session
            .seed_take([3; 16], 11, [7; 16], 1_008_001, 1, 0)
            .is_none());
    }
    #[test]
    fn host_serial_loss_discards_partial_request() {
        let mut c = app();
        let request = pb::BootEnterReq {
            request_nonce: [9; 16],
        };
        let f = TxFrame::message([3; 16], 1, 0, &request, Completion::Ordinary).unwrap();
        for &b in &f.bytes()[..20] {
            c.feed_host(b, 0);
        }
        c.discontinuity(Input::Host, 1);
        for &b in &f.bytes()[20..] {
            c.feed_host(b, 1);
        }
        assert!(c.boot.pending_ack(0).is_none());
        host(&mut c, [3; 16], 2, &request, 2);
        assert!(c.boot.pending_ack(0).is_some());
    }
}
