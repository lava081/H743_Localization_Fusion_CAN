#![no_std]
//! Temporary APP_B. Experiments must return within 50us; maintenance always runs.
use h743_boot_contract::{
    runtime::{BootAck, BootEnter, ACK_KIND, ENTER_KIND},
    AppHardware,
};
use h743_protocol::{
    envelope::{self, Header, Stream},
    protobuf::{Bytes, Message},
    BootEnterAck, BootEnterReq, GnssConfigAudit, Hello,
};
/// A bounded experiment updates its HELLO identity and optionally reports an
/// existing, semantically unchanged GNSS RAM audit through the sole host TX.
pub struct ExperimentReport {
    pub build: Bytes<63>,
    pub audit: Option<GnssConfigAudit>,
}
pub const UART_BAUD: u32 = 460800;
pub const BUILD: &str = match option_env!("H743_BUILD_APP_B") {
    Some(value) => value,
    None => "h743-rust-app-b-v1",
};
pub const HOOK_BUDGET_US: u64 = 50;
pub const RX_GAP_BUDGET_US: u64 = 100;
const TX_BYTES: usize = 160;
const TX_TTL_US: u64 = 200000;
struct Tx {
    bytes: [u8; TX_BYTES],
    length: usize,
    offset: usize,
    began: u64,
    ack: Option<BootAck>,
}
impl Tx {
    const fn new() -> Self {
        Self {
            bytes: [0; TX_BYTES],
            length: 0,
            offset: 0,
            began: 0,
            ack: None,
        }
    }
    fn idle(&self) -> bool {
        self.length == 0
    }
    fn enqueue<M: Message>(
        &mut self,
        header: Header,
        msg: &M,
        ack: Option<BootAck>,
        now: u64,
    ) -> bool {
        if !self.idle() {
            return false;
        }
        let mut p = [0; 128];
        let Ok(n) = msg.encode(&mut p) else {
            return false;
        };
        let Ok(n) = envelope::encode_bounded::<TX_BYTES>(header, &p[..n], &mut self.bytes) else {
            return false;
        };
        self.length = n;
        self.offset = 0;
        self.began = now;
        self.ack = ack;
        true
    }
    fn service(&mut self, h: &mut impl AppHardware, enter: &mut BootEnter, now: u64) {
        if self.idle() {
            return;
        }
        if now.wrapping_sub(self.began) >= TX_TTL_US {
            if let Some(ack) = self.ack {
                enter.completed(ack, (now / 1000) as u32, false)
            }
            self.length = 0;
            self.ack = None;
            return;
        }
        // At most 16 FIFO entries per pass: RX is serviced between passes.
        for _ in 0..16 {
            if self.offset == self.length {
                break;
            }
            if !h.uart_try_write(self.bytes[self.offset]) {
                break;
            }
            self.offset += 1;
        }
        if self.offset == self.length && h.uart_tx_complete() {
            if let Some(ack) = self.ack {
                enter.completed(ack, (now / 1000) as u32, true)
            }
            self.length = 0;
            self.ack = None;
        }
    }
}
/// The hook may do one bounded experiment step. Never wait for an external device.
/// A completed/failed experiment must keep returning here, preserving Boot-return.
pub fn run(
    h: &mut impl AppHardware,
    mut experiment: impl FnMut(&mut dyn AppHardware) -> Option<ExperimentReport>,
) -> ! {
    let Some(boot) = h.boot_nonce().filter(|b| *b != [0; 16]) else {
        h.reset_to_boot()
    };
    let mut enter = BootEnter::new(boot);
    let mut rx = Stream::new(126);
    let mut tx = Tx::new();
    let mut sequence = 0u32;
    let mut audit_sequence = 0u32;
    let mut experiment_build = Bytes::new(BUILD.as_bytes()).unwrap();
    let mut pending_audit = None;
    let mut hello_at = h.now_us().wrapping_sub(1000000);
    let mut last_rx = h.now_us();
    let mut status = 0u32;
    let mut paused = false;
    loop {
        h.watchdog_feed();
        let now = h.now_us();
        if now.wrapping_sub(last_rx) > RX_GAP_BUDGET_US {
            status |= 2
        }
        last_rx = now;
        for _ in 0..32 {
            let Some(byte) = h.uart_read() else { break };
            match byte {
                Err(()) => {
                    rx.discontinuity();
                    status |= 1
                }
                Ok(b) => {
                    if let Ok(Some(frame)) = rx.feed(b) {
                        if frame.header.kind == ENTER_KIND {
                            if let Ok(req) = BootEnterReq::decode(frame.payload) {
                                enter.accept(
                                    frame.header.attempt_sequence,
                                    frame.header.boot_id,
                                    req.request_nonce,
                                    (now / 1000) as u32,
                                );
                            }
                        }
                    }
                }
            }
        }
        // Encoding maintenance frames and running a sensor step are separate
        // foreground batches. RX is serviced again before the next batch.
        let mut encoded = false;
        // Maintenance ACK has priority over the next periodic HELLO.
        if let Some(ack) = enter.pending_ack((now / 1000) as u32) {
            let p = BootEnterAck {
                request_nonce: ack.nonce,
                status: 0,
            };
            let header = Header {
                kind: ACK_KIND,
                boot_id: boot,
                attempt_sequence: ack.transaction_id,
                clock_us: 0,
            };
            if tx.enqueue(header, &p, Some(ack), now) {
                enter.mark_queued();
                encoded = true;
            }
        }
        if now.wrapping_sub(hello_at) >= 1000000 && tx.idle() {
            let p = Hello {
                boot_valid: true,
                device_uid: h.device_uid(),
                build: experiment_build,
                uart_baud: UART_BAUD,
                tick_hz: 1000000,
                capabilities: 0,
                clock_provenance: 0,
                init_status: status,
            };
            let header = Header {
                kind: Hello::KIND,
                boot_id: boot,
                attempt_sequence: sequence,
                clock_us: now,
            };
            if tx.enqueue(header, &p, None, now) {
                sequence = sequence.wrapping_add(1);
                hello_at = now;
                encoded = true;
            }
        }
        if tx.idle() {
            if let Some(audit) = pending_audit {
                let header = Header {
                    kind: GnssConfigAudit::KIND,
                    boot_id: boot,
                    attempt_sequence: audit_sequence,
                    clock_us: now,
                };
                if tx.enqueue(header, &audit, None, now) {
                    audit_sequence = audit_sequence.wrapping_add(1);
                    pending_audit = None;
                    encoded = true;
                }
            }
        }
        tx.service(h, &mut enter, now);
        if enter.take_reset() {
            h.reset_to_boot()
        }
        if !paused && !encoded {
            let began = h.now_us();
            if let Some(report) = experiment(h) {
                experiment_build = report.build;
                if report.audit.is_some() {
                    pending_audit = report.audit;
                }
            }
            if h.now_us().wrapping_sub(began) > HOOK_BUDGET_US {
                paused = true;
                status |= 4;
            }
        }
        h.idle();
    }
}
