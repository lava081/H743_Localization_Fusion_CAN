#![no_std]
//! Single-owner maintenance loop; flash and architecture operations live in platform.
use h743_boot_contract::*;
pub const INVALID_A_FRAME: [u8; 24] = [
    0x48, 0x37, 0x42, 0x4c, 1, 0xf0, 1, 11, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0xbb, 0xaa, 0x84,
    0x83,
];
fn service_event(h: &mut impl Hardware, event: &mut Option<usize>) {
    if let Some(offset) = *event {
        if offset < INVALID_A_FRAME.len() {
            if h.uart_try_write(INVALID_A_FRAME[offset]) {
                *event = Some(offset + 1);
            }
        } else if h.uart_tx_complete() {
            *event = None;
        }
    }
}
fn finish_event(h: &mut impl Hardware, event: &mut Option<usize>) -> bool {
    let began = h.now_ms();
    while event.is_some() {
        service_event(h, event);
        h.watchdog_feed();
        if h.now_ms().wrapping_sub(began) >= 100 {
            return false;
        }
        h.idle();
    }
    true
}
pub fn run(h: &mut impl Hardware) -> ! {
    let layout = h.layout_supported();
    let session = h.session();
    let writable = layout && session.is_some_and(|v| v != 0);
    let mut requested = h.boot_requested();
    let mut core = Core::new(session.unwrap_or(1));
    let mut parser = Parser::new();
    let mut tx = [0; MAX_FRAME];
    let mut entered = h.now_ms();
    let mut last = entered;
    let mut retry = entered.wrapping_sub(50);
    let mut failure = entered;
    let mut checked: Option<bool> = None;
    let mut failed = false;
    let mut event: Option<usize> = None;
    loop {
        h.watchdog_feed();
        let now = h.now_ms();
        service_event(h, &mut event);
        if let Some(byte) = h.uart_read() {
            match byte {
                Err(()) => parser.reset(),
                Ok(byte) => match parser.feed(byte) {
                    Parse::BadCrc if writable && now.wrapping_sub(retry) >= 50 => {
                        let p = core.retry();
                        if let Some(n) = p.encode(&mut tx) {
                            if finish_event(h, &mut event) {
                                h.uart_write(&tx[..n]);
                            }
                        }
                        retry = h.now_ms();
                    }
                    Parse::Packet(q) => {
                        let r = if !writable && q.opcode != INFO {
                            let mut p = Packet::new(q.opcode | 0x80);
                            p.slot = q.slot;
                            p.sequence = q.sequence;
                            p.session = core.session;
                            p.status = Status::Flash as u8;
                            p
                        } else {
                            core.handle(h, &q)
                        };
                        if r.status == 0 && matches!(q.opcode, BEGIN | COMMIT | ABORT) {
                            checked = None;
                            failed = false
                        }
                        last = h.now_ms();
                        if let Some(n) = r.encode(&mut tx) {
                            if finish_event(h, &mut event) {
                                let tc = h.uart_write(&tx[..n]);
                                if let Some(slot) = core.run_after_tc(&q, &r, tc) {
                                    h.jump(slot)
                                }
                            }
                        }
                    }
                    _ => {}
                },
            }
        }
        let now = h.now_ms();
        if core.default_due(requested, entered, last, now) {
            let valid = *checked.get_or_insert_with(|| layout && image_valid(h, Slot::A));
            if valid {
                h.jump(Slot::A)
            }
            failed = true;
            entered = now;
            last = now;
            requested = false;
            core.default_rejected();
        }
        if failed
            && !core.claimed
            && core.selected().is_none()
            && event.is_none()
            && now.wrapping_sub(failure) >= 1000
        {
            event = Some(0);
            failure = now;
        }
        h.idle();
    }
}
