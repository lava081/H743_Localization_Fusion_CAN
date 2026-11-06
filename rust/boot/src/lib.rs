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
#[cfg(test)]
extern crate std;
#[cfg(test)]
mod tests {
    use super::*;
    use std::vec::Vec;
    struct Board {
        now: u32,
        stop: u32,
        tx: Vec<u8>,
        writes: usize,
        blocked_until: u32,
    }
    impl Flash for Board {
        fn read(&mut self, _: u32, out: &mut [u8]) -> Result<(), ()> {
            out.fill(255);
            Ok(())
        }
        fn erase_sector(&mut self, _: u32) -> Result<(), ()> {
            self.writes += 1;
            Ok(())
        }
        fn program_word(&mut self, _: u32, _: &[u8; 32]) -> Result<(), ()> {
            self.writes += 1;
            Ok(())
        }
    }
    impl Hardware for Board {
        fn now_ms(&mut self) -> u32 {
            self.now
        }
        fn uart_read(&mut self) -> Option<Result<u8, ()>> {
            None
        }
        fn uart_write(&mut self, b: &[u8]) -> bool {
            self.tx.extend_from_slice(b);
            true
        }
        fn uart_try_write(&mut self, b: u8) -> bool {
            if self.now < self.blocked_until {
                return false;
            }
            self.tx.push(b);
            true
        }
        fn uart_tx_complete(&mut self) -> bool {
            true
        }
        fn watchdog_feed(&mut self) {}
        fn layout_supported(&self) -> bool {
            true
        }
        fn session(&mut self) -> Option<u32> {
            Some(1)
        }
        fn boot_requested(&mut self) -> bool {
            false
        }
        fn jump(&mut self, _: Slot) -> ! {
            panic!("unexpected jump")
        }
        fn reset_to_boot(&mut self) -> ! {
            panic!("unexpected reset")
        }
        fn idle(&mut self) {
            self.now += 1;
            if self.now == self.stop {
                panic!("simulation complete")
            }
        }
    }
    #[test]
    fn failure_event_timeout_resumes_without_duplicating_prefix() {
        let mut board = Board {
            now: 0,
            stop: 5000,
            tx: INVALID_A_FRAME[..12].to_vec(),
            writes: 0,
            blocked_until: 150,
        };
        let mut event = Some(12);
        assert!(!finish_event(&mut board, &mut event));
        assert_eq!(event, Some(12));
        board.blocked_until = 0;
        assert!(finish_event(&mut board, &mut event));
        assert_eq!(event, None);
        assert_eq!(board.tx, INVALID_A_FRAME);
    }
    #[test]
    fn invalid_default_repeats_fixed_frame_without_flash_writes() {
        let mut board = Board {
            now: 0,
            stop: 5000,
            tx: Vec::new(),
            writes: 0,
            blocked_until: 0,
        };
        let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| run(&mut board)));
        assert_eq!(board.writes, 0);
        assert_eq!(board.tx.len(), 4 * INVALID_A_FRAME.len());
        for frame in board.tx.chunks_exact(24) {
            assert_eq!(frame, INVALID_A_FRAME)
        }
    }
}
