#![no_std]
#![forbid(unsafe_code)]
#![no_main]

use cortex_m_rt::entry;
use h743_collector::gnss::Receiver;
use h743_collector::runtime::TxOutcome;
use h743_collector::{Collector, GnssTx, Identity, Input, PpsCapture};
use h743_platform::runtime::{Board, Port, TxPort};
use h743_protocol::BootNonce;

struct PendingGnss {
    frame: GnssTx,
    cursor: usize,
}

#[entry]
fn main() -> ! {
    let mut board = match Board::new() {
        Ok(b) => b,
        Err(_) => h743_platform::boot::reset_to_boot(),
    };
    let boot = board.boot_nonce();
    let identity = Identity {
        boot_nonce: boot.and_then(BootNonce::new),
        device_uid: board.device_uid(),
    };
    let mut collector = Collector::new(identity, board.now_us());
    collector.start_adc_timeline(board.adc_origin_us());
    let mut rx = [0u8; 128];
    let mut adc = [0u16; 1024];
    let mut gnss_tx = None;
    loop {
        let loop_started = board.now_us();
        for port in [Port::Host, Port::GnssA, Port::GnssB, Port::Imu] {
            let now = board.now_us();
            let input = match port {
                Port::Host => Input::Host,
                Port::GnssA => Input::Gnss(Receiver::A),
                Port::GnssB => Input::Gnss(Receiver::B),
                Port::Imu => Input::Imu,
            };
            match board.read(port, &mut rx) {
                Ok(n) => {
                    for &byte in &rx[..n] {
                        let now = board.now_us();
                        match port {
                            Port::Host => collector.feed_host(byte, now),
                            Port::GnssA => collector.feed_gnss(Receiver::A, byte, now),
                            Port::GnssB => collector.feed_gnss(Receiver::B, byte, now),
                            Port::Imu => collector.feed_imu(byte, now),
                        }
                    }
                }
                Err(_) => collector.discontinuity(input, now),
            }
        }
        let now = board.now_us();
        if let Some(sample) = board.poll_power_sample(now) {
            collector.power_completed(sample, board.now_us());
        }
        if collector.take_power_request() {
            let result = board.start_power_sample(board.now_us());
            collector.power_started(result, board.now_us());
        }
        if let Some(block) = board.adc(&mut adc)
            && (block.missed || collector.feed_adc(&adc, block.received_us).is_err())
        {
            collector.discontinuity(Input::Wheel, block.received_us);
            match board.restart_adc() {
                Ok(origin) => collector.start_adc_timeline(origin),
                Err(_) => board.reset_to_boot(),
            }
        }
        if let Some(pps) = board.pps() {
            collector.pps(PpsCapture {
                sequence: pps.sequence,
                edge_us: pps.edge_us,
                irq_delay_us: pps.irq_delay_us,
                overcapture: pps.overcapture,
            });
        }
        let now = board.now_us();
        collector.poll(now);
        if collector
            .service_tx(now, |active| {
                active.pump(|byte| board.try_write(TxPort::Host, byte));
                if let Some(completed) =
                    active.completion(board.tx_complete(TxPort::Host), board.now_us())
                {
                    Some(completed)
                } else if active.timed_out(board.now_us()) {
                    board.abort_tx(TxPort::Host);
                    Some(TxOutcome::aborted(board.now_us()))
                } else {
                    None
                }
            })
            .is_err()
        {
            board.reset_to_boot()
        }
        if gnss_tx.is_none() {
            gnss_tx = collector
                .take_gnss_tx(now)
                .map(|frame| PendingGnss { frame, cursor: 0 });
        }
        if let Some(active) = gnss_tx.as_mut() {
            let frame = &active.frame;
            let port = match frame.source() {
                Receiver::A => TxPort::GnssA,
                Receiver::B => TxPort::GnssB,
            };
            for _ in 0..64 {
                if active.cursor == frame.bytes().len()
                    || !board.try_write(port, frame.bytes()[active.cursor])
                {
                    break;
                }
                active.cursor += 1;
            }
            let ok = active.cursor == frame.bytes().len() && board.tx_complete(port);
            if ok || now >= frame.deadline_us() {
                if !ok {
                    board.abort_tx(port);
                }
                let active = gnss_tx.take().unwrap();
                collector.gnss_tx_completed(active.frame, ok, board.now_us());
            }
        }
        if collector.take_reset() {
            board.reset_to_boot()
        }
        collector.stats.max_loop_us = collector.stats.max_loop_us.max(
            board
                .now_us()
                .wrapping_sub(loop_started)
                .min(u32::MAX as u64) as u32,
        );
        board.feed_watchdog();
    }
}

#[panic_handler]
fn panic(_: &core::panic::PanicInfo) -> ! {
    h743_platform::boot::reset_to_boot()
}
