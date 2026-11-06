//! Frozen production C behavior. See provenance.txt and fixture header SHA256.
//! Test replay uses only Rust and immutable evidence, without host allocation.
use super::{Decoder, Support, TimeRef};
fn hash(digest: &mut u64, value: u64) {
    for byte in value.to_le_bytes() {
        *digest = (*digest ^ byte as u64).wrapping_mul(0x100000001b3);
    }
}
#[test]
fn frozen_time_reference_matches_all_c_fields() {
    let mut s = TimeRef::new(0);
    let mut count = 0;
    for (index, line) in include_str!("reference.fixture").lines().enumerate() {
        if line.starts_with('#') {
            continue;
        }
        let (command, expected) = line.split_once('|').unwrap();
        let mut fields = command.split_whitespace();
        let op = fields.next().unwrap();
        let mut v = [0u64; 10];
        for (i, x) in fields.enumerate() {
            v[i] = x.parse().unwrap();
        }
        let result = match op {
            "I" => {
                s = TimeRef::new(v[0] as u32);
                false
            }
            "S" => {
                s.support(
                    v[0],
                    Some(Support {
                        counter_epoch: v[1] as u32,
                        source_epoch: v[2] as u32,
                        config_epoch: v[3] as u32,
                        expires_tick_us: v[4],
                        tai_minus_utc_s: v[5] as i32,
                        qualified: v[6] != 0,
                        leap_state: v[7] as i16,
                    }),
                );
                false
            }
            "N" => {
                s.support(v[0], None);
                false
            }
            "P" => s.pps(v[0], v[1] as u32, v[2] != 0),
            "E" => {
                s.expire(v[0]);
                false
            }
            "C" => s.coarse_seed(
                v[0],
                v[1],
                v[2] as i64,
                v[3],
                v[4] as u32,
                v[5] as u32,
                v[6] as u32,
            ),
            "L" => s.label_next(
                v[0],
                v[1] as i64,
                v[2] as u32,
                v[3],
                v[4],
                v[5] as i32,
                v[6] as i16,
                v[7] as i32,
                v[8] != 0,
            ),
            "V" => {
                s.invalidate(v[0] as u32);
                false
            }
            _ => panic!("unknown frozen command"),
        };
        let mut digest = 0xcbf29ce484222325;
        hash(&mut digest, result as u64);
        hash(&mut digest, s.state as u64);
        hash(&mut digest, s.pps_seen as u64);
        hash(&mut digest, s.pending as u64);
        hash(&mut digest, s.streak as u64);
        hash(&mut digest, s.integer_contract_verified as u64);
        hash(&mut digest, s.tai_valid as u64);
        hash(&mut digest, s.utc_valid as u64);
        hash(&mut digest, s.uncertainty_known as u64);
        hash(&mut digest, s.rate_bound_known as u64);
        hash(&mut digest, s.qerr_valid as u64);
        hash(&mut digest, s.anchors_used as u64);
        hash(&mut digest, s.utc_available as u64);
        hash(&mut digest, s.support_seen as u64);
        hash(&mut digest, s.support_qualified as u64);
        hash(&mut digest, s.captures_used as u64);
        hash(&mut digest, s.seed_seen as u64);
        hash(&mut digest, s.counter_epoch as u64);
        hash(&mut digest, s.reference_epoch as u64);
        hash(&mut digest, s.mapping_epoch as u64);
        hash(&mut digest, s.source_epoch as u64);
        hash(&mut digest, s.config_epoch as u64);
        hash(&mut digest, s.reason_flags as u64);
        hash(&mut digest, s.pps_sequence as u64);
        hash(&mut digest, s.rate_error_ppb as u64);
        hash(&mut digest, s.map_sequence);
        hash(&mut digest, s.last_edge_us);
        hash(&mut digest, s.pending_received_us);
        hash(&mut digest, s.timegps_sequence);
        hash(&mut digest, s.timtp_sequence);
        hash(&mut digest, s.uncertainty_ns);
        hash(&mut digest, s.support_expires_tick_us);
        hash(&mut digest, s.seed_highwater_us);
        hash(&mut digest, s.pending_tai_ns as u64);
        hash(&mut digest, s.anchor_tai_ns as u64);
        hash(&mut digest, s.anchor_tick_us);
        hash(&mut digest, s.period_us);
        hash(&mut digest, s.tai_minus_utc_s as u64);
        hash(&mut digest, s.raw_qerr_ps as u64);
        hash(&mut digest, s.leap_state as u64);
        for capture in s.captures {
            hash(&mut digest, capture);
        }
        for anchor in s.anchors {
            hash(&mut digest, anchor.tick_us);
            hash(&mut digest, anchor.tai_ns as u64);
        }
        assert_eq!(
            digest,
            u64::from_str_radix(expected, 16).unwrap(),
            "reference.fixture line {}",
            index + 1
        );
        count += 1;
    }
    assert_eq!(count, 14400);
}
#[test]
fn frozen_gnss_cohort_matches_all_c_fields() {
    let mut s = Decoder::default();
    let mut count = 0;
    for (index, line) in include_str!("decoder.fixture").lines().enumerate() {
        if line.starts_with('#') {
            continue;
        }
        let (command, expected) = line.split_once('|').unwrap();
        let mut f = command.split_whitespace();
        match f.next().unwrap() {
            "I" => s = Decoder::default(),
            "O" => {
                let class = f.next().unwrap().parse().unwrap();
                let id = f.next().unwrap().parse().unwrap();
                let rx = f.next().unwrap().parse().unwrap();
                let valid = f.next().unwrap() == "1";
                let epoch = f.next().unwrap().parse().unwrap();
                let hex = f.next().unwrap().as_bytes();
                let mut payload = [0u8; 256];
                for (i, b) in hex.chunks_exact(2).enumerate() {
                    payload[i] = u8::from_str_radix(core::str::from_utf8(b).unwrap(), 16).unwrap();
                }
                s.observe(class, id, &payload[..hex.len() / 2], rx, valid, epoch, None);
            }
            _ => panic!("unknown frozen command"),
        };
        let mut digest = 0xcbf29ce484222325;
        hash(&mut digest, s.source_epoch as u64);
        hash(&mut digest, s.tow_ms as u64);
        hash(&mut digest, s.pvt_tow_ms as u64);
        hash(&mut digest, s.accuracy_ns as u64);
        hash(&mut digest, s.week as u64);
        hash(&mut digest, s.fraction_ns as u64);
        hash(&mut digest, s.gps_minus_utc as u64);
        hash(&mut digest, s.gps_tai_ns as u64);
        hash(&mut digest, s.pvt_utc_ns as u64);
        hash(&mut digest, s.gps_sequence);
        hash(&mut digest, s.tp_sequence);
        hash(&mut digest, s.gps_received_us);
        hash(&mut digest, s.pvt_received_us);
        hash(&mut digest, s.leap_received_us);
        hash(&mut digest, s.gps_valid as u64);
        hash(&mut digest, s.leap_offset_valid as u64);
        hash(&mut digest, s.pvt_utc_valid as u64);
        hash(&mut digest, s.ls_valid as u64);
        hash(&mut digest, s.ls_event_valid as u64);
        hash(&mut digest, s.leap_state as u64);
        hash(&mut digest, s.leap_event_seconds as u64);
        hash(&mut digest, s.current_ls as u64);
        hash(&mut digest, s.rejected);
        hash(&mut digest, s.duplicates);
        hash(&mut digest, s.tp_received_us);
        hash(&mut digest, s.have_tp as u64);
        hash(&mut digest, s.tp_bound as u64);
        hash(&mut digest, s.tp_bound_gps_sequence);
        hash(&mut digest, s.support_expires_us);
        hash(&mut digest, s.support_tai_minus_utc as u64);
        hash(&mut digest, s.support_valid as u64);
        hash(&mut digest, s.ls_seen as u64);
        hash(&mut digest, s.ls_tow_ms as u64);
        hash(&mut digest, s.ls_raw_received_us);
        hash(&mut digest, s.ls_candidate_received_us);
        hash(&mut digest, s.ls_raw_tow_ms as u64);
        hash(&mut digest, s.ls_raw_count as u64);
        hash(&mut digest, s.ls_resync_count as u64);
        hash(&mut digest, s.ls_candidate_tow_ms as u64);
        hash(&mut digest, s.ls_candidate_current_ls as u64);
        hash(&mut digest, s.ls_candidate_event_seconds as u64);
        hash(&mut digest, s.ls_raw_version as u64);
        hash(&mut digest, s.ls_raw_valid_flags as u64);
        hash(&mut digest, s.ls_raw_current_ls as u64);
        hash(&mut digest, s.ls_raw_change as u64);
        hash(&mut digest, s.ls_raw_disposition as u64);
        hash(&mut digest, s.ls_candidate_seen as u64);
        hash(&mut digest, s.ls_resync_pending as u64);
        hash(&mut digest, s.ls_reference_qualified as u64);
        for byte in s.tp_payload {
            hash(&mut digest, byte as u64);
        }
        assert_eq!(
            digest,
            u64::from_str_radix(expected, 16).unwrap(),
            "decoder.fixture line {}",
            index + 1
        );
        count += 1;
    }
    assert_eq!(count, 12071);
}
