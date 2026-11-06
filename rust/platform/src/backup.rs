//! Decode only backup-domain settings the pinned HAL can preserve exactly.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct LowSpeed {
    pub rtc_source: u8,
    pub lse: Option<Lse>,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lse {
    pub bypass: bool,
    pub drive: u8,
}
pub fn decode(bdcr: u32) -> Option<LowSpeed> {
    let rtc = ((bdcr >> 8) & 3) as u8;
    let enabled = bdcr & (1 << 15) != 0;
    let lse_on = bdcr & 1 != 0;
    let bypass = bdcr & 4 != 0;
    if rtc > 2
        || enabled != (rtc != 0)
        || (rtc == 1 && !lse_on)
        || (!lse_on && bypass)
        || bdcr & (1 << 16) != 0
    {
        return None;
    }
    Some(LowSpeed {
        rtc_source: rtc,
        lse: lse_on.then_some(Lse {
            bypass,
            drive: ((bdcr >> 3) & 3) as u8,
        }),
    })
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn legacy_lse_without_rtc_is_preserved() {
        assert_eq!(
            decode(3),
            Some(LowSpeed {
                rtc_source: 0,
                lse: Some(Lse {
                    bypass: false,
                    drive: 0
                })
            })
        );
    }
    #[test]
    fn typed_hal_supported_backup_modes() {
        for drive in 0..4 {
            let d = decode(1 | (drive << 3) | (1 << 8) | (1 << 15)).unwrap();
            assert_eq!(d.lse.unwrap().drive, drive as u8);
            assert_eq!(d.rtc_source, 1);
        }
        assert_eq!(decode((2 << 8) | (1 << 15)).unwrap().rtc_source, 2);
        assert_eq!(decode(0).unwrap().lse, None);
    }
    #[test]
    fn unrepresentable_state_is_rejected_without_reset() {
        for x in [
            3 << 8,
            (2 << 8),
            (1 << 15),
            4,
            (1 << 8) | (1 << 15),
            1 << 16,
        ] {
            assert!(decode(x).is_none(), "{x:#x}");
        }
    }
}
