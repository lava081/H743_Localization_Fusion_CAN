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
