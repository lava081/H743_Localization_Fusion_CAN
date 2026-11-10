//! Pure decisions shared by the timer/DMA interrupt boundary and host tests.

/// A pending rollover belongs to the capture only if CCR1 is in the new cycle.
pub fn capture_high(high: u32, update_pending: bool, captured: u32, now: u32) -> u32 {
    high.wrapping_add(u32::from(update_pending && captured <= now))
}

/// Return whether DMA is currently writing the indicated completed half.
pub fn half_is_active(remaining: u32, half: usize) -> bool {
    (remaining > 1024) == (half == 0)
}
