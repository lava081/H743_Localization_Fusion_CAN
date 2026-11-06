//! Pure decisions shared by the timer/DMA interrupt boundary and host tests.

/// A pending rollover belongs to the capture only if CCR1 is in the new cycle.
pub fn capture_high(high: u32, update_pending: bool, captured: u32, now: u32) -> u32 {
    high.wrapping_add(u32::from(update_pending && captured <= now))
}

/// Return whether DMA is currently writing the indicated completed half.
pub fn half_is_active(remaining: u32, half: usize) -> bool {
    (remaining > 1024) == (half == 0)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn edge_before_and_after_overflow() {
        assert_eq!(capture_high(7, true, 0xffff_fffe, 3), 7);
        assert_eq!(capture_high(7, true, 1, 3), 8);
        assert_eq!(capture_high(7, false, 1, 3), 7);
        assert_eq!(capture_high(u32::MAX, true, 1, 3), 0);
    }
    #[test]
    fn circular_dma_read_only_in_completed_half() {
        assert!(half_is_active(2048, 0));
        assert!(!half_is_active(2048, 1));
        assert!(!half_is_active(1024, 0));
        assert!(half_is_active(1024, 1));
        assert!(!half_is_active(1, 0));
        assert!(half_is_active(1, 1));
    }
}
