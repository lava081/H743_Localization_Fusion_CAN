//! RX flag ownership shared by the production USART helper and host tests.
pub(super) const fn rx_clear_mask(isr: u32) -> u32 {
    isr & 0x1f
}
#[cfg(test)]
mod tests {
    use super::*;
    const TC: u32 = 1 << 6;
    #[test]
    fn clears_only_rx_owned_bits() {
        assert_eq!(rx_clear_mask(u32::MAX), 0x1f);
        for bit in 0..32 {
            assert_eq!(rx_clear_mask(1 << bit), if bit < 5 { 1 << bit } else { 0 });
        }
    }
    #[test]
    fn old_full_isr_clear_loses_completed_tx() {
        let isr = TC | 0x10;
        let old_remaining = isr & !isr;
        assert_eq!(old_remaining & TC, 0);
        let fixed_remaining = isr & !rx_clear_mask(isr);
        assert_ne!(fixed_remaining & TC, 0);
    }
    #[test]
    fn tc_before_during_and_after_rx_poll_is_preserved() {
        for snapshot in [0, TC, TC | 0x1f] {
            for tc_arrived_after_snapshot in [false, true] {
                let hardware = snapshot | if tc_arrived_after_snapshot { TC } else { 0 };
                let after = hardware & !rx_clear_mask(snapshot);
                assert_eq!(after & TC, hardware & TC);
            }
        }
    }
    #[test]
    fn simultaneous_rx_errors_and_idle_leave_tc_for_tx_owner() {
        let isr = TC | 0x1f;
        let after = isr & !rx_clear_mask(isr);
        assert_eq!(after, TC);
    }
}
