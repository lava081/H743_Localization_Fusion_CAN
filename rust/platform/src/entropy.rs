//! STM32H743 legacy RNG health sequence (RM0433), shared by all three images.
//! UID/timers are never substitutes for an unhealthy hardware RNG.
#[cfg(target_arch = "arm")]
use crate::board::{feed_watchdog, modify, read, write};
#[cfg(target_arch = "arm")]
const RNG: usize = 0x4802_1800;
const HEALTH: u32 = 0x66;

#[cfg(target_arch = "arm")]
pub fn generate(mut now_us: impl FnMut() -> u64) -> Option<[u8; 16]> {
    unsafe {
        // HSI48 is enabled/ready by the pinned HAL's RCC init.
        modify(0x5802_4454, 3 << 8, 0);
        modify(0x5802_44dc, 0, 1 << 6);
        modify(0x5802_4484, 0, 1 << 6);
        modify(0x5802_4484, 1 << 6, 0);
        if read(0x5802_4400) & (1 << 13) == 0
            || read(0x5802_4454) & (3 << 8) != 0
            || read(0x5802_44dc) & (1 << 6) == 0
        {
            return None;
        }
        write(RNG, 4);
    }
    let result = collect(&mut Hardware {
        now_us: &mut now_us,
    });
    unsafe { write(RNG, 0) };
    result
}
trait Io {
    fn now(&mut self) -> u64;
    fn status(&mut self) -> u32;
    fn data(&mut self) -> u32;
    fn clear(&mut self, value: u32);
    fn feed(&mut self);
}
#[cfg(target_arch = "arm")]
struct Hardware<'a, F> {
    now_us: &'a mut F,
}
#[cfg(target_arch = "arm")]
impl<F: FnMut() -> u64> Io for Hardware<'_, F> {
    fn now(&mut self) -> u64 {
        (self.now_us)()
    }
    fn status(&mut self) -> u32 {
        unsafe { read(RNG + 4) }
    }
    fn data(&mut self) -> u32 {
        unsafe { read(RNG + 8) }
    }
    fn clear(&mut self, value: u32) {
        unsafe { write(RNG + 4, value) }
    }
    fn feed(&mut self) {
        feed_watchdog()
    }
}
fn collect(io: &mut impl Io) -> Option<[u8; 16]> {
    let start = io.now();
    let mut out = [0; 16];
    let mut word = 0;
    let mut previous = 0;
    let mut seed_recoveries = 0;
    let mut clock_recoveries = 0;
    let mut waiting_seed = false;
    for _ in 0..1_000_000 {
        io.feed();
        if io.now().wrapping_sub(start) >= 20_000 {
            return None;
        }
        let status = io.status();
        if status & 2 != 0 {
            return None;
        }
        if waiting_seed {
            if status & 0x40 != 0 {
                waiting_seed = false;
            } else if status & 4 != 0 {
                continue;
            } else {
                waiting_seed = false;
            }
        }
        if status & 0x44 != 0 {
            if seed_recoveries == 2 {
                return None;
            }
            seed_recoveries += 1;
            // The H743 legacy pipeline requires exactly twelve DR reads,
            // including zero reads, after clearing SEIS; these are not samples.
            io.clear(0x20);
            for _ in 0..12 {
                let _ = io.data();
            }
            waiting_seed = true;
            word = 0;
            previous = 0;
            out.fill(0);
            continue;
        }
        if status & 0x20 != 0 {
            if clock_recoveries == 2 {
                return None;
            }
            clock_recoveries += 1;
            io.clear(0x40);
            word = 0;
            previous = 0;
            out.fill(0);
            continue;
        }
        if status & 1 == 0 {
            continue;
        }
        let value = io.data();
        if io.status() & HEALTH != 0 {
            word = 0;
            previous = 0;
            out.fill(0);
            continue;
        }
        if value == 0 || (word != 0 && value == previous) {
            return None;
        }
        previous = value;
        if word != 0 {
            out[(word - 1) * 4..word * 4].copy_from_slice(&value.to_le_bytes())
        }
        word += 1;
        if word == 5 {
            return Some(out);
        }
    }
    None
}

#[cfg(test)]
mod tests {
    use super::*;
    struct Model {
        words: [u32; 32],
        used: usize,
        time: u64,
        seed: bool,
        wait: u8,
        clears: u8,
    }
    impl Model {
        fn new() -> Self {
            Self {
                words: core::array::from_fn(|i| i as u32 + 1),
                used: 0,
                time: 0,
                seed: false,
                wait: 0,
                clears: 0,
            }
        }
    }
    impl Io for Model {
        fn now(&mut self) -> u64 {
            self.time += 1;
            self.time
        }
        fn status(&mut self) -> u32 {
            if self.seed {
                return 0x44;
            }
            if self.wait > 0 {
                self.wait -= 1;
                return 4;
            }
            1
        }
        fn data(&mut self) -> u32 {
            let word = self.words[self.used];
            self.used += 1;
            word
        }
        fn clear(&mut self, _: u32) {
            self.seed = false;
            self.wait = 3;
            self.clears += 1
        }
        fn feed(&mut self) {}
    }
    #[test]
    fn discards_startup_word_then_keeps_four_independent_words() {
        let mut m = Model::new();
        let out = collect(&mut m).unwrap();
        assert_eq!(m.used, 5);
        assert_eq!(&out[..4], &2u32.to_le_bytes());
        assert_eq!(&out[12..], &5u32.to_le_bytes());
    }
    #[test]
    fn rejects_zero_and_repeated_words() {
        let mut m = Model::new();
        m.words[2] = 0;
        assert_eq!(collect(&mut m), None);
        let mut m = Model::new();
        m.words[1] = m.words[0];
        assert_eq!(collect(&mut m), None);
    }
    #[test]
    fn seed_recovery_discards_exactly_twelve_and_waits_for_pipeline() {
        let mut m = Model::new();
        m.seed = true;
        let out = collect(&mut m).unwrap();
        assert_eq!(m.clears, 1);
        assert_eq!(m.used, 17);
        assert_eq!(&out[..4], &14u32.to_le_bytes());
    }
}
