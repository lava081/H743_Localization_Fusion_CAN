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
