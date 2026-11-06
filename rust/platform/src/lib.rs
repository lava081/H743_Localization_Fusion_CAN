#![no_std]
#![deny(unsafe_op_in_unsafe_fn)]

pub mod backup;
pub mod timing;

pub const HOST_BAUD: u32 = 460_800;
pub const GNSS_BAUD: u32 = 115_200;
pub const IMU_BAUD: u32 = 115_200;
pub const CORE_HZ: u32 = 400_000_000;
pub const APB_HZ: u32 = 100_000_000;
pub const TIMER_HZ: u32 = 200_000_000;
pub const ADC_PAIR_HZ: u32 = 100_000;

#[cfg(target_arch = "arm")]
pub mod board;
#[cfg(target_arch = "arm")]
pub mod boot;
#[cfg(any(target_arch = "arm", test))]
pub mod entropy;
#[cfg(target_arch = "arm")]
pub mod runtime;

#[cfg(test)]
#[path = "../../vendor/embassy-stm32/src/usart/rx_status_flags.rs"]
mod rx_status_flags;
