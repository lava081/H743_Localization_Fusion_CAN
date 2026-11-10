#![no_std]
#![deny(unsafe_op_in_unsafe_fn)]

pub mod backup;
pub mod timing;

pub const HOST_BAUD: u32 = 460_800;
pub use h743_boot_contract::GNSS_UART_BAUD as GNSS_BAUD;
pub const IMU_BAUD: u32 = 115_200;
pub const CORE_HZ: u32 = 400_000_000;
pub const APB_HZ: u32 = 100_000_000;
pub const TIMER_HZ: u32 = 200_000_000;
pub const ADC_PAIR_HZ: u32 = 100_000;

#[cfg(target_arch = "arm")]
pub mod board;
#[cfg(target_arch = "arm")]
pub mod boot;
#[cfg(target_arch = "arm")]
pub mod entropy;
#[cfg(target_arch = "arm")]
pub mod runtime;

#[cfg(target_arch = "arm")]
pub mod probe;
