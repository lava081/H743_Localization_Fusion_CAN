//! Raw sensor collection and bounded runtime state machines for APP_A.
#![no_std]
#![forbid(unsafe_code)]
mod app;
pub mod config;
pub mod gnss;
pub mod imu;
pub mod power;
pub mod relay;
pub mod runtime;
pub mod time;
pub mod wheel;
pub use app::{Collector, GnssTx, Identity, Input, PpsCapture};
