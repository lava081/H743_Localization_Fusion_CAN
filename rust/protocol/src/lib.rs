//! Bounded, allocation-free implementation of the existing H743 Protobuf wire.
//! `tools/generate.py --check` checks generated payload types against the public schema.
#![no_std]
#![forbid(unsafe_code)]

pub mod envelope;
#[allow(non_snake_case)]
mod generated;
pub mod protobuf;
pub use generated::*;
pub use protobuf::{Bytes, Error, Message, WireMessage};

/// A hardware-qualified boot session must contain at least one nonzero byte.
/// Validate once when converting the platform RNG result into business state.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BootNonce([u8; 16]);
impl BootNonce {
    pub fn new(bytes: [u8; 16]) -> Option<Self> {
        (bytes != [0; 16]).then_some(Self(bytes))
    }
    pub const fn into_bytes(self) -> [u8; 16] {
        self.0
    }
}
