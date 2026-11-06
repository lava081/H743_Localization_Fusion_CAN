This crate is a `no_std`, allocation-free implementation of the existing H7BLv1
contract and runtime BootEnter transaction. All hardware access is represented
by `Flash`, `Hardware` and `AppHardware`; implementations live in h743-platform.

The Boot command wire format is unchanged (20-byte header, up to 256 payload
bytes, CRC32C). Runtime APP frames continue to use v3 COBS with Protobuf payloads.
Only USART1's rate changes to 460800 8N1. Boot `INFO` remains 44 bytes and DATA
continues to carry at most 224 firmware bytes. Stop-and-wait ACKs are cached by
sequence and request fingerprint, so a lost ACK cannot repeat flash writes.

Manifest sectors are erased first. A single final 32-byte flash word commits a
slot only after payload CRC and vectors pass. Incomplete and torn metadata never
count as valid firmware. Boot always defaults to A, including after running B;
RUN selects a slot only after the matching ACK reaches physical UART TC.

The runtime reset request retains the deployed RTC BKP0..7 register ABI (not
backup SRAM). Its marker commits magic last, is consumed once, and is accepted
only for a software reset without power/brownout flags. `runtime::BootEnter`
binds nonce, current boot ID and transaction ID, retains 16 recent nonces and
expires pending ACKs after 500ms without renewing on duplicates.

Host checks include the fixed invalid-A frame fixture, image/torn-write/range
and retry tests, plus complete serialized request/reply fixtures independently captured from the
deployed C core and compared byte-for-byte before freezing. Long-term tests do
not require the old C source or a C compiler.
