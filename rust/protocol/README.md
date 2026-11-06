# H743 bounded Protobuf runtime

`h743-protocol` is `no_std`, uses no heap, and has no third party runtime dependencies. `envelope` preserves the version 3 COBS, CRC32C, 30-byte observation header and 22-byte transaction header. An admitted `Frame` borrows the decoder buffer until the next input. `Stream::discontinuity` discards through the next delimiter after UART loss.

The payload types come from the public `protocol/h743/v3/h743.proto` and `schema.json` in the host repository. The generator records a combined contract hash and emits field numbers, scalar wire encodings, required presence, fixed byte lengths and schema domains. Schema `bytesN` fields use `[u8; N]` directly: decode checks the external length once, while producers cannot construct a short nonce or UID. Variable blobs and ASCII fields retain bounded `Bytes<N>`. It does not infer field numbers from a separate handwritten list. `Message::decode` admits bounded owned values; internal code then handles those values without rechecking wire structure. A second validation at `encode` guards the public producer boundary.

Run from the repository root:

```sh
python3 H743_Localization_Fusion_CAN_Final/rust/protocol/tools/generate.py --check
python3 H743_Localization_Fusion_CAN_Final/rust/protocol/tools/golden.py --check
H743_Localization_Fusion_CAN_Final/rust/cargo.sh test -p h743-protocol --target aarch64-unknown-linux-gnu
```

`golden.py` uses the independent Google Protobuf host implementation to freeze zero/maximum, signed, fixed-width, nested-message and bounded-byte cases. MCU builds and ordinary Rust tests do not require Python or the old C firmware. Regeneration uses the public schema and generated Python Protobuf module, so run the canonical host protocol generator before `golden.py` after changing the schema.

Raw frames are limited to 768 bytes and encoded frames to 774 bytes. Required scalar messages use a 64-bit field-presence mask. The legacy nested InputTime codec uses a bounded 512-byte temporary; runtime collector observations and maintenance messages are scalar or bounded bytes. No recursion from untrusted payloads or dynamic repeated fields is supported.
