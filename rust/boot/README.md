Rust Boot implements the deployed H7BLv1 wire contract; the former C
implementation is available from Git history. It uses `h743-boot-contract` for admission, retries and image validity,
and `h743-platform::boot::Board` for the only UART/Flash owner. UART1 is
460800 8N1. Runtime APP_A/B packets remain Protobuf within the v3 COBS envelope.

The layout stays Boot `0x08000000`/128KiB, APP_A `0x08020000`/1664KiB,
APP_B `0x081c0000`/256KiB. Each APP reserves its last 32 bytes for the manifest.
Ordinary startup waits 1500ms and boots valid A. Explicit maintenance and INFO
claim 30s. A selected transfer never auto-runs; RUN jumps only after its exact
ACK reaches physical TC. Running B never changes the reset default.

When A is invalid, Boot emits the existing fixed 24-byte F0 frame at 1Hz using
nonblocking byte progress. It finishes an in-progress event before any ACK,
retaining its exact offset across TX timeout. CRC-failed complete frames request
retransmission with the original next sequence/offset, limited to 20Hz.

The platform keeps Flash program/erase and its busy timeout terminal loop wholly
in SRAM. The ARM ELF was inspected: `.data` contains the Flash routine at
`0x24000000`, and it has no branches/calls/literals into Flash. RCC layout/healthy
RNG gates writes. Controlled ECC reads reject only the exact known probe fault;
other faults remain terminal. A failed clock initialization provides only the
platform's read-only valid-A fallback, never timed writes or a fabricated clock.

Build and host verification from `rust/`:

```sh
./cargo.sh test -p h743-boot-contract -p h743-boot -p h743-app-b --target aarch64-unknown-linux-gnu
WHEEL_PROFILE=/selected/profile.json WHEEL_PROFILE_SHA256=<expected-sha256> \
  ./cargo.sh build -p h743-boot -p h743-app-b --features firmware --release
```

Offline acceptance: 17 host tests pass, including byte-for-byte replies against
a frozen trace from the independently compiled former C core, exact invalid-A event, default-A
failure repetition, sequence exhaustion, stale-session/range/CRC/vector guards,
lost ACK idempotence, manifest-first erase, torn payload/manifest writes, nonce
replay/expiry and physical-TC Boot-return. The deployed Rust Boot has also passed selected-slot writes, CRC retransmission,
APP return, default A and invalid-A F0 checks. Offline fixtures alone do not
prove target RNG/cache/ECC fault coverage or physical timing.
