These are raw H7BLv1 request and response traces frozen on 2026-11-06 after
independent compilation and execution of the deployed C boot core. The existing
C and Rust implementations produced identical response bytes before freezing.
Long-term tests consume only these bytes; no C compiler or legacy C tree is used.

Each file is a concatenation of `[u16 LE frame_bytes][complete H7BL frame]`.
The session is `0x12345678`. The 141 requests cover INFO, a 65-byte B image and
A image (MSP `0x24080000`, reset `origin+9`), BEGIN/DATA/COMMIT/RUN/ABORT, identical
request retries, same-sequence modified requests and INFO diagnostics between
operations. The final 100 requests exercise deterministic adversarial opcode,
slot, length, sequence and session combinations; their LCG starts `0x923a5df1`
and applies `state = state*1664525+1013904223` modulo 2^32.

Source revision at capture: `2aa60d2191d1a42f9331ec2d30528e72c7379fbd`.
Source hashes below identify the exact C oracle even if it was locally modified:

| Item | SHA-256 |
| --- | --- |
| Former `Bootloader/boot_core.c` | `a5c41e9eec0bb0baf99d0d0fc8f6e6adfc8c1545789ec018a26469298c245023` |
| Former `Bootloader/boot_protocol.c` | `e07b2658d5c22c6e1eb5127b2519b1ab4a3b9701d2a6609476f273be2f0dce39` |
| `h7bl_requests.trace` | `cbddde82ee3d288c59264a165a56c7ff546a2cb237c4347b2ff1f01c27b9a19f` |
| `h7bl_responses.trace` | `54f0e0b85b32b9f0d8f9f163266094d236e6fb38a457d64b1503e0d4323aabb0` |

The old C oracle glue was removed after the successful comparison. Firmware
changes should satisfy the frozen contract; changing a fixture requires an
explicit protocol decision and independent reference evidence.
