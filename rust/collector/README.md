# Rust APP_A collector

`Collector` owns the protocol/session and sensor state. The platform owns UART/DMA, ADC, PPS capture, watchdog and reset. Feed only validated DMA copies into the collector, and report every UART or ADC discontinuity before accepting later bytes/samples. All processing is bounded and runs outside interrupt handlers.

The collection policy is fixed GPIO/UART A=source 10 and B=source 11, YB raw IMU=source 20, physical ADC wheel=source 30. Receiver UID is diagnostic. A and B receiver UART1 use 460800; the host UART runs at 460800 8N1. A alone accepts RTCM and time configuration. B startup performs read-only proof/audit; commissioning uses the explicit existing host procedure and does not blindly alternate baud or repeat persistent writes at boot.

Periodic reports preserve current production rates: accel/gyro 100 Hz, wheel 20 Hz, CLOCK_REF 20 Hz, PVT 5 Hz per receiver. Independent uncalibrated magnetic axes use RAW_MAG 10 Hz and retain the exact raw IMU packet's epoch, sequence, receive time and validity. SI conversion does not establish magnetic calibration, vehicle alignment or true north. No MCU navigation fusion or CAN output is initialized.

The front wheel input is ADC1 channel 16/17, interleaved at 100 kHz per channel. Each accepted short/long encoded pulse is one of 160 motion events per revolution on a 650 mm tire. An absent pulse does not establish a stationary measurement. Direction requires three agreeing encoded pulses; DMA gaps invalidate the sampling timeline and source identity. Snapshot age never rewrites the original receive event.

`service_tx` keeps the sole active frame inside the queue. The platform borrows its private FIFO cursor for at most 64 writes per poll; it cannot clone the frame, change its metadata or submit an arbitrary completion. Only a fully submitted frame plus actual USART TC creates a successful completion receipt. Abort completion is reported after stopping physical TX. Enqueue success cannot reset into Boot or qualify a probe witness. Probe m3 is encoded when the frame reaches the queue head; a successful physical reply is required before a matching one-shot coarse UTC seed is consumed. Boot requests retain the original transaction ID and nonce, and reset follows the exact successful ACK TC within 500 ms.

`take_gnss_tx` similarly transfers one physical GNSS action. Configuration/discovery have 30 ms TX deadlines and RTCM 110 ms. The receiver proof wait is independent of physical TC. RTCM stays bit preserving and is limited to a single 1029-byte owned frame, ordered 64-byte fragments, CRC24Q, exact epochs/session and finite TTL. Duplicates cannot refresh frame deadlines or manufacture physical completion.

TX storage is four 774-byte slots including an in-flight slot. Telemetry leaves one slot and 128 bytes of burst credit for urgent maintenance. Relay ACKs use the shared airtime budget plus a 9353 B/s slack budget, have at most one queued ACK and yield to telemetry. All output shares 32256 B/s credit with 1024 bytes burst. Queue age expires at 150 ms and physical TX is bounded by the platform. Full/rate/expiry/error counts are explicit; a pending relay acknowledgement retries every 5 ms. At 460800 8N1 the sustained admission allowance leaves 30% capacity, and the burst admits at most 33280 bytes in any one second, leaving 27.78%. This is an enqueue bound: frames already queued at the start can also depart during that second, so it does not establish the same physical-wire window bound. Source rates and precision are not reduced to obtain this margin. Current Rust+MAG traffic and the separate theoretical pressure models are recorded in [the link ledger](../../docs/LINK_BUDGET_460800_20261106.md).

Set `H743_BUILD` to a printable 1..63-byte build identifier for release provenance. HELLO and RUNTIME_DIAG report it. Project-owned regressions and frozen test fixtures have been removed. Compilation checks do not establish physical installation, sensor calibration, PPS uncertainty, baud electrical margin or hardware acceptance.

## Dual-GNSS source semantics and vehicle geometry

The build-only parser reads `vehicle_geometry.length_m` from the explicitly
selected, SHA256-bound profile, with `vehicle_geometry.units.length = "m"`.
Positive length is rounded to integer millimetres as `L_mm = floor(length_m *
1000 + 0.5)`. The firmware uses the closed coarse mounting envelope
`[floor(L_mm / 2), ceil(3 * L_mm / 2)]`. Both bounds must fit positive int32
millimetres. Missing, nonnumeric, nonfinite, nonpositive or unrepresentable
geometry fails the build; there is no runtime profile read or vehicle fallback.
`wheel_geometry.rs` and `wheel_geometry_receipt.json` include the generated
vehicle length and baseline bounds alongside the unchanged wheel scale.

RELPOS outside that interval, including zero, sets source rejection mask value
`4` and withdraws current admission. The checksum-valid raw event is still
forwarded with its original baseline, heading, accuracy, flags, raw counter,
iTOW and receive time. This broad envelope is not measured antenna spacing,
installation verification, a heading-accuracy guarantee or navigation permission.
The host independently derives the same envelope from the selected profile.
Historical source rejections remain rejections; new bounds never retroactively
qualify old observations. Heading-accuracy rejection mask value `8` stays unused
on the MCU; the host owns navigation accuracy and installation policy.

Receiver validity/moving-reference flags and Float/Fixed carrier semantics,
UBX version and HP representation, integer-domain checks, epoch/order/recovery
and finite age remain checked. A negative signed UBX baseline cannot be
represented by the public u32 field and retains numerical-domain reason `2`.
The entire representable raw accuracy remains intact. No MCU fusion or CAN is
introduced, and no report rate, queue, deadline or interrupt priority changes.
