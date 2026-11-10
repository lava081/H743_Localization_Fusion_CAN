`h743_app_b::run` supplies a temporary APP_B with a 1Hz HELLO and continuously
available Protobuf BootEnter service on USART1 PB14 TX / PB15 RX (AF4) at
460800 8N1, matching Boot and APP_A. Use its bounded
experiment hook for a small validation or one-time peripheral configuration.
Keep the outer loop after the experiment succeeds, fails, or finishes.

RX and TX progress independently with fixed buffers. A hook exceeding 50us is
paused; the maintenance service continues. BootEnter accepts one fresh nonce
bound to the current boot ID and transaction ID, ACKs it once, and resets through
the RTC backup marker only after the complete matching ACK reaches physical TC.
A normal reset returns through Boot to A. Initialization failure or panic resets
to Boot maintenance. The implementation allocates no heap.

APP_B HELLO `init_status` retains the maintenance template's cumulative flags:
bit 0 reports a UART RX error, bit 1 a maintenance-loop service gap over 100us,
and bit 2 a hook paused after exceeding 50us. These flags remain set until reset;
they are not the APP_A collector's initialization result. An empty experiment
hook does not guarantee that all encoding and maintenance work fits the RX gap.

See `AGENTS.md` in this directory before adding experiments. Build with
explicit selected-profile `WHEEL_PROFILE` and `WHEEL_PROFILE_SHA256` environment
variables and `../cargo.sh build -p h743-app-b --features firmware --release`; the shared
linker selects `0x081c0000` and excludes the final 32-byte manifest. Supply the
raw image to the existing host CLI; only Boot commits the manifest.

