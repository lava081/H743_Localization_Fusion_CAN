# APP_B maintenance contract

APP_B is temporary, bounded experimental firmware. Keep `h743_app_b::run` as the
outer loop and supply experiment steps through its hook. The existing USART1
owner, runtime-v3 Protobuf BootEnter request/ACK, nonce checks and physical-TC
handoff must remain serviceable during success, failure and idle periods.

A hook returns within 50 microseconds. Split peripheral waits into state-machine
steps with deadlines; do not busy-wait, disable interrupts for long periods,
reinitialize the host UART, access another owner's DMA or stop the outer loop.
The supervisor pauses an over-budget hook while continuing maintenance.

USART1 uses PB14 TX / PB15 RX (AF4), 460800 8N1, matching Boot and APP_A.
APP_B never changes the default APP_A slot. A normal reset
returns through Boot to APP_A; a matching validated BootEnter request commits the
existing RTC backup-register marker then resets into maintenance.

Do not erase Boot, APP_A or either slot's last 32-byte manifest. Package this
image with the existing host updater so Boot validates length, image CRC and
vectors before committing the manifest. Hardware tests and flashing are owned
by the parent task; host tests alone do not prove on-device acceptance.


## Local experiments and tracking

`app_b/.gitignore` ignores this directory by default and explicitly allows only
its generic maintenance infrastructure. Keep local experiment sources, features,
manifests and lockfiles ignored inside `app_b`; do not move them to `.runtime`
or force-add them. The tracked library and baseline entry must build without
those local files. Local firmware still calls `h743_app_b::run` and follows every
maintenance, ownership, deadline and Boot-return requirement above. Build output
and hardware evidence remain under the root `.runtime/`.
