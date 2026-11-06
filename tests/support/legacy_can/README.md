# Offline historical CAN fixtures

These files preserve historical frame decoding, geometry conversion and wheel-selection
regressions. They have no HAL, peripheral configuration, receive interrupt or transport API.
The APP_A Makefile never includes this directory. H743 production CAN hardware support
was removed on2026-11-05; the independent Jetson vehicle CAN stack is unaffected.
