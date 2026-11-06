# IMU sampling and publication

H743 reports the latest received YB-MRA02 RAW observation. The report refresh
rate and the sensor output rate are separate quantities. The current sensor
output is approximately 25 Hz; 100 Hz publication does not create 100 independent
physical samples per second.

| Message | Report refresh | Source identity |
| --- | --- | --- |
| RAW_IMU kind 17 / source 20 |100 Hz | Latest checksum-valid RAW packet |
| RAW_MAG kind 19 / source 20 |10 Hz | The RAW packet supplying the magnetic vector |

A new accepted RAW packet advances `source_sequence` and records
`received_tick_us`. Repeated reports retain that source sequence, source epoch
and receive timestamp. Their wire/report identity can advance while source
identity stays unchanged. Source freshness therefore expires independently of
report activity; repeated publication does not renew an old observation.

The magnetic report selects the latest RAW packet and can skip intervening
packets. Its acceleration/gyro counterpart and magnetic vector share the same
source identity whenever they originate from the same RAW packet. Magnetic
values remain uncalibrated sensor-axis data.

`received_tick_us` records MCU UART reception/decoding. It is not a calibrated
sensor acquisition timestamp. Accepted packet rate does not establish the
sensor's internal sampling rate, internal filtering, axis acquisition synchrony
or a physical total time-error bound. Measure source rate from source identity
and receive-tick progression separately from wire/report counters.

The Rust input uses USART6 PC7 `UartRx` at 115200 8N1. Sensor output-rate changes
require a separately verified configuration path. These publication semantics
do not change LiDAR IMU input or LIVO fusion.
