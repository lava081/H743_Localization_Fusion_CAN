#ifndef FUSION_OUTPUT_CONFIG_H
#define FUSION_OUTPUT_CONFIG_H
#ifndef FUSION_BUILD_ID
#define FUSION_BUILD_ID "ins-20261015"
#endif

/* 1 = enable FUSION_POSE / sensor debug UART spam. Jetson production uses LOCALIZATION only. */
#ifndef FUSION_DEBUG_OUTPUT_ENABLE
#define FUSION_DEBUG_OUTPUT_ENABLE 0
#endif

/* IMU2 software UART is diagnostic only, never selected by fusion. At 115200
 * it can consume >100k timer IRQ/s. Enable explicitly only after timing tests. */
#ifndef FUSION_IMU2_SOFT_UART_ENABLE
#define FUSION_IMU2_SOFT_UART_ENABLE 0
#endif

#endif
