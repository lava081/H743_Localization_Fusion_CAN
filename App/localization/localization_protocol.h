#ifndef LOCALIZATION_PROTOCOL_H
#define LOCALIZATION_PROTOCOL_H
#include <stddef.h>
#include <stdint.h>
#include "fusion_output.h"
#define LOCALIZATION_TRANSPORT_UART 1
typedef struct { double latitude; double longitude; float altitude; float yaw; float velocity; float accuracy; uint8_t fix_status; uint8_t imu_status; uint32_t timestamp; uint16_t crc; } LocalizationPacket_t;
typedef uint8_t (*LocalizationTransportWrite_t)(const uint8_t *data, size_t length);
uint16_t Localization_Pack(const FusionPose_t *pose, LocalizationPacket_t *packet);
uint8_t Localization_Send(const LocalizationPacket_t *packet, LocalizationTransportWrite_t write);
uint16_t Localization_Crc16(const uint8_t *data, size_t length);
#endif
