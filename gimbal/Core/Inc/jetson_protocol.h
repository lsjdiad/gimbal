/**
 * @file    jetson_protocol.h
 * @brief   UART protocol from Jetson vision process to gimbal controller.
 *
 * Frame format (18 bytes, matched to上位机 VisionPacket):
 *   [0xA5] [seq:1] [flag:1] [yaw_err:4] [pitch_err:4] [distance:4] [crc16:2] [0x5A]
 * CRC16-CCITT-FALSE covers bytes 0..14 (header through distance).
 */
#ifndef __JETSON_PROTOCOL_H
#define __JETSON_PROTOCOL_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include <stdint.h>

#define JETSON_FRAME_HEADER       0xA5U
#define JETSON_FRAME_TAIL         0x5AU
#define JETSON_FRAME_PAYLOAD_LEN  14U   /* seq + flag + yaw + pitch + distance */
#define JETSON_FRAME_CRC_COVER    15U   /* header + payload */

typedef struct
{
    float yaw_error_deg;
    float pitch_error_deg;
    float distance_mm;
    uint8_t target_valid;
    uint8_t seq;
    uint32_t last_rx_tick;
    uint32_t rx_count;
    uint32_t crc_error_count;
    uint32_t tail_error_count;
} JetsonTarget_t;

void JetsonProtocol_Init(void);
uint8_t JetsonProtocol_GetTarget(JetsonTarget_t *out);
uint8_t JetsonProtocol_IsFresh(uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* __JETSON_PROTOCOL_H */
