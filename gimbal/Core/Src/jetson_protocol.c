/**
 * @file    jetson_protocol.c
 * @brief   Jetson vision UART receiver.
 *
 * Frame format (18 bytes, matched to上位机 VisionPacket):
 *   [0xA5] [seq:1] [flag:1] [yaw_err:4] [pitch_err:4] [distance:4] [crc16:2] [0x5A]
 * CRC16-CCITT-FALSE (poly=0x1021, init=0xFFFF) covers bytes 0..14.
 * All multi-byte values are little-endian.
 */
#include "jetson_protocol.h"
#include "gimbal_debug.h"
#include "usart.h"
#include <string.h>

typedef enum
{
    RX_WAIT_HEAD = 0,
    RX_PAYLOAD,
    RX_CRC_L,
    RX_CRC_H,
    RX_TAIL
} JetsonRxState_t;

static volatile JetsonTarget_t jetson_target;
static uint8_t rx_byte;
static JetsonRxState_t rx_state = RX_WAIT_HEAD;
static uint8_t header_byte = 0;
static uint8_t payload[JETSON_FRAME_PAYLOAD_LEN];
static uint8_t payload_pos = 0;
static uint8_t crc_l = 0;

/* CRC16-CCITT-FALSE, table-driven. Same poly/init as上位机 serial.cpp. */
static uint16_t crc16_ccitt_tbl[256];
static uint8_t  crc_tbl_ready = 0;

static void crc16_init_table(void)
{
    for (uint16_t i = 0; i < 256U; i++)
    {
        uint16_t c = (uint16_t)(i << 8);
        for (uint8_t b = 0; b < 8U; b++)
            c = (c & 0x8000U) ? (uint16_t)((c << 1) ^ 0x1021U) : (uint16_t)(c << 1);
        crc16_ccitt_tbl[i] = c;
    }
    crc_tbl_ready = 1;
}

static uint16_t crc16_ccitt(const uint8_t *data, uint8_t len)
{
    if (crc_tbl_ready == 0U) crc16_init_table();
    uint16_t crc = 0xFFFFU;
    for (uint8_t i = 0; i < len; i++)
        crc = (uint16_t)((crc << 8) ^ crc16_ccitt_tbl[((crc >> 8) ^ data[i]) & 0xFFU]);
    return crc;
}

static float read_le_float(const uint8_t *data)
{
    float value;
    uint8_t tmp[4];

    tmp[0] = data[0];
    tmp[1] = data[1];
    tmp[2] = data[2];
    tmp[3] = data[3];
    memcpy(&value, tmp, sizeof(value));
    return value;
}

static void accept_frame(void)
{
    JetsonTarget_t next;

    next.seq             = payload[0];
    next.target_valid    = (payload[1] & 0x01U) ? 1U : 0U;
    next.yaw_error_deg   = read_le_float(&payload[2]);
    next.pitch_error_deg = read_le_float(&payload[6]);
    next.distance_mm     = read_le_float(&payload[10]);
    next.last_rx_tick    = HAL_GetTick();
    next.rx_count        = jetson_target.rx_count + 1U;
    next.crc_error_count = jetson_target.crc_error_count;
    next.tail_error_count = jetson_target.tail_error_count;

    jetson_target = next;
}

static void parse_byte(uint8_t b)
{
    uint16_t expected_crc;
    uint16_t received_crc;

    switch (rx_state)
    {
    case RX_WAIT_HEAD:
        if (b == JETSON_FRAME_HEADER)
        {
            header_byte = b;
            payload_pos = 0;
            rx_state = RX_PAYLOAD;
        }
        break;

    case RX_PAYLOAD:
        payload[payload_pos++] = b;
        if (payload_pos >= JETSON_FRAME_PAYLOAD_LEN)
            rx_state = RX_CRC_L;
        break;

    case RX_CRC_L:
        crc_l = b;
        rx_state = RX_CRC_H;
        break;

    case RX_CRC_H:
        received_crc = ((uint16_t)b << 8) | crc_l;
        rx_state = RX_TAIL;
        /* save CRC for tail handler — stash in a temp so we can use it after tail check */
        /* we fall through to TAIL state; actual validation happens there */
        /* stash received_crc for next state */
        /* (using a small trick: re-read the saved values in the tail handler) */
        {
            /* compute expected CRC over header + payload (15 bytes) */
            uint8_t crc_buf[JETSON_FRAME_CRC_COVER];
            crc_buf[0] = header_byte;
            (void)memcpy(&crc_buf[1], payload, JETSON_FRAME_PAYLOAD_LEN);
            expected_crc = crc16_ccitt(crc_buf, JETSON_FRAME_CRC_COVER);

            if (received_crc != expected_crc)
            {
                jetson_target.crc_error_count++;
                rx_state = RX_WAIT_HEAD;
            }
            /* if CRC ok, stay in RX_TAIL to validate tail byte */
        }
        break;

    case RX_TAIL:
        if (b == JETSON_FRAME_TAIL)
        {
            /* CRC was already validated in RX_CRC_H state */
            accept_frame();
        }
        else
        {
            jetson_target.tail_error_count++;
        }
        rx_state = RX_WAIT_HEAD;
        break;

    default:
        rx_state = RX_WAIT_HEAD;
        break;
    }
}

static void rearm_uart_rx(void)
{
    (void)HAL_UART_Receive_IT(&huart1, &rx_byte, 1);
}

void JetsonProtocol_Init(void)
{
    memset((void *)&jetson_target, 0, sizeof(jetson_target));
    rx_state = RX_WAIT_HEAD;
    payload_pos = 0;
    rearm_uart_rx();
}

uint8_t JetsonProtocol_GetTarget(JetsonTarget_t *out)
{
    uint32_t primask;

    if (out == NULL) return 0;

    primask = __get_PRIMASK();
    __disable_irq();
    *out = jetson_target;
    if (primask == 0U) __enable_irq();

    return out->rx_count > 0U;
}

uint8_t JetsonProtocol_IsFresh(uint32_t timeout_ms)
{
    uint32_t last_tick = jetson_target.last_rx_tick;

    if (jetson_target.rx_count == 0U) return 0;
    return (HAL_GetTick() - last_tick) <= timeout_ms;
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        GimbalDebug_ParseByte(rx_byte);
        parse_byte(rx_byte);
        rearm_uart_rx();
    }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
    if (huart == &huart1)
    {
        rx_state = RX_WAIT_HEAD;
        rearm_uart_rx();
    }
}
