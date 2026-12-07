/*
 * SYD Dynamics EasyProfile packets (TM210, TM171): framing (AA 55, length,
 * CRC-16 Modbus), the packet header, and the raw-data (CMD 41) and status
 * (CMD 22) objects. Plain C, no platform calls; the tm210 driver feeds it
 * from the UART. Protocol reference: external/syd_dynamics.
 */
#ifndef TM210_EP_H
#define TM210_EP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TM210_EP_SYNC0           0xAA
#define TM210_EP_SYNC1           0x55
#define TM210_EP_CMD_REQUEST     12
#define TM210_EP_CMD_ACK         13
#define TM210_EP_CMD_SETTING     21
#define TM210_EP_CMD_STATUS      22
#define TM210_EP_CMD_RAW         41
#define TM210_EP_ID_BROADCAST    0u
#define TM210_EP_ID_HOST         2u
#define TM210_EP_RAW_LEN         40
#define TM210_EP_STATUS_LEN      12
#define TM210_EP_PKT_MAX         80u

/* tm210_ep_feed() results. */
#define TM210_EP_NONE            0
#define TM210_EP_PACKET          1   /* a packet with a good CRC in pkt  */
#define TM210_EP_CRC_ERROR       2

typedef struct {
    uint8_t  pkt[TM210_EP_PKT_MAX];
    uint32_t len;         /* bytes collected, including AA 55              */
    uint32_t need;        /* total bytes of the current packet, 0 = unknown */
} tm210_ep_rx_t;

/* One raw-data object in the sensor's own frame (FLU) and units: gyro in
 * the TM210's unit, acceleration in g, magnetic field normalised. */
typedef struct {
    uint32_t ts_us;       /* the sensor's clock                            */
    float    gyr[3];
    float    acc[3];
    float    mag[3];
} tm210_ep_raw_t;

/* CRC-16 Modbus. */
uint16_t tm210_ep_crc16(const uint8_t *p, size_t n);

/* One byte from the sensor; TM210_EP_* above. len is 0 again after a
 * packet or an error. */
int tm210_ep_feed(tm210_ep_rx_t *r, uint8_t c);

/* Writes a packet into b (9 + plen bytes, returned). */
size_t tm210_ep_encode(uint8_t *b, uint8_t cmd, uint16_t from_id, uint16_t to_id,
                       const uint8_t *payload, uint8_t plen);

/* The header of a whole packet: command (the 3 bits above it ignored),
 * sender, payload and its length. */
void tm210_ep_header(const uint8_t *pkt, uint8_t *cmd, uint16_t *from_id,
                     const uint8_t **payload, uint32_t *plen);

/* Payload decoders; raw needs TM210_EP_RAW_LEN bytes, status
 * TM210_EP_STATUS_LEN. */
void tm210_ep_decode_raw(const uint8_t *p, tm210_ep_raw_t *w);
void tm210_ep_decode_status(const uint8_t *p, float *temp_c, uint16_t *rate_hz, uint8_t *qos);

#ifdef __cplusplus
}
#endif

#endif
