#pragma once

#include <stddef.h>
#include <stdint.h>

#include "link_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*link_frame_cb_t)(void *ctx, uint8_t type,
                                const uint8_t *payload, uint16_t len);

typedef struct {
    uint8_t state;
    uint8_t type;
    uint8_t crc_lo;
    uint16_t need;
    uint16_t got;
    uint16_t crc_calc;
    uint16_t crc_rx;
    uint8_t payload[LINK_MAX_PAYLOAD];
    uint32_t bytes;
    uint32_t crc_errors;
    link_frame_cb_t callback;
    void *callback_ctx;
} link_parser_t;

uint16_t link_crc16_step(uint16_t crc, uint8_t byte);
void link_parser_init(link_parser_t *parser, link_frame_cb_t callback, void *ctx);
void link_parser_feed(link_parser_t *parser, uint8_t byte);

/* Returns encoded frame length, or 0 if output capacity/payload is invalid. */
size_t link_frame_encode(uint8_t type, const uint8_t *payload, uint16_t len,
                         uint8_t *out, size_t capacity);

#ifdef __cplusplus
}
#endif
