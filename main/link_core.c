#include "link_core.h"

#include <string.h>

uint16_t link_crc16_step(uint16_t crc, uint8_t byte)
{
    uint8_t i;

    crc ^= (uint16_t)byte << 8;
    for (i = 0; i < 8; ++i)
        crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u)
                              : (uint16_t)(crc << 1);
    return crc;
}

void link_parser_init(link_parser_t *parser, link_frame_cb_t callback, void *ctx)
{
    memset(parser, 0, sizeof(*parser));
    parser->callback = callback;
    parser->callback_ctx = ctx;
}

void link_parser_feed(link_parser_t *parser, uint8_t byte)
{
    parser->bytes++;

    switch (parser->state) {
    case 0:
        if (byte == LINK_SOF1) parser->state = 1;
        break;
    case 1:
        if (byte == LINK_SOF2) parser->state = 2;
        else parser->state = (byte == LINK_SOF1) ? 1 : 0;
        break;
    case 2:
        parser->type = byte;
        parser->crc_calc = link_crc16_step(0xFFFFu, byte);
        parser->state = 3;
        break;
    case 3:
        parser->need = byte;
        parser->crc_calc = link_crc16_step(parser->crc_calc, byte);
        parser->state = 4;
        break;
    case 4:
        parser->need |= (uint16_t)byte << 8;
        parser->crc_calc = link_crc16_step(parser->crc_calc, byte);
        parser->got = 0;
        if (parser->need > LINK_MAX_PAYLOAD) {
            parser->crc_errors++;
            parser->state = 0;
        } else {
            parser->state = parser->need ? 5 : 6;
        }
        break;
    case 5:
        parser->payload[parser->got++] = byte;
        parser->crc_calc = link_crc16_step(parser->crc_calc, byte);
        if (parser->got == parser->need) parser->state = 6;
        break;
    case 6:
        parser->crc_lo = byte;
        parser->state = 7;
        break;
    case 7:
        parser->crc_rx = (uint16_t)parser->crc_lo | ((uint16_t)byte << 8);
        if (parser->crc_rx == parser->crc_calc) {
            if (parser->callback)
                parser->callback(parser->callback_ctx, parser->type,
                                 parser->payload, parser->need);
        } else {
            parser->crc_errors++;
        }
        parser->state = 0;
        break;
    default:
        parser->state = 0;
        break;
    }
}

size_t link_frame_encode(uint8_t type, const uint8_t *payload, uint16_t len,
                         uint8_t *out, size_t capacity)
{
    size_t total = (size_t)len + 7u;
    uint16_t crc = 0xFFFFu;
    uint16_t i;

    if (len > LINK_MAX_PAYLOAD || !out || (len && !payload) || capacity < total)
        return 0;

    out[0] = LINK_SOF1;
    out[1] = LINK_SOF2;
    out[2] = type;
    out[3] = (uint8_t)(len & 0xFFu);
    out[4] = (uint8_t)(len >> 8);
    crc = link_crc16_step(crc, out[2]);
    crc = link_crc16_step(crc, out[3]);
    crc = link_crc16_step(crc, out[4]);
    if (len && payload) memcpy(out + 5, payload, len);
    for (i = 0; i < len; ++i)
        crc = link_crc16_step(crc, payload[i]);
    out[5u + len] = (uint8_t)(crc & 0xFFu);
    out[6u + len] = (uint8_t)(crc >> 8);
    return total;
}
