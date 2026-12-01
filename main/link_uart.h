#pragma once

#include <stddef.h>
#include <stdint.h>

#include "link_protocol.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*link_uart_frame_cb_t)(uint8_t type,
                                     const uint8_t *payload,
                                     uint16_t len,
                                     void *ctx);

void link_uart_init(uint32_t baud, int rx_pin, int tx_pin,
                    link_uart_frame_cb_t callback, void *ctx);
void link_uart_start_task(void);
int link_uart_send_frame(uint8_t type, const uint8_t *payload, size_t len);
int link_uart_send_cmd(uint8_t cmd, uint8_t arg);

uint32_t link_uart_rx_bytes(void);
uint32_t link_uart_tx_bytes(void);
uint32_t link_uart_rx_frames(void);
uint32_t link_uart_rx_errors(void);
int link_uart_online(void);

#ifdef __cplusplus
}
#endif
