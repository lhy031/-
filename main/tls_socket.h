#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_tls.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    esp_tls_t *tls;
    int fd;
    uint32_t timeout_ms;
} tls_client_t;

/* Non-blocking I/O result codes used by this wrapper.  Keep a fatal TLS
   record error distinct from the normal "try again later" condition; the
   cloud websocket must reconnect after a fatal error or it remains wedged
   forever while the TCP socket still looks open. */
#define TLS_IO_WOULD_BLOCK (-1)
#define TLS_IO_FATAL       (-2)

void tls_client_init(tls_client_t *client);
void tls_client_set_timeout(tls_client_t *client, uint32_t timeout_ms);
int tls_client_connect(tls_client_t *client, const char *host,
                       uint16_t port, uint32_t timeout_ms,
                       int skip_verify);
int tls_client_connected(const tls_client_t *client);
int tls_client_available(const tls_client_t *client);
/* switch the connected socket to non-blocking mode. reads then return
   TLS_IO_WOULD_BLOCK when no data is pending (esp_tls surfaces EAGAIN),
   and TLS_IO_FATAL when the TLS stream is no longer usable,
   so a drain loop can poll without parking the task. writes still retry
   inside tls_client_write until the client timeout. call AFTER the
   blocking handshake has completed. */
void tls_client_set_nonblock(tls_client_t *client);
int tls_client_read(tls_client_t *client, void *buf, size_t len);
int tls_client_read_byte(tls_client_t *client);
int tls_client_read_line(tls_client_t *client, char *out, size_t cap);
int tls_client_write(tls_client_t *client, const void *buf, size_t len);
void tls_client_stop(tls_client_t *client);

#ifdef __cplusplus
}
#endif
