#include "tls_socket.h"

#include <errno.h>
#include <fcntl.h>
#include <string.h>
#include <sys/socket.h>
#include <netinet/tcp.h>
#include <unistd.h>

#include "esp_err.h"
#include "esp_log.h"
#include "esp_crt_bundle.h"
#include "esp_timer.h"
#include "esp_tls_errors.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void tls_client_init(tls_client_t *client)
{
    memset(client, 0, sizeof(*client));
    client->fd = -1;
    client->timeout_ms = 5000;
}

void tls_client_set_timeout(tls_client_t *client, uint32_t timeout_ms)
{
    client->timeout_ms = timeout_ms;
}

int tls_client_connect(tls_client_t *client, const char *host,
                       uint16_t port, uint32_t timeout_ms, int skip_verify)
{
    esp_tls_cfg_t cfg;

    tls_client_stop(client);
    client->tls = esp_tls_init();
    if (!client->tls) return 0;
    memset(&cfg, 0, sizeof(cfg));
    cfg.timeout_ms = timeout_ms;
    /* Keep SNI and certificate hostname verification enabled for public TLS
       endpoints such as the cpolar relay.  The ESP-IDF certificate bundle is
       enabled in sdkconfig, so no project-specific CA file is needed. */
    /* esp_tls_conn_new_sync performs the complete handshake here.  Keeping
       the socket blocking avoids creating the TLS context in the async path,
       which needs extra internal buffers on the camera gateway. */
    cfg.non_block = false;
    cfg.skip_common_name = skip_verify != 0;
    if (!cfg.skip_common_name)
        cfg.crt_bundle_attach = esp_crt_bundle_attach;
    if (esp_tls_conn_new_sync(host, (int)strlen(host), port,
                              &cfg, client->tls) != 1) {
        tls_client_stop(client);
        return 0;
    }
    if (esp_tls_get_conn_sockfd(client->tls, &client->fd) != ESP_OK) {
        tls_client_stop(client);
        return 0;
    }
    /* Real-time audio uses small writes; avoid waiting to coalesce TCP data. */
    {
        int enabled = 1;
        if (setsockopt(client->fd, IPPROTO_TCP, TCP_NODELAY,
                       &enabled, sizeof(enabled)) != 0)
            ESP_LOGW("tls_socket", "TCP_NODELAY failed: errno=%d", errno);
    }
    client->timeout_ms = timeout_ms;
    return 1;
}

int tls_client_connected(const tls_client_t *client)
{
    char byte;
    int n;
    if (!client || client->fd < 0) return 0;
    n = recv(client->fd, &byte, 1, MSG_PEEK | MSG_DONTWAIT);
    return n > 0 || (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK));
}

int tls_client_available(const tls_client_t *client)
{
    ssize_t n;
    if (!client || !client->tls) return 0;
    n = esp_tls_get_bytes_avail(client->tls);
    return n > 0 ? (int)n : 0;
}

void tls_client_set_nonblock(tls_client_t *client)
{
    int fl;
    if (!client || client->fd < 0) return;
    fl = fcntl(client->fd, F_GETFL, 0);
    if (fl >= 0)
        (void)fcntl(client->fd, F_SETFL, fl | O_NONBLOCK);
}

int tls_client_read(tls_client_t *client, void *buf, size_t len)
{
    ssize_t n;
    if (!client || !client->tls || !buf || !len) return TLS_IO_FATAL;
    n = esp_tls_conn_read(client->tls, buf, len);
    if (n > 0) return (int)n;
    if (n == ESP_TLS_ERR_SSL_WANT_READ ||
        n == ESP_TLS_ERR_SSL_WANT_WRITE)
        return TLS_IO_WOULD_BLOCK;
    return TLS_IO_FATAL; /* clean close or a fatal TLS record error */
}

int tls_client_read_byte(tls_client_t *client)
{
    uint8_t byte;
    int rc = tls_client_read(client, &byte, 1);
    return rc == 1 ? (int)byte : rc;
}

int tls_client_read_line(tls_client_t *client, char *out, size_t cap)
{
    size_t n = 0;
    uint32_t start = now_ms();
    if (!out || cap < 2) return -1;
    while (now_ms() - start < client->timeout_ms && n + 1 < cap) {
        int byte = tls_client_read_byte(client);
        if (byte == TLS_IO_FATAL)
            return -1;
        if (byte == TLS_IO_WOULD_BLOCK) {
            vTaskDelay(1);
            continue;
        }
        out[n++] = (char)byte;
        if (byte == '\n') break;
    }
    out[n] = 0;
    return (int)n;
}

int tls_client_write(tls_client_t *client, const void *buf, size_t len)
{
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    uint32_t start = now_ms();
    if (!client || !client->tls || (!buf && len)) return -1;
    while (sent < len) {
        ssize_t n = esp_tls_conn_write(client->tls, p + sent, len - sent);
        if (n > 0) {
            sent += (size_t)n;
            continue;
        }
        if (n != ESP_TLS_ERR_SSL_WANT_READ &&
            n != ESP_TLS_ERR_SSL_WANT_WRITE)
            break;
        if (now_ms() - start >= client->timeout_ms) break;
        vTaskDelay(1);
    }
    return (int)sent;
}

void tls_client_stop(tls_client_t *client)
{
    if (!client) return;
    if (client->tls) esp_tls_conn_destroy(client->tls);
    client->tls = NULL;
    client->fd = -1;
}
