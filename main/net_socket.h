#pragma once

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

int net_server_start(uint16_t port, int backlog);
int net_server_accept(int server_fd);
int net_connect(const char *host, uint16_t port, uint32_t timeout_ms);
int net_connected(int fd);
int net_available(int fd);
int net_read(int fd, void *buf, size_t len);
int net_read_byte(int fd);
int net_write(int fd, const void *buf, size_t len, uint32_t timeout_ms);
void net_close(int fd);

#ifdef __cplusplus
}
#endif
