#include "net_socket.h"

#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <stdio.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <unistd.h>

#include "lwip/inet.h"

static void make_nonblocking(int fd)
{
    int flags = fcntl(fd, F_GETFL, 0);
    if (flags >= 0) fcntl(fd, F_SETFL, flags | O_NONBLOCK);
}

static int wait_fd(int fd, int write_ready, uint32_t timeout_ms)
{
    fd_set set;
    struct timeval tv;
    FD_ZERO(&set);
    FD_SET(fd, &set);
    tv.tv_sec = (time_t)(timeout_ms / 1000u);
    tv.tv_usec = (suseconds_t)((timeout_ms % 1000u) * 1000u);
    return select(fd + 1, write_ready ? NULL : &set,
                  write_ready ? &set : NULL, NULL, &tv) > 0;
}

int net_server_start(uint16_t port, int backlog)
{
    int fd = socket(AF_INET, SOCK_STREAM, IPPROTO_IP);
    int yes = 1;
    struct sockaddr_in addr;
    if (fd < 0) return -1;
    setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    memset(&addr, 0, sizeof(addr));
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(port);
    if (bind(fd, (struct sockaddr *)&addr, sizeof(addr)) != 0 ||
        listen(fd, backlog) != 0) {
        close(fd);
        return -1;
    }
    make_nonblocking(fd);
    return fd;
}

int net_server_accept(int server_fd)
{
    int fd = accept(server_fd, NULL, NULL);
    if (fd >= 0) make_nonblocking(fd);
    return fd;
}

int net_connect(const char *host, uint16_t port, uint32_t timeout_ms)
{
    char service[8];
    struct addrinfo hints;
    struct addrinfo *res = NULL;
    struct addrinfo *it;
    int fd = -1;

    snprintf(service, sizeof(service), "%u", (unsigned)port);
    memset(&hints, 0, sizeof(hints));
    hints.ai_socktype = SOCK_STREAM;
    hints.ai_family = AF_UNSPEC;
    if (getaddrinfo(host, service, &hints, &res) != 0) return -1;
    for (it = res; it; it = it->ai_next) {
        fd = socket(it->ai_family, it->ai_socktype, it->ai_protocol);
        if (fd < 0) continue;
        make_nonblocking(fd);
        if (connect(fd, it->ai_addr, it->ai_addrlen) == 0 ||
            (errno == EINPROGRESS && wait_fd(fd, 1, timeout_ms))) {
            int error = 0;
            socklen_t n = sizeof(error);
            getsockopt(fd, SOL_SOCKET, SO_ERROR, &error, &n);
            if (error == 0) break;
        }
        close(fd);
        fd = -1;
    }
    freeaddrinfo(res);
    return fd;
}

int net_connected(int fd)
{
    char byte;
    int n;
    if (fd < 0) return 0;
    n = recv(fd, &byte, 1, MSG_PEEK | MSG_DONTWAIT);
    return n > 0 || (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK));
}

int net_available(int fd)
{
    int bytes = 0;
    if (fd >= 0) ioctl(fd, FIONREAD, &bytes);
    return bytes;
}

int net_read(int fd, void *buf, size_t len)
{
    int n;
    if (fd < 0 || !buf || !len) return -1;
    n = recv(fd, buf, len, MSG_DONTWAIT);
    if (n > 0) return n;
    if (n == 0) return 0;
    return (errno == EAGAIN || errno == EWOULDBLOCK) ? -1 : -1;
}

int net_read_byte(int fd)
{
    uint8_t byte;
    return net_read(fd, &byte, 1) == 1 ? (int)byte : -1;
}

int net_write(int fd, const void *buf, size_t len, uint32_t timeout_ms)
{
    const uint8_t *p = (const uint8_t *)buf;
    size_t sent = 0;
    uint32_t waited = 0;
    if (fd < 0 || (!buf && len)) return -1;
    while (sent < len) {
        int n = send(fd, p + sent, len - sent, MSG_NOSIGNAL);
        if (n > 0) { sent += (size_t)n; continue; }
        if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR)
            break;
        if (waited >= timeout_ms || !wait_fd(fd, 1, 20)) {
            waited += 20;
            if (waited >= timeout_ms) break;
        } else {
            waited += 20;
        }
    }
    return (int)sent;
}

void net_close(int fd)
{
    if (fd >= 0) {
        shutdown(fd, SHUT_RDWR);
        close(fd);
    }
}
