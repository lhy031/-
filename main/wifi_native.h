#pragma once

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

int app_wifi_start(const char *ssid, const char *password);
int app_wifi_connected(void);
void app_wifi_reconnect(void);
int app_wifi_get_ip(char *out, size_t cap);
int app_wifi_get_rssi(void);

#ifdef __cplusplus
}
#endif
