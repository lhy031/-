#include "wifi_native.h"

#include <stdio.h>
#include <string.h>

#include "esp_event.h"
#include "esp_netif.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "nvs_flash.h"

#include "lwip/inet.h"

#define WIFI_CONNECTED BIT0

static EventGroupHandle_t s_events;
static esp_netif_t *s_netif;
static int s_started;

static void wifi_event(void *arg, esp_event_base_t base,
                       int32_t id, void *data)
{
    (void)arg;
    (void)data;
    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(s_events, WIFI_CONNECTED);
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(s_events, WIFI_CONNECTED);
    }
}

int app_wifi_start(const char *ssid, const char *password)
{
    wifi_init_config_t init = WIFI_INIT_CONFIG_DEFAULT();
    wifi_config_t config;
    esp_err_t err;

    if (s_started) return app_wifi_connected();
    err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    if (err != ESP_OK) return 0;
    ESP_ERROR_CHECK(esp_netif_init());
    err = esp_event_loop_create_default();
    if (err != ESP_OK && err != ESP_ERR_INVALID_STATE) ESP_ERROR_CHECK(err);
    s_netif = esp_netif_create_default_wifi_sta();
    if (!s_netif) return 0;
    ESP_ERROR_CHECK(esp_wifi_init(&init));
    s_events = xEventGroupCreate();
    if (!s_events) return 0;
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event, NULL));
    memset(&config, 0, sizeof(config));
    strncpy((char *)config.sta.ssid, ssid ? ssid : "", sizeof(config.sta.ssid));
    strncpy((char *)config.sta.password, password ? password : "",
            sizeof(config.sta.password));
    config.sta.threshold.authmode = WIFI_AUTH_OPEN;
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &config));
    ESP_ERROR_CHECK(esp_wifi_start());
    s_started = 1;
    return 1;
}

int app_wifi_connected(void)
{
    return s_events && (xEventGroupGetBits(s_events) & WIFI_CONNECTED) != 0;
}

void app_wifi_reconnect(void)
{
    if (s_started) esp_wifi_connect();
}

int app_wifi_get_ip(char *out, size_t cap)
{
    esp_netif_ip_info_t info;
    if (!out || cap == 0 || !s_netif || esp_netif_get_ip_info(s_netif, &info) != ESP_OK)
        return 0;
    return ip4addr_ntoa_r((const ip4_addr_t *)&info.ip, out, cap) != NULL;
}

int app_wifi_get_rssi(void)
{
    wifi_ap_record_t ap;
    return esp_wifi_sta_get_ap_info(&ap) == ESP_OK ? ap.rssi : 0;
}
