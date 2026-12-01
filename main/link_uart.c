#include "link_uart.h"

#include "driver/gpio.h"
#include "driver/uart.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "esp_timer.h"

#include "link_core.h"

#include <stdlib.h>

#define LINK_UART_PORT UART_NUM_1
#define LINK_UART_RX_BUFFER 8192
#define LINK_UART_TX_BUFFER 4096

static link_parser_t s_parser;
static link_uart_frame_cb_t s_callback;
static void *s_callback_ctx;
static SemaphoreHandle_t s_tx_mutex;
static TaskHandle_t s_task;
static volatile uint32_t s_tx_bytes;
static volatile uint32_t s_rx_frames;
static volatile uint32_t s_last_frame_ms;

static uint32_t now_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

static void parser_callback(void *ctx, uint8_t type,
                            const uint8_t *payload, uint16_t len)
{
    (void)ctx;
    s_rx_frames++;
    s_last_frame_ms = now_ms();
    if (s_callback)
        s_callback(type, payload, len, s_callback_ctx);
}

static void link_uart_task(void *arg)
{
    uint8_t buf[2048];
    (void)arg;

    for (;;) {
        int n = uart_read_bytes(LINK_UART_PORT, buf, sizeof(buf), 0);
        for (int i = 0; i < n; ++i)
            link_parser_feed(&s_parser, buf[i]);
        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void link_uart_init(uint32_t baud, int rx_pin, int tx_pin,
                    link_uart_frame_cb_t callback, void *ctx)
{
    const uart_config_t config = {
        .baud_rate = (int)baud,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };

    s_callback = callback;
    s_callback_ctx = ctx;
    s_tx_bytes = 0;
    s_rx_frames = 0;
    s_last_frame_ms = 0;
    link_parser_init(&s_parser, parser_callback, NULL);

    ESP_ERROR_CHECK(uart_driver_install(LINK_UART_PORT,
                                        LINK_UART_RX_BUFFER,
                                        LINK_UART_TX_BUFFER,
                                        0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(LINK_UART_PORT, &config));
    ESP_ERROR_CHECK(uart_set_pin(LINK_UART_PORT, tx_pin, rx_pin,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));
    gpio_set_pull_mode((gpio_num_t)rx_pin, GPIO_PULLUP_ONLY);
    s_tx_mutex = xSemaphoreCreateMutex();
}

void link_uart_start_task(void)
{
    if (!s_task)
        xTaskCreatePinnedToCore(link_uart_task, "link_uart", 4096,
                                NULL, 5, &s_task, 1);
}

int link_uart_send_frame(uint8_t type, const uint8_t *payload, size_t len)
{
    uint8_t *frame;
    size_t frame_len;
    int written;

    if (len > LINK_MAX_PAYLOAD)
        return -1;
    frame = (uint8_t *)malloc(len + 7u);
    if (!frame)
        return -1;
    frame_len = link_frame_encode(type, payload, (uint16_t)len,
                                  frame, len + 7u);
    if (!frame_len) {
        free(frame);
        return -1;
    }

    if (s_tx_mutex)
        xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    written = uart_write_bytes(LINK_UART_PORT, frame, frame_len);
    if (written > 0)
        s_tx_bytes += (uint32_t)written;
    if (s_tx_mutex)
        xSemaphoreGive(s_tx_mutex);
    free(frame);
    return written == (int)frame_len ? 0 : -1;
}

int link_uart_send_cmd(uint8_t cmd, uint8_t arg)
{
    const uint8_t payload[2] = {cmd, arg};
    return link_uart_send_frame(LINK_T_CMD, payload, sizeof(payload));
}

uint32_t link_uart_rx_bytes(void) { return s_parser.bytes; }
uint32_t link_uart_tx_bytes(void) { return s_tx_bytes; }
uint32_t link_uart_rx_frames(void) { return s_rx_frames; }
uint32_t link_uart_rx_errors(void) { return s_parser.crc_errors; }

int link_uart_online(void)
{
    return s_last_frame_ms != 0 && (now_ms() - s_last_frame_ms) <= 6000u;
}
