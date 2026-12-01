#include "system_native.h"

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>

#include "esp_timer.h"
#include "esp_random.h"

uint32_t app_time_ms(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000ULL);
}

void app_delay_ms(uint32_t ms)
{
    vTaskDelay(pdMS_TO_TICKS(ms) ? pdMS_TO_TICKS(ms) : 1);
}

void app_log_init(void)
{
    fflush(stdout);
}

void app_log(const char *text)
{
    if (text) fputs(text, stdout);
    fflush(stdout);
}

void app_logln(const char *text)
{
    app_log(text ? text : "");
    app_log("\n");
}

void app_logf(const char *fmt, ...)
{
    va_list ap;
    va_start(ap, fmt);
    vprintf(fmt, ap);
    va_end(ap);
    fflush(stdout);
}

uint32_t app_free_heap(void)
{
    return esp_get_free_heap_size();
}

void *app_psram_alloc(size_t size)
{
    void *p = heap_caps_malloc(size, MALLOC_CAP_SPIRAM);
    return p ? p : malloc(size);
}

uint32_t app_random_u32(void)
{
    return esp_random();
}
