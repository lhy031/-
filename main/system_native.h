#pragma once

#include <stddef.h>
#include <stdint.h>

#include "esp_heap_caps.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/portmacro.h"
#include "freertos/task.h"

#ifdef __cplusplus
extern "C" {
#endif

uint32_t app_time_ms(void);
void app_delay_ms(uint32_t ms);
void app_log_init(void);
void app_log(const char *text);
void app_logln(const char *text);
void app_logf(const char *fmt, ...);
uint32_t app_free_heap(void);
void *app_psram_alloc(size_t size);
uint32_t app_random_u32(void);

#ifdef __cplusplus
}
#endif
