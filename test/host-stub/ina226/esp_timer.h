#pragma once
#include_next <esp_timer.h>
#include "esp_err.h"
typedef void (*esp_timer_cb_t)(void *);
typedef enum { ESP_TIMER_TASK } esp_timer_dispatch_t;
typedef struct { esp_timer_cb_t callback; void *arg; esp_timer_dispatch_t dispatch_method; const char *name;
    bool skip_unhandled_events; } esp_timer_create_args_t;
inline esp_err_t esp_timer_create(const esp_timer_create_args_t *, esp_timer_handle_t *h) {
    static int t; *h = (esp_timer_handle_t) &t; return ESP_OK; }
inline bool esp_timer_is_active(esp_timer_handle_t) { return false; }
inline esp_err_t esp_timer_start_once(esp_timer_handle_t, uint64_t) { return ESP_OK; }
inline esp_err_t esp_timer_stop(esp_timer_handle_t) { return ESP_OK; }
inline esp_err_t esp_timer_delete(esp_timer_handle_t) { return ESP_OK; }
