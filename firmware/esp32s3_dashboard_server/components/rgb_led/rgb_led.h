/*
 * Single WS2812 status LED (on-board RGB LED of ESP32-S3 DevKitC boards).
 * All calls are non-blocking; a background task drives the LED.
 */
#pragma once

#include <stdint.h>

#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

esp_err_t rgb_led_init(int gpio);

/* Set the steady colour. */
esp_err_t rgb_led_set(uint8_t r, uint8_t g, uint8_t b);

esp_err_t rgb_led_off(void);

/* Blink a colour 'count' times, then return to the steady colour. */
esp_err_t rgb_led_blink(uint8_t r, uint8_t g, uint8_t b, int count, int period_ms);

#ifdef __cplusplus
}
#endif
