/*
 * DHT22 / AM2302 temperature and humidity sensor (single-wire, PB0).
 * Timing uses a free-running 1 MHz timer; every wait has a timeout.
 */
#ifndef DHT22_H
#define DHT22_H

#include <stdbool.h>
#include "stm32f1xx_hal.h"

#define DHT22_GPIO_PORT   GPIOB
#define DHT22_GPIO_PIN    GPIO_PIN_0

/* htim must run at 1 MHz with a 16-bit period of 0xFFFF. */
void DHT22_Init(TIM_HandleTypeDef *htim);

/*
 * Read one measurement (about 5 ms, call at most every 2 s).
 * Returns false on missing response, timeout, checksum error or
 * out-of-range values.
 */
bool DHT22_Read(float *temp_c, float *hum_pct);

#endif /* DHT22_H */
