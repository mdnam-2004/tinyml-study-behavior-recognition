/*
 * BH1750 ambient light sensor (I2C, continuous high-resolution mode).
 */
#ifndef BH1750_H
#define BH1750_H

#include "stm32f1xx_hal.h"

#define BH1750_ADDR_GND   (0x23 << 1)   /* ADDR pin low */
#define BH1750_ADDR_VCC   (0x5C << 1)   /* ADDR pin high */

typedef struct {
    I2C_HandleTypeDef *i2c;
    uint16_t address;
    float    calib_k;   /* Optical window correction, 1.0 without cover */
} bh1750_t;

/* Power on, reset and start continuous 1 lx resolution measurements. */
HAL_StatusTypeDef BH1750_Init(bh1750_t *dev, I2C_HandleTypeDef *hi2c, uint16_t address);

/* Read the last conversion (updated every 120 ms by the sensor). */
HAL_StatusTypeDef BH1750_ReadLux(bh1750_t *dev, float *lux);

#endif /* BH1750_H */
