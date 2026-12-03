#include "bh1750.h"

#define CMD_POWER_ON      0x01
#define CMD_RESET         0x07
#define CMD_CONT_HRES     0x10
#define I2C_TIMEOUT_MS    10

static HAL_StatusTypeDef send_cmd(bh1750_t *dev, uint8_t cmd)
{
    return HAL_I2C_Master_Transmit(dev->i2c, dev->address, &cmd, 1, I2C_TIMEOUT_MS);
}

HAL_StatusTypeDef BH1750_Init(bh1750_t *dev, I2C_HandleTypeDef *hi2c, uint16_t address)
{
    dev->i2c     = hi2c;
    dev->address = address;
    if (dev->calib_k <= 0.0f) {
        dev->calib_k = 1.0f;
    }

    if (send_cmd(dev, CMD_POWER_ON) != HAL_OK ||
        send_cmd(dev, CMD_RESET) != HAL_OK ||
        send_cmd(dev, CMD_CONT_HRES) != HAL_OK) {
        return HAL_ERROR;
    }
    HAL_Delay(180);   /* First high-resolution conversion: 120 ms typ., 180 ms max. */
    return HAL_OK;
}

HAL_StatusTypeDef BH1750_ReadLux(bh1750_t *dev, float *lux)
{
    uint8_t buf[2];
    HAL_StatusTypeDef st = HAL_I2C_Master_Receive(dev->i2c, dev->address, buf, 2, I2C_TIMEOUT_MS);
    if (st != HAL_OK) {
        return st;
    }
    uint16_t raw = (uint16_t)((buf[0] << 8) | buf[1]);
    *lux = dev->calib_k * (raw / 1.2f);   /* 1.2 counts per lux (datasheet) */
    return HAL_OK;
}
