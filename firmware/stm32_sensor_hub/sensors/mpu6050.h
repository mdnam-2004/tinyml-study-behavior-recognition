/*
 * MPU6050 accelerometer/gyroscope (I2C) and desk-vibration feature extractor.
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>
#include "stm32f1xx_hal.h"

#define MPU6050_ADDR   (0x68 << 1)

typedef struct {
    float ax, ay, az;   /* g */
    float gx, gy, gz;   /* deg/s */
} mpu6050_sample_t;

/* Vibration features over a 0.5 s window, updated every 0.1 s */
typedef struct {
    float    rms_hp;    /* RMS of the high-passed acceleration magnitude, g */
    float    peak_hp;   /* Peak absolute high-passed value, g */
    uint16_t imp_cnt;   /* Samples above the impulse threshold */
    float    dc;        /* Gravity estimate, g */
} vib_feat_t;

/* Check WHO_AM_I and configure +/-2 g, +/-250 dps, 94 Hz DLPF, 100 Hz output rate. */
HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c);

/* Burst-read and scale accelerometer and gyroscope data. */
HAL_StatusTypeDef MPU6050_Read6Axis(I2C_HandleTypeDef *hi2c, mpu6050_sample_t *out);

/* Reset the vibration window (after start-up or a sensor fault). */
void VIB_Init(void);

/* Push one 100 Hz sample. Returns 1 when new features are available in out. */
uint8_t VIB_Push(float ax, float ay, float az, vib_feat_t *out);

#endif /* MPU6050_H */
