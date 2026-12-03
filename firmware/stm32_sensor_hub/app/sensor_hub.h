/*
 * Sensor hub application: samples the desk sensors and streams one status
 * line every 100 ms to the ESP32-S3 inference node.
 *
 *   RMS:<vib_rms_g>,P:<0|1>,S:<status>[,T:<degC>,H:<%RH>][,L:<lux>]\n
 *
 * Status bits (S): 0x01 IMU fault, 0x02 radar fault, 0x04 DHT22 fault,
 * 0x08 BH1750 fault. T/H and L are omitted while their sensor is faulty.
 */
#ifndef SENSOR_HUB_H
#define SENSOR_HUB_H

#include "stm32f1xx_hal.h"

#define HUB_ST_IMU_FAULT     0x01
#define HUB_ST_RADAR_FAULT   0x02
#define HUB_ST_DHT_FAULT     0x04
#define HUB_ST_LIGHT_FAULT   0x08

typedef struct {
    I2C_HandleTypeDef  *imu_i2c;     /* MPU6050 */
    I2C_HandleTypeDef  *light_i2c;   /* BH1750 */
    UART_HandleTypeDef *link_uart;   /* To the ESP32-S3, 921600 baud */
    UART_HandleTypeDef *radar_uart;  /* LD2410, 256000 baud, RX on circular DMA */
    TIM_HandleTypeDef  *us_timer;    /* 1 MHz free-running timer for the DHT22 */
} sensor_hub_io_t;

/* Initialise all sensors and start the independent watchdog. */
void SensorHub_Init(const sensor_hub_io_t *io);

/* 100 Hz time base, call from the timer interrupt. */
void SensorHub_OnTick(void);

/* Run pending work, call continuously from the main loop. */
void SensorHub_Process(void);

#endif /* SENSOR_HUB_H */
