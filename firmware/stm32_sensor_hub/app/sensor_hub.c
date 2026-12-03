#include "sensor_hub.h"

#include <stdbool.h>
#include <stdio.h>

#include "bh1750.h"
#include "dht22.h"
#include "ld2410.h"
#include "mpu6050.h"

/* ---------------- Tunables ---------------- */
#define LINE_PERIOD_TICKS    10      /* 100 ms at the 100 Hz tick */

#define RADAR_ENERGY_TH      35      /* Gate energy (0..100) counted as a person */
#define RADAR_NEAR_GATES     5       /* Gates 0..4: 0 to 3.75 m from the desk */
#define RADAR_TIMEOUT_MS     1000
#define RADAR_RECONFIG_MS    5000
#define RADAR_RECONFIG_MAX   3       /* Attempts while frames stay in basic mode */

#define IMU_FAULT_ERRORS     10      /* Consecutive failed reads (100 ms) */
#define IMU_RETRY_MS         1000

#define ENV_PERIOD_MS        2000    /* DHT22 minimum sampling period */
#define DHT_FAULT_COUNT      3
#define LIGHT_FAULT_COUNT    3
#define LIGHT_RETRY_MS       5000

static sensor_hub_io_t s_io;
static volatile uint8_t s_tick_pending;
static uint32_t s_tick_count;

/* IMU */
static bool     s_imu_fault;
static uint8_t  s_imu_errors;
static uint32_t s_imu_retry_ms;
static float    s_vib_rms;

/* Radar */
static bool     s_radar_fault = true;
static bool     s_presence;
static uint32_t s_radar_cfg_ms;
static uint8_t  s_radar_cfg_tries;

/* Environment */
static uint32_t s_env_ms;
static uint8_t  s_dht_fails = DHT_FAULT_COUNT;   /* Faulty until the first good read */
static float    s_temp_c, s_hum_pct;
static bh1750_t s_light;
static bool     s_light_fault;
static uint8_t  s_light_errors;
static uint32_t s_light_retry_ms;
static float    s_lux;

/* ---------------- Helpers ---------------- */

/* Independent watchdog, about 1 s (LSI 40 kHz / 32 / 1250); frozen while debugging. */
static void iwdg_start(void)
{
    DBGMCU->CR |= DBGMCU_CR_DBG_IWDG_STOP;
    IWDG->KR  = 0x5555;
    IWDG->PR  = 3;
    IWDG->RLR = 1250 - 1;
    IWDG->KR  = 0xAAAA;
    IWDG->KR  = 0xCCCC;
}

static inline void iwdg_refresh(void)
{
    IWDG->KR = 0xAAAA;
}

/* Reset the I2C peripheral; clears a stuck BUSY flag after bus errors. */
static void i2c_recover(I2C_HandleTypeDef *hi2c)
{
    HAL_I2C_DeInit(hi2c);
    hi2c->Instance->CR1 |= I2C_CR1_SWRST;
    hi2c->Instance->CR1 &= ~I2C_CR1_SWRST;
    HAL_I2C_Init(hi2c);
}

static bool radar_presence(const ld2410_frame_t *f)
{
    if (!f->engineering) {
        return f->target_state != 0;
    }
    for (uint8_t i = 0; i < RADAR_NEAR_GATES; i++) {
        if ((i < f->n_move_gates && f->move_gate[i] > RADAR_ENERGY_TH) ||
            (i < f->n_static_gates && f->static_gate[i] > RADAR_ENERGY_TH)) {
            return true;
        }
    }
    return false;
}

/* ---------------- Per-sensor steps ---------------- */

static void imu_step(uint32_t now)
{
    if (s_imu_fault) {
        if (now - s_imu_retry_ms >= IMU_RETRY_MS) {
            s_imu_retry_ms = now;
            i2c_recover(s_io.imu_i2c);
            if (MPU6050_Init(s_io.imu_i2c) == HAL_OK) {
                s_imu_fault = false;
                s_imu_errors = 0;
                VIB_Init();
            }
        }
        return;
    }

    mpu6050_sample_t smp;
    if (MPU6050_Read6Axis(s_io.imu_i2c, &smp) != HAL_OK) {
        /* Never feed placeholder zeros into the filter: |a| = 0 looks like a 1 g shock */
        if (++s_imu_errors >= IMU_FAULT_ERRORS) {
            s_imu_fault = true;
            s_imu_retry_ms = now;
            s_vib_rms = 0.0f;
        }
        return;
    }
    s_imu_errors = 0;

    vib_feat_t vf;
    if (VIB_Push(smp.ax, smp.ay, smp.az, &vf)) {
        s_vib_rms = vf.rms_hp;
    }
}

static void radar_step(uint32_t now)
{
    ld2410_frame_t f;
    uint32_t age = 0;
    bool fresh = LD2410_GetLatest(&f, &age) && age < RADAR_TIMEOUT_MS;

    s_radar_fault = !fresh;
    s_presence    = fresh && radar_presence(&f);

    if (fresh && f.engineering) {
        s_radar_cfg_tries = 0;
        return;
    }
    /* No frames (power cycle, loose wire) or basic mode: request engineering mode again */
    bool retry = !fresh || s_radar_cfg_tries < RADAR_RECONFIG_MAX;
    if (retry && now - s_radar_cfg_ms >= RADAR_RECONFIG_MS) {
        s_radar_cfg_ms = now;
        if (fresh) s_radar_cfg_tries++;
        LD2410_RequestEngineeringMode();
    }
}

static void env_step(uint32_t now)
{
    float t, h;
    if (DHT22_Read(&t, &h)) {
        s_temp_c = t;
        s_hum_pct = h;
        s_dht_fails = 0;
    } else if (s_dht_fails < DHT_FAULT_COUNT) {
        s_dht_fails++;
    }

    if (s_light_fault) {
        if (now - s_light_retry_ms >= LIGHT_RETRY_MS) {
            s_light_retry_ms = now;
            i2c_recover(s_io.light_i2c);
            if (BH1750_Init(&s_light, s_io.light_i2c, BH1750_ADDR_GND) == HAL_OK) {
                s_light_fault = false;
                s_light_errors = 0;
            }
        }
    } else if (BH1750_ReadLux(&s_light, &s_lux) == HAL_OK) {
        s_light_errors = 0;
    } else if (++s_light_errors >= LIGHT_FAULT_COUNT) {
        s_light_fault = true;
        s_light_retry_ms = now;
    }
}

static void send_line(void)
{
    uint8_t status = 0;
    if (s_imu_fault)                    status |= HUB_ST_IMU_FAULT;
    if (s_radar_fault)                  status |= HUB_ST_RADAR_FAULT;
    if (s_dht_fails >= DHT_FAULT_COUNT) status |= HUB_ST_DHT_FAULT;
    if (s_light_fault)                  status |= HUB_ST_LIGHT_FAULT;

    char line[96];
    int n = snprintf(line, sizeof(line), "RMS:%.6f,P:%u,S:%u",
                     (double)s_vib_rms, (unsigned)s_presence, (unsigned)status);
    if (!(status & HUB_ST_DHT_FAULT)) {
        n += snprintf(line + n, sizeof(line) - n, ",T:%.1f,H:%.1f",
                      (double)s_temp_c, (double)s_hum_pct);
    }
    if (!(status & HUB_ST_LIGHT_FAULT)) {
        n += snprintf(line + n, sizeof(line) - n, ",L:%.0f", (double)s_lux);
    }
    if (n <= 0 || n >= (int)sizeof(line) - 1) {
        return;
    }
    line[n++] = '\n';
    HAL_UART_Transmit(s_io.link_uart, (uint8_t *)line, (uint16_t)n, 5);
}

/* ---------------- Public API ---------------- */

void SensorHub_Init(const sensor_hub_io_t *io)
{
    s_io = *io;
    uint32_t now = HAL_GetTick();

    VIB_Init();
    if (MPU6050_Init(s_io.imu_i2c) != HAL_OK) {
        s_imu_fault = true;
        s_imu_retry_ms = now;
    }

    s_light.calib_k = 1.0f;
    if (BH1750_Init(&s_light, s_io.light_i2c, BH1750_ADDR_GND) != HAL_OK) {
        s_light_fault = true;
        s_light_retry_ms = now;
    }

    DHT22_Init(s_io.us_timer);
    LD2410_Init(s_io.radar_uart);
    s_radar_cfg_ms = HAL_GetTick();
    s_env_ms = HAL_GetTick() - ENV_PERIOD_MS;   /* First environment read right away */

    iwdg_start();
}

void SensorHub_OnTick(void)
{
    s_tick_pending = 1;
}

void SensorHub_Process(void)
{
    if (!s_tick_pending) {
        return;
    }
    s_tick_pending = 0;
    iwdg_refresh();

    uint32_t now = HAL_GetTick();
    imu_step(now);

    if (++s_tick_count % LINE_PERIOD_TICKS == 0) {
        radar_step(now);
        send_line();
    }
    if (now - s_env_ms >= ENV_PERIOD_MS) {
        s_env_ms = now;
        env_step(now);
    }
}
