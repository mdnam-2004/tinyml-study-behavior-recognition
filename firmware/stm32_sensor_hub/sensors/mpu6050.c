#include "mpu6050.h"

#include <math.h>
#include <string.h>

#define REG_SMPLRT_DIV      0x19
#define REG_CONFIG          0x1A
#define REG_GYRO_CONFIG     0x1B
#define REG_ACCEL_CONFIG    0x1C
#define REG_ACCEL_XOUT_H    0x3B
#define REG_PWR_MGMT_1      0x6B
#define REG_WHO_AM_I        0x75

#define I2C_TIMEOUT_MS      10

#define ACC_LSB_PER_G       16384.0f    /* +/-2 g */
#define GYRO_LSB_PER_DPS    131.0f      /* +/-250 dps */

/* Vibration window: 50 samples (0.5 s at 100 Hz), features every 10 samples */
#define VIB_WIN_SAMPLES     50
#define VIB_STEP_SAMPLES    10
#define VIB_TH_IMP          0.015f      /* Impulse threshold, g */
#define VIB_DC_ALPHA        0.02f       /* Gravity tracker, about 0.5 s */

static HAL_StatusTypeDef write_reg(I2C_HandleTypeDef *hi2c, uint8_t reg, uint8_t val)
{
    return HAL_I2C_Mem_Write(hi2c, MPU6050_ADDR, reg, I2C_MEMADD_SIZE_8BIT, &val, 1, I2C_TIMEOUT_MS);
}

static int16_t be16(const uint8_t *p)
{
    return (int16_t)((p[0] << 8) | p[1]);
}

HAL_StatusTypeDef MPU6050_Init(I2C_HandleTypeDef *hi2c)
{
    uint8_t who = 0;
    if (HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, REG_WHO_AM_I, I2C_MEMADD_SIZE_8BIT,
                         &who, 1, I2C_TIMEOUT_MS) != HAL_OK) {
        return HAL_ERROR;
    }
    /* MPU6050 = 0x68; register-compatible MPU6500/9250 and common clones */
    if (who != 0x68 && who != 0x70 && who != 0x71 && who != 0x72 && who != 0x98) {
        return HAL_ERROR;
    }

    HAL_StatusTypeDef st = HAL_OK;
    st |= write_reg(hi2c, REG_PWR_MGMT_1, 0x01);    /* Wake up, PLL with X gyro clock */
    HAL_Delay(50);
    st |= write_reg(hi2c, REG_CONFIG, 0x02);        /* DLPF 94 Hz, 1 kHz internal rate */
    st |= write_reg(hi2c, REG_SMPLRT_DIV, 9);       /* 1 kHz / (1 + 9) = 100 Hz */
    st |= write_reg(hi2c, REG_GYRO_CONFIG, 0x00);   /* +/-250 dps */
    st |= write_reg(hi2c, REG_ACCEL_CONFIG, 0x00);  /* +/-2 g */
    return (st == HAL_OK) ? HAL_OK : HAL_ERROR;
}

HAL_StatusTypeDef MPU6050_Read6Axis(I2C_HandleTypeDef *hi2c, mpu6050_sample_t *out)
{
    uint8_t buf[14];
    HAL_StatusTypeDef st = HAL_I2C_Mem_Read(hi2c, MPU6050_ADDR, REG_ACCEL_XOUT_H,
                                            I2C_MEMADD_SIZE_8BIT, buf, sizeof(buf), I2C_TIMEOUT_MS);
    if (st != HAL_OK) {
        return st;
    }

    out->ax = be16(&buf[0]) / ACC_LSB_PER_G;
    out->ay = be16(&buf[2]) / ACC_LSB_PER_G;
    out->az = be16(&buf[4]) / ACC_LSB_PER_G;
    /* buf[6..7]: die temperature, unused */
    out->gx = be16(&buf[8])  / GYRO_LSB_PER_DPS;
    out->gy = be16(&buf[10]) / GYRO_LSB_PER_DPS;
    out->gz = be16(&buf[12]) / GYRO_LSB_PER_DPS;
    return HAL_OK;
}

/* ---------------- Vibration features ---------------- */

typedef struct {
    float    hp[VIB_WIN_SAMPLES];
    uint16_t idx;
    uint16_t count;
    uint16_t step;
    float    sumsq;
    uint16_t imp;
    float    dc;
} vib_state_t;

static vib_state_t s_vib;

void VIB_Init(void)
{
    memset(&s_vib, 0, sizeof(s_vib));
    s_vib.dc = 1.0f;   /* Start near 1 g to avoid a start-up transient */
}

uint8_t VIB_Push(float ax, float ay, float az, vib_feat_t *out)
{
    vib_state_t *s = &s_vib;

    /* Orientation-independent magnitude, gravity removed by a slow EMA */
    float m  = sqrtf(ax * ax + ay * ay + az * az);
    s->dc   += VIB_DC_ALPHA * (m - s->dc);
    float hp = m - s->dc;

    if (s->count == VIB_WIN_SAMPLES) {
        float old = s->hp[s->idx];
        s->sumsq -= old * old;
        if (fabsf(old) > VIB_TH_IMP && s->imp > 0) {
            s->imp--;
        }
    } else {
        s->count++;
    }
    s->hp[s->idx] = hp;
    s->sumsq += hp * hp;
    if (fabsf(hp) > VIB_TH_IMP) {
        s->imp++;
    }
    s->idx = (uint16_t)((s->idx + 1) % VIB_WIN_SAMPLES);

    if (++s->step < VIB_STEP_SAMPLES || s->count < VIB_WIN_SAMPLES) {
        return 0;
    }
    s->step = 0;

    /* Re-sum and find the peak over the window: 50 samples, cheap, no drift */
    float sumsq = 0.0f, peak = 0.0f;
    for (uint16_t i = 0; i < VIB_WIN_SAMPLES; i++) {
        float a = fabsf(s->hp[i]);
        sumsq += a * a;
        if (a > peak) peak = a;
    }
    s->sumsq = sumsq;

    out->rms_hp  = sqrtf(sumsq / VIB_WIN_SAMPLES);
    out->peak_hp = peak;
    out->imp_cnt = s->imp;
    out->dc      = s->dc;
    return 1;
}
