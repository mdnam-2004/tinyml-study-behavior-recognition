#include "dht22.h"

static TIM_HandleTypeDef *s_tim;

static inline uint16_t now_us(void)
{
    return (uint16_t)__HAL_TIM_GET_COUNTER(s_tim);
}

static void delay_us(uint16_t us)
{
    uint16_t t0 = now_us();
    while ((uint16_t)(now_us() - t0) < us) {
    }
}

/* Wait while the line is at 'level'. Returns the time spent, or -1 on timeout. */
static int wait_while(GPIO_PinState level, uint16_t timeout_us)
{
    uint16_t t0 = now_us();
    while (HAL_GPIO_ReadPin(DHT22_GPIO_PORT, DHT22_GPIO_PIN) == level) {
        uint16_t dt = (uint16_t)(now_us() - t0);
        if (dt > timeout_us) {
            return -1;
        }
    }
    return (uint16_t)(now_us() - t0);
}

static void pin_output(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin   = DHT22_GPIO_PIN;
    g.Mode  = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(DHT22_GPIO_PORT, &g);
}

static void pin_input(void)
{
    GPIO_InitTypeDef g = {0};
    g.Pin  = DHT22_GPIO_PIN;
    g.Mode = GPIO_MODE_INPUT;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DHT22_GPIO_PORT, &g);
}

void DHT22_Init(TIM_HandleTypeDef *htim)
{
    s_tim = htim;
    HAL_TIM_Base_Start(s_tim);
    pin_input();
}

bool DHT22_Read(float *temp_c, float *hum_pct)
{
    uint8_t d[5] = {0};

    if (!s_tim) {
        return false;
    }

    /* Start: hold the line low for >= 1 ms, then release */
    pin_output();
    HAL_GPIO_WritePin(DHT22_GPIO_PORT, DHT22_GPIO_PIN, GPIO_PIN_RESET);
    delay_us(1200);
    HAL_GPIO_WritePin(DHT22_GPIO_PORT, DHT22_GPIO_PIN, GPIO_PIN_SET);
    pin_input();

    /* Response: 20-40 us high, 80 us low, 80 us high */
    if (wait_while(GPIO_PIN_SET, 100) < 0 ||
        wait_while(GPIO_PIN_RESET, 100) < 0 ||
        wait_while(GPIO_PIN_SET, 100) < 0) {
        return false;
    }

    /* 40 bits: 50 us low, then 26-28 us high for 0 or 70 us high for 1 */
    for (int i = 0; i < 40; i++) {
        if (wait_while(GPIO_PIN_RESET, 80) < 0) {
            return false;
        }
        int high = wait_while(GPIO_PIN_SET, 100);
        if (high < 0) {
            return false;
        }
        d[i / 8] = (uint8_t)((d[i / 8] << 1) | (high > 45 ? 1 : 0));
    }

    if ((uint8_t)(d[0] + d[1] + d[2] + d[3]) != d[4]) {
        return false;
    }

    float h = ((d[0] << 8) | d[1]) / 10.0f;
    float t = (((d[2] & 0x7F) << 8) | d[3]) / 10.0f;
    if (d[2] & 0x80) {
        t = -t;
    }
    if (h < 0.0f || h > 100.0f || t < -40.0f || t > 80.0f) {
        return false;
    }

    if (temp_c)  *temp_c  = t;
    if (hum_pct) *hum_pct = h;
    return true;
}
