#include "rgb_led.h"

#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/task.h"

#include "esp_log.h"
#include "led_strip.h"

typedef struct {
    uint8_t r, g, b;
    int     blink_count;    /* 0 = steady colour */
    int     period_ms;
} led_cmd_t;

static const char *TAG = "RGB_LED";

static led_strip_handle_t s_strip;
static QueueHandle_t      s_queue;

static void show(uint8_t r, uint8_t g, uint8_t b)
{
    led_strip_set_pixel(s_strip, 0, r, g, b);
    led_strip_refresh(s_strip);
}

static void led_task(void *arg)
{
    (void)arg;
    led_cmd_t steady = {0};
    led_cmd_t cmd;

    for (;;) {
        xQueueReceive(s_queue, &cmd, portMAX_DELAY);

        if (cmd.blink_count == 0) {
            steady = cmd;
            show(steady.r, steady.g, steady.b);
            continue;
        }

        TickType_t half = pdMS_TO_TICKS(cmd.period_ms / 2);
        for (int i = 0; i < cmd.blink_count; i++) {
            show(cmd.r, cmd.g, cmd.b);
            vTaskDelay(half);
            show(0, 0, 0);
            vTaskDelay(half);
        }
        show(steady.r, steady.g, steady.b);
    }
}

esp_err_t rgb_led_init(int gpio)
{
    if (s_strip) {
        return ESP_OK;
    }

    led_strip_config_t strip_cfg = {
        .strip_gpio_num = gpio,
        .max_leds       = 1,
    };
    led_strip_rmt_config_t rmt_cfg = {
        .clk_src           = RMT_CLK_SRC_DEFAULT,
        .resolution_hz     = 10 * 1000 * 1000,
        .mem_block_symbols = 64,
    };
    esp_err_t err = led_strip_new_rmt_device(&strip_cfg, &rmt_cfg, &s_strip);
    if (err != ESP_OK) {
        ESP_LOGE(TAG, "led_strip_new_rmt_device: %s", esp_err_to_name(err));
        s_strip = NULL;
        return err;
    }

    s_queue = xQueueCreate(4, sizeof(led_cmd_t));
    if (!s_queue || xTaskCreate(led_task, "rgb_led", 2048, NULL, 3, NULL) != pdPASS) {
        return ESP_ERR_NO_MEM;
    }
    show(0, 0, 0);
    return ESP_OK;
}

static esp_err_t post(const led_cmd_t *cmd)
{
    if (!s_queue) {
        return ESP_ERR_INVALID_STATE;
    }
    return xQueueSend(s_queue, cmd, 0) == pdTRUE ? ESP_OK : ESP_ERR_TIMEOUT;
}

esp_err_t rgb_led_set(uint8_t r, uint8_t g, uint8_t b)
{
    led_cmd_t cmd = { .r = r, .g = g, .b = b };
    return post(&cmd);
}

esp_err_t rgb_led_off(void)
{
    return rgb_led_set(0, 0, 0);
}

esp_err_t rgb_led_blink(uint8_t r, uint8_t g, uint8_t b, int count, int period_ms)
{
    if (count <= 0 || period_ms < 20) {
        return ESP_ERR_INVALID_ARG;
    }
    led_cmd_t cmd = { .r = r, .g = g, .b = b, .blink_count = count, .period_ms = period_ms };
    return post(&cmd);
}
