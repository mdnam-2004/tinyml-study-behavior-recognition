#include "stm32_link.h"

#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "driver/uart.h"
#include "esp_log.h"
#include "esp_timer.h"

#define LINK_LINE_MAX 128

static const char *TAG = "STM32_LINK";

static SemaphoreHandle_t s_lock;
static stm32_pkt_t s_latest;
static bool        s_has_latest;
static uint32_t    s_seq;
static uint32_t    s_dropped;

static void reader_task(void *arg)
{
    (void)arg;
    uint8_t rx[256];
    char line[LINK_LINE_MAX];
    int len = 0;
    bool overflow = false;

    for (;;) {
        int r = uart_read_bytes(STM32_UART_PORT, rx, sizeof(rx), pdMS_TO_TICKS(100));
        for (int i = 0; i < r; i++) {
            char c = (char)rx[i];
            if (c == '\r') {
                continue;
            }
            if (c != '\n') {
                if (len < LINK_LINE_MAX - 1) {
                    line[len++] = c;
                } else {
                    overflow = true;   /* drop the rest of this line */
                }
                continue;
            }

            line[len] = '\0';
            stm32_pkt_t pkt;
            if (!overflow && stm32_link_parse_line(line, &pkt)) {
                pkt.ts_us = esp_timer_get_time();
                xSemaphoreTake(s_lock, portMAX_DELAY);
                pkt.seq = ++s_seq;
                s_latest = pkt;
                s_has_latest = true;
                xSemaphoreGive(s_lock);
            } else {
                s_dropped++;
                ESP_LOGD(TAG, "dropped line '%s'", line);
            }
            len = 0;
            overflow = false;
        }
    }
}

int stm32_link_init(void)
{
    s_lock = xSemaphoreCreateMutex();
    if (!s_lock) {
        return ESP_ERR_NO_MEM;
    }

    const uart_config_t cfg = {
        .baud_rate  = STM32_UART_BAUD,
        .data_bits  = UART_DATA_8_BITS,
        .parity     = UART_PARITY_DISABLE,
        .stop_bits  = UART_STOP_BITS_1,
        .flow_ctrl  = UART_HW_FLOWCTRL_DISABLE,
        .source_clk = UART_SCLK_DEFAULT,
    };
    ESP_ERROR_CHECK(uart_driver_install(STM32_UART_PORT, STM32_UART_BUF_SIZE, 0, 0, NULL, 0));
    ESP_ERROR_CHECK(uart_param_config(STM32_UART_PORT, &cfg));
    ESP_ERROR_CHECK(uart_set_pin(STM32_UART_PORT, STM32_UART_TX_PIN, STM32_UART_RX_PIN,
                                 UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE));

    xTaskCreate(reader_task, "stm32_rx", 4096, NULL, 12, NULL);
    ESP_LOGI(TAG, "UART%d %d baud, RX=%d TX=%d", (int)STM32_UART_PORT, STM32_UART_BAUD,
             STM32_UART_RX_PIN, STM32_UART_TX_PIN);
    return ESP_OK;
}

bool stm32_link_get_latest(stm32_pkt_t *out)
{
    if (!out || !s_lock) {
        return false;
    }
    xSemaphoreTake(s_lock, portMAX_DELAY);
    bool ok = s_has_latest;
    if (ok) {
        *out = s_latest;
    }
    xSemaphoreGive(s_lock);
    return ok;
}

uint32_t stm32_link_dropped(void)
{
    return s_dropped;
}
