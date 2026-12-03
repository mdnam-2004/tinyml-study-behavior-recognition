/*
 * INMP441 I2S MEMS microphone driver.
 *
 * Pipeline per 512-sample frame: 32-bit I2S slot -> PCM16 (>> 14, about +12 dB),
 * one-pole DC blocker, hard limiter at +/-28000. The gain and limiter match the
 * preprocessing used to record the training set and must not be changed alone.
 */
#include "inmp441.h"

#include <math.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "driver/i2s_std.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_timer.h"

#define I2S_PORT             I2S_NUM_0
#define I2S_WS_PIN           4      /* L/R clock */
#define I2S_BCLK_PIN         5      /* Bit clock */
#define I2S_DIN_PIN          6      /* Serial data */

#define MIC_FRAME_BYTES      (MIC_FRAME_SAMPLES * sizeof(int32_t))
#define MIC_READ_TIMEOUT_MS  100
#define MIC_SHIFT            14
#define MIC_LIMIT            28000
#define DC_ALPHA             0.001f

/* Fault detection: about 2 s of stuck frames or failed reads */
#define FAULT_FRAMES         ((2 * MIC_SAMPLE_RATE_HZ) / MIC_FRAME_SAMPLES)

static const char *TAG = "INMP441";

static mic_pcm16_cb_t    s_pcm_cb;
static i2s_chan_handle_t s_rx_chan;

static mic_debug_t  s_debug;
static bool         s_has_debug;
static portMUX_TYPE s_lock = portMUX_INITIALIZER_UNLOCKED;

static volatile bool s_faulty;
static uint32_t      s_bad_frames;

void mic_set_pcm16_callback(mic_pcm16_cb_t cb)
{
    s_pcm_cb = cb;
}

bool mic_is_faulty(void)
{
    return s_faulty;
}

static void i2s_init(void)
{
    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);
    ESP_ERROR_CHECK(i2s_new_channel(&chan_cfg, NULL, &s_rx_chan));

    i2s_std_config_t std_cfg = {
        .clk_cfg  = I2S_STD_CLK_DEFAULT_CONFIG(MIC_SAMPLE_RATE_HZ),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_32BIT,
                                                        I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = I2S_BCLK_PIN,
            .ws   = I2S_WS_PIN,
            .din  = I2S_DIN_PIN,
            .dout = I2S_GPIO_UNUSED,
        },
    };
    /* L/R pin of the INMP441 tied to GND: left slot */
    std_cfg.slot_cfg.slot_mask = I2S_STD_SLOT_LEFT;

    ESP_ERROR_CHECK(i2s_channel_init_std_mode(s_rx_chan, &std_cfg));
    ESP_ERROR_CHECK(i2s_channel_enable(s_rx_chan));
}

static void fault_update(bool frame_ok)
{
    if (frame_ok) {
        if (s_faulty) {
            ESP_LOGI(TAG, "microphone recovered");
        }
        s_bad_frames = 0;
        s_faulty = false;
    } else if (s_bad_frames < FAULT_FRAMES) {
        if (++s_bad_frames == FAULT_FRAMES) {
            s_faulty = true;
            ESP_LOGE(TAG, "microphone fault: no valid audio for 2 s");
        }
    }
}

static void mic_task(void *arg)
{
    (void)arg;
    static int32_t buf32[MIC_FRAME_SAMPLES];
    static int16_t buf16[MIC_FRAME_SAMPLES];
    float dc = 0.0f;
    uint32_t frame_idx = 0;

    for (;;) {
        size_t br = 0;
        esp_err_t err = i2s_channel_read(s_rx_chan, buf32, MIC_FRAME_BYTES, &br,
                                         pdMS_TO_TICKS(MIC_READ_TIMEOUT_MS));
        if (err != ESP_OK || br != MIC_FRAME_BYTES) {
            fault_update(false);
            continue;
        }

        /* A disconnected data line reads as a constant word (0 or -1) */
        int32_t raw_min = buf32[0];
        int32_t raw_max = buf32[0];
        double  acc = 0.0;
        int16_t peak = 0;

        for (int i = 0; i < MIC_FRAME_SAMPLES; i++) {
            int32_t r = buf32[i];
            if (r < raw_min) raw_min = r;
            if (r > raw_max) raw_max = r;

            float x = (float)(int16_t)(r >> MIC_SHIFT);
            dc += DC_ALPHA * (x - dc);
            int32_t v = (int32_t)(x - dc);
            if (v >  MIC_LIMIT) v =  MIC_LIMIT;
            if (v < -MIC_LIMIT) v = -MIC_LIMIT;

            buf16[i] = (int16_t)v;
            int16_t av = (int16_t)(v < 0 ? -v : v);
            if (av > peak) peak = av;
            acc += (double)v * (double)v;
        }
        fault_update(raw_min != raw_max);

        portENTER_CRITICAL(&s_lock);
        s_debug.rms_frame   = sqrtf((float)(acc / MIC_FRAME_SAMPLES));
        s_debug.peak_frame  = peak;
        s_debug.frame_index = frame_idx++;
        s_debug.time_ms     = (uint32_t)(esp_timer_get_time() / 1000);
        s_has_debug         = true;
        portEXIT_CRITICAL(&s_lock);

        if (s_pcm_cb) {
            s_pcm_cb(buf16, MIC_FRAME_SAMPLES);
        }
    }
}

void mic_init_and_start(void)
{
    i2s_init();
    xTaskCreatePinnedToCore(mic_task, "mic", 4096, NULL, 10, NULL, 0);
}

bool mic_get_debug(mic_debug_t *out)
{
    if (!s_has_debug || out == NULL) {
        return false;
    }
    portENTER_CRITICAL(&s_lock);
    *out = s_debug;
    portEXIT_CRITICAL(&s_lock);
    return true;
}
