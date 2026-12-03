/*
 * Study behavior recognition node (ESP32-S3).
 *
 * Audio:   INMP441 -> 2 s window, 0.5 s hop -> MFCC [198 x 20] -> INT8 1D-CNN
 *          (type / writing / music / speech / noise).
 * Context: STM32 sensor hub over UART: LD2410 presence, MPU6050 desk vibration,
 *          DHT22 + BH1750 environment and per-sensor fault flags.
 * Output:  fused behavior state, focus time and sensor health as JSON over MQTT.
 *
 * Degraded modes: a lost hub link or radar fault falls back to audio-only
 * presence; an IMU fault disables vibration cues; a microphone fault disables
 * the audio classifier. Every fault is reported in the "health" object.
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"

#include "esp_attr.h"
#include "esp_event.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "mqtt_client.h"
#include "nvs_flash.h"

#include "inmp441.h"
#include "mfcc_espdl.h"
#include "mqtt_cert.h"
#include "stm32_link.h"
#include "tflm_mfcc_model.h"

static const char *TAG = "APP";

/* ---------------- Audio windowing and classifier ---------------- */
#define WIN_SAMPLES        MFCC_WINDOW_SAMPLES   /* 2.0 s */
#define STEP_SAMPLES       8000                  /* 0.5 s hop */
#define N_CLASS            TFLM_N_CLASSES

#define AUDIO_RMS_TH       0.003f   /* Below this the window is treated as silence */
#define CONF_TH            0.60f    /* Minimum smoothed confidence to switch label */
#define EMA_ALPHA          0.30f
#define SWITCH_STREAK      3        /* Consecutive windows needed to switch label */
#define HOLD_AFTER_SWITCH  2        /* Windows locked after a switch */

enum { LBL_TYPE = 0, LBL_WRITING, LBL_MUSIC, LBL_SPEECH, LBL_NOISE };
static const char *const LABELS[N_CLASS] = { "type", "writing", "music", "speech", "noise" };

/* ---------------- Fusion ---------------- */
#define OFF_DELAY_MS       1500     /* Typing/Writing held through short pauses */
#define LINK_TIMEOUT_MS    1000     /* Hub data older than this is ignored */
#define FOCUS_IDLE_RESET_S 300      /* Focus timer reset after 5 min without activity */

/* Desk vibration threshold, auto-calibrated while the radar reports an empty seat */
#define NOISE_ALPHA        0.10f
#define VIB_MARGIN         0.00030f
#define VIB_TH_MIN         0.00355f

typedef enum {
    ST_BOOT = 0,
    ST_EMPTY,
    ST_MUSIC,
    ST_PASSIVE,
    ST_TYPING,
    ST_WRITING,
    ST_THINKING,
} behavior_state_t;

static const char *const STATE_NAMES[] = {
    "Boot", "Empty", "Music", "PassiveLearning", "Typing", "Writing", "Thinking",
};

typedef struct {
    bool  link_ok;      /* Fresh data from the sensor hub */
    bool  radar_ok;
    bool  imu_ok;
    bool  presence;     /* Assumed true when the radar is unavailable */
    float vib_rms;
    stm32_pkt_t pkt;
} context_t;

typedef struct {
    float ema[N_CLASS];
    int   stable;       /* -1 until the first confident window */
    int   candidate;
    int   streak;
    int   hold;
} smoother_t;

typedef struct {
    behavior_state_t state;
    int      ai;        /* Raw model class of the last window, -1 if not run */
    float    conf;      /* Raw model confidence, 0..1 */
    uint32_t focus_s;
    bool     mic_ok;
    context_t ctx;
} report_t;

/* ---------------- Shared state ---------------- */
static EXT_RAM_BSS_ATTR int16_t s_window[WIN_SAMPLES];
static EXT_RAM_BSS_ATTR int16_t s_snapshot[WIN_SAMPLES];
static EXT_RAM_BSS_ATTR float   s_mfcc[MFCC_FRAMES * MFCC_CEPS];
static int16_t s_step_buf[STEP_SAMPLES];
static int     s_step_idx;

static SemaphoreHandle_t s_win_lock;
static SemaphoreHandle_t s_report_lock;
static TaskHandle_t      s_infer_task;
static TaskHandle_t      s_publish_task;

static report_t s_report = { .state = ST_BOOT, .ai = -1 };

static behavior_state_t s_state = ST_BOOT;
static int64_t s_last_active_us;
static int64_t s_focus_start_us;
static float   s_noise_floor = 0.00055f;
static float   s_vib_th      = VIB_TH_MIN;

static esp_mqtt_client_handle_t s_mqtt;
static volatile bool s_mqtt_connected;
static bool s_mqtt_started;

/* ================================================================ */
/* Audio capture                                                     */
/* ================================================================ */

/* Runs in the microphone task: append samples and slide the window every hop. */
static void on_pcm16(const int16_t *pcm, int n)
{
    bool hop_done = false;

    xSemaphoreTake(s_win_lock, portMAX_DELAY);
    while (n > 0) {
        int space = STEP_SAMPLES - s_step_idx;
        int copy  = (n < space) ? n : space;
        memcpy(&s_step_buf[s_step_idx], pcm, copy * sizeof(int16_t));
        s_step_idx += copy;
        pcm += copy;
        n   -= copy;

        if (s_step_idx == STEP_SAMPLES) {
            memmove(s_window, s_window + STEP_SAMPLES,
                    (WIN_SAMPLES - STEP_SAMPLES) * sizeof(int16_t));
            memcpy(s_window + WIN_SAMPLES - STEP_SAMPLES, s_step_buf,
                   STEP_SAMPLES * sizeof(int16_t));
            s_step_idx = 0;
            hop_done = true;
        }
    }
    xSemaphoreGive(s_win_lock);

    if (hop_done && s_infer_task) {
        xTaskNotifyGive(s_infer_task);
    }
}

static float window_rms(const int16_t *x, int n)
{
    double acc = 0.0;
    for (int i = 0; i < n; i++) {
        float v = x[i] / 32768.0f;
        acc += (double)v * v;
    }
    return (float)sqrt(acc / n);
}

/* ================================================================ */
/* Classifier smoothing: EMA + confidence threshold + hysteresis     */
/* ================================================================ */

static int argmaxf(const float *a, int n)
{
    int best = 0;
    for (int i = 1; i < n; i++) {
        if (a[i] > a[best]) best = i;
    }
    return best;
}

static void smoother_reset(smoother_t *s)
{
    memset(s, 0, sizeof(*s));
    s->stable = -1;
    s->candidate = -1;
}

static int smoother_update(smoother_t *s, const float *prob)
{
    if (s->stable < 0) {
        memcpy(s->ema, prob, sizeof(s->ema));
    } else {
        for (int i = 0; i < N_CLASS; i++) {
            s->ema[i] += EMA_ALPHA * (prob[i] - s->ema[i]);
        }
    }

    int   pred = argmaxf(s->ema, N_CLASS);
    float conf = s->ema[pred];

    if (s->stable < 0) {
        if (conf >= CONF_TH) {
            s->stable = pred;
            s->hold = HOLD_AFTER_SWITCH;
        }
        return s->stable;
    }

    if (s->hold > 0) {
        s->hold--;
    }

    if (pred == s->stable || conf < CONF_TH || s->hold > 0) {
        s->candidate = -1;
        s->streak = 0;
        return s->stable;
    }

    if (pred == s->candidate) {
        s->streak++;
    } else {
        s->candidate = pred;
        s->streak = 1;
    }
    if (s->streak >= SWITCH_STREAK) {
        s->stable = pred;
        s->candidate = -1;
        s->streak = 0;
        s->hold = HOLD_AFTER_SWITCH;
    }
    return s->stable;
}

/* ================================================================ */
/* Sensor fusion                                                     */
/* ================================================================ */

static void read_context(context_t *c)
{
    memset(c, 0, sizeof(*c));
    bool has = stm32_link_get_latest(&c->pkt);
    int64_t age_us = esp_timer_get_time() - c->pkt.ts_us;

    c->link_ok  = has && age_us < (int64_t)LINK_TIMEOUT_MS * 1000;
    c->radar_ok = c->link_ok && !(c->pkt.status & STM32_ST_RADAR_FAULT);
    c->imu_ok   = c->link_ok && !(c->pkt.status & STM32_ST_IMU_FAULT);
    c->presence = c->radar_ok ? (c->pkt.presence != 0) : true;
    c->vib_rms  = c->imu_ok ? c->pkt.rms : 0.0f;
}

static void vib_threshold_update(float rms)
{
    s_noise_floor += NOISE_ALPHA * (rms - s_noise_floor);
    float th = s_noise_floor + VIB_MARGIN;
    s_vib_th = (th < VIB_TH_MIN) ? VIB_TH_MIN : th;
}

/*
 * Decide the behavior state from the stable audio class (-1 = none),
 * desk vibration and presence.
 */
static behavior_state_t fusion_decide(int label, bool vib, bool present)
{
    int64_t now = esp_timer_get_time();
    bool holding = (s_state == ST_TYPING || s_state == ST_WRITING) &&
                   (now - s_last_active_us) <= (int64_t)OFF_DELAY_MS * 1000;

    if (!present) {
        s_last_active_us = 0;
        return ST_EMPTY;
    }

    switch (label) {
    case LBL_MUSIC:
        s_last_active_us = 0;
        return ST_MUSIC;

    case LBL_TYPE:
    case LBL_WRITING:
        /* Keyboard or pen sounds only count when the desk vibrates as well */
        if (vib) {
            s_last_active_us = now;
            return (label == LBL_TYPE) ? ST_TYPING : ST_WRITING;
        }
        return holding ? s_state : ST_THINKING;

    case LBL_SPEECH:
        if (holding) return s_state;
        s_last_active_us = 0;
        return ST_PASSIVE;

    default:   /* Noise, silence or no audio available */
        return holding ? s_state : ST_THINKING;
    }
}

/* Continuous study time: starts with typing/writing, survives short breaks. */
static uint32_t focus_update(behavior_state_t st)
{
    int64_t now = esp_timer_get_time();

    if (st == ST_TYPING || st == ST_WRITING) {
        if (s_focus_start_us == 0) s_focus_start_us = now;
    } else if (st == ST_EMPTY || st == ST_MUSIC ||
               (s_last_active_us != 0 &&
                now - s_last_active_us > (int64_t)FOCUS_IDLE_RESET_S * 1000000)) {
        s_focus_start_us = 0;
    }
    return s_focus_start_us ? (uint32_t)((now - s_focus_start_us) / 1000000) : 0;
}

/* ================================================================ */
/* Inference task                                                    */
/* ================================================================ */

static void infer_task(void *arg)
{
    (void)arg;
    smoother_t sm;
    smoother_reset(&sm);
    float prob[N_CLASS];

    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t t0 = esp_timer_get_time();

        xSemaphoreTake(s_win_lock, portMAX_DELAY);
        memcpy(s_snapshot, s_window, sizeof(s_snapshot));
        xSemaphoreGive(s_win_lock);

        context_t ctx;
        read_context(&ctx);
        bool vib = ctx.imu_ok && ctx.vib_rms > s_vib_th;
        bool mic_ok = !mic_is_faulty();

        int   ai = -1;
        float conf = 0.0f;
        behavior_state_t st;

        if (!ctx.presence) {
            /* Radar says the seat is empty: recalibrate the vibration floor */
            if (ctx.imu_ok) vib_threshold_update(ctx.vib_rms);
            smoother_reset(&sm);
            st = fusion_decide(-1, false, false);
        } else if (!mic_ok) {
            smoother_reset(&sm);
            st = fusion_decide(-1, vib, true);
        } else if (window_rms(s_snapshot, WIN_SAMPLES) < AUDIO_RMS_TH) {
            st = fusion_decide(-1, vib, true);
        } else if (mfcc_2s_198x20_match_train(s_snapshot, s_mfcc) &&
                   tflm_mfcc_model_infer(s_mfcc, prob)) {
            ai   = argmaxf(prob, N_CLASS);
            conf = prob[ai];
            st   = fusion_decide(smoother_update(&sm, prob), vib, true);
        } else {
            ESP_LOGW(TAG, "feature extraction or inference failed");
            continue;
        }

        bool changed = (st != s_state);
        s_state = st;
        uint32_t focus_s = focus_update(st);

        xSemaphoreTake(s_report_lock, portMAX_DELAY);
        s_report.state   = st;
        s_report.ai      = ai;
        s_report.conf    = conf;
        s_report.focus_s = focus_s;
        s_report.mic_ok  = mic_ok;
        s_report.ctx     = ctx;
        xSemaphoreGive(s_report_lock);

        if (changed && s_publish_task) {
            xTaskNotifyGive(s_publish_task);
        }

        ESP_LOGI(TAG, "%-15s ai=%-7s conf=%5.1f%% vib=%.5f/%.5f focus=%lus %.0f ms",
                 STATE_NAMES[st], ai >= 0 ? LABELS[ai] : "none", conf * 100.0f,
                 ctx.vib_rms, s_vib_th, (unsigned long)focus_s,
                 (esp_timer_get_time() - t0) / 1000.0);
    }
}

/* ================================================================ */
/* MQTT publishing                                                   */
/* ================================================================ */

static int format_report(const report_t *r, char *buf, size_t len)
{
    float conf_pct = r->conf * 100.0f;
    if (conf_pct < 0.0f)   conf_pct = 0.0f;
    if (conf_pct > 100.0f) conf_pct = 100.0f;

    const context_t *c = &r->ctx;
    uint8_t st = c->pkt.status;
    bool link = c->link_ok;

    int n = snprintf(buf, len,
        "{\"state\":\"%s\",\"ai\":\"%s\",\"conf\":%.1f,\"focus_s\":%lu,\"deep_work\":%s,"
        "\"health\":{\"mic\":%s,\"link\":%s,\"radar\":%s,\"imu\":%s,\"dht\":%s,\"light\":%s}",
        STATE_NAMES[r->state], r->ai >= 0 ? LABELS[r->ai] : "none", (double)conf_pct,
        (unsigned long)r->focus_s,
        r->focus_s >= CONFIG_STUDY_DEEPWORK_MIN_S ? "true" : "false",
        r->mic_ok ? "true" : "false",
        link ? "true" : "false",
        link && !(st & STM32_ST_RADAR_FAULT) ? "true" : "false",
        link && !(st & STM32_ST_IMU_FAULT)   ? "true" : "false",
        link && !(st & STM32_ST_DHT_FAULT)   ? "true" : "false",
        link && !(st & STM32_ST_LIGHT_FAULT) ? "true" : "false");

    if (n > 0 && (size_t)n < len && link && c->pkt.has_env) {
        n += snprintf(buf + n, len - n, ",\"env\":{\"t\":%.1f,\"h\":%.1f,\"lux\":%.0f}",
                      (double)c->pkt.temp_c, (double)c->pkt.hum_pct, (double)c->pkt.lux);
    }
    if (n > 0 && (size_t)n + 1 < len) {
        buf[n++] = '}';
        buf[n] = '\0';
        return n;
    }
    return -1;
}

/* Publishes on every state change and periodically, so late subscribers catch up. */
static void publish_task(void *arg)
{
    (void)arg;
    char payload[384];

    for (;;) {
        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(CONFIG_STUDY_PUBLISH_PERIOD_MS));
        if (!s_mqtt_connected) {
            continue;
        }

        report_t r;
        xSemaphoreTake(s_report_lock, portMAX_DELAY);
        r = s_report;
        xSemaphoreGive(s_report_lock);

        int n = format_report(&r, payload, sizeof(payload));
        if (n > 0) {
            esp_mqtt_client_publish(s_mqtt, CONFIG_STUDY_MQTT_TOPIC, payload, n, 0, 0);
        }
    }
}

static void mqtt_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;
    (void)base;
    (void)data;

    if (id == MQTT_EVENT_CONNECTED) {
        ESP_LOGI(TAG, "MQTT connected");
        s_mqtt_connected = true;
        if (s_publish_task) xTaskNotifyGive(s_publish_task);
    } else if (id == MQTT_EVENT_DISCONNECTED) {
        ESP_LOGW(TAG, "MQTT disconnected");
        s_mqtt_connected = false;
    }
}

static void mqtt_init(void)
{
    const char *uri = CONFIG_STUDY_MQTT_URI;
    esp_mqtt_client_config_t cfg = {
        .broker.address.uri = uri,
    };

    if (strncmp(uri, "mqtts://", 8) == 0) {
        if (mqtt_cert_available()) {
            cfg.broker.verification.certificate = MQTT_BROKER_CA;
        } else {
            ESP_LOGE(TAG, "%s needs broker/certs/ca.crt at build time", uri);
        }
    }

    s_mqtt = esp_mqtt_client_init(&cfg);
    ESP_ERROR_CHECK(esp_mqtt_client_register_event(s_mqtt, ESP_EVENT_ANY_ID,
                                                   mqtt_event_handler, NULL));
}

/* ================================================================ */
/* Wi-Fi                                                             */
/* ================================================================ */

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "Wi-Fi disconnected, reconnecting");
        esp_wifi_connect();
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "got IP " IPSTR, IP2STR(&e->ip_info.ip));
        /* The MQTT client reconnects on its own after the first start */
        if (!s_mqtt_started) {
            esp_mqtt_client_start(s_mqtt);
            s_mqtt_started = true;
        }
    }
}

static void wifi_init_sta(void)
{
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t init_cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&init_cfg));
    ESP_ERROR_CHECK(esp_event_handler_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                               wifi_event_handler, NULL));
    ESP_ERROR_CHECK(esp_event_handler_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                               wifi_event_handler, NULL));

    wifi_config_t cfg = {
        .sta = {
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    strlcpy((char *)cfg.sta.ssid, CONFIG_STUDY_WIFI_SSID, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, CONFIG_STUDY_WIFI_PASSWORD, sizeof(cfg.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

/* ================================================================ */

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    s_win_lock    = xSemaphoreCreateMutex();
    s_report_lock = xSemaphoreCreateMutex();
    configASSERT(s_win_lock && s_report_lock);

    ESP_ERROR_CHECK(stm32_link_init());

    if (!tflm_mfcc_model_init() || !mfcc_init()) {
        ESP_LOGE(TAG, "model or MFCC initialisation failed");
        return;
    }

    /* Inference on core 1, away from Wi-Fi and audio capture on core 0 */
    xTaskCreatePinnedToCore(infer_task, "infer", 8 * 1024, NULL, 5, &s_infer_task, 1);
    xTaskCreatePinnedToCore(publish_task, "publish", 4 * 1024, NULL, 4, &s_publish_task, 0);

    mic_set_pcm16_callback(on_pcm16);
    mic_init_and_start();

    mqtt_init();
    wifi_init_sta();

    ESP_LOGI(TAG, "started, publishing to %s on %s", CONFIG_STUDY_MQTT_TOPIC,
             CONFIG_STUDY_MQTT_URI);
}
