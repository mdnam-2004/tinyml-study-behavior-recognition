/*
 * Study dashboard server (ESP32-S3).
 *
 * Serves the Pomodoro dashboard (main/web/index.html). The browser subscribes
 * to the behavior topic over MQTT/WebSocket and sends Pomodoro events back to
 * this board, which shows them on the on-board RGB LED:
 *
 *   GET /cmd?c=S   study phase started   green
 *   GET /cmd?c=B   break phase started   light blue
 *   GET /cmd?c=F   phase finished        magenta
 *   GET /cmd?c=W   distraction warning   3 red blinks
 *   GET /cmd?c=E   session ended         off
 *   GET /ping      uptime check
 */
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "esp_event.h"
#include "esp_http_server.h"
#include "esp_log.h"
#include "esp_netif.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "nvs_flash.h"

#include "rgb_led.h"

static const char *TAG = "DASHBOARD";

extern const char index_html_start[] asm("_binary_index_html_start");
extern const char index_html_end[]   asm("_binary_index_html_end");

#define WIFI_RETRY_MAX_DELAY_MS 30000

static int s_retry_delay_ms = 500;
static esp_timer_handle_t s_retry_timer;

static void wifi_retry_cb(void *arg)
{
    (void)arg;
    esp_wifi_connect();
}

/* ---------------- HTTP handlers ---------------- */

static esp_err_t handle_index(httpd_req_t *req)
{
    /* EMBED_TXTFILES appends a NUL terminator that must not be sent */
    size_t len = (size_t)(index_html_end - index_html_start) - 1;
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, index_html_start, len);
}

static esp_err_t handle_ping(httpd_req_t *req)
{
    char json[64];
    int n = snprintf(json, sizeof(json), "{\"msg\":\"pong\",\"uptime_ms\":%" PRIu64 "}\n",
                     (uint64_t)(esp_timer_get_time() / 1000));
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, n);
}

static esp_err_t send_json(httpd_req_t *req, const char *status, const char *body)
{
    httpd_resp_set_status(req, status);
    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_sendstr(req, body);
}

static esp_err_t handle_cmd(httpd_req_t *req)
{
    char query[32];
    char value[4];

    if (httpd_req_get_url_query_str(req, query, sizeof(query)) != ESP_OK ||
        httpd_query_key_value(query, "c", value, sizeof(value)) != ESP_OK) {
        return send_json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"missing c\"}\n");
    }

    char c = value[0];
    if (c >= 'a' && c <= 'z') {
        c = (char)(c - 'a' + 'A');
    }

    esp_err_t err;
    switch (c) {
    case 'S': err = rgb_led_set(120, 200, 0);          break;
    case 'B': err = rgb_led_set(173, 216, 230);        break;
    case 'F': err = rgb_led_set(180, 0, 160);          break;
    case 'W': err = rgb_led_blink(255, 0, 0, 3, 300);  break;
    case 'E': err = rgb_led_off();                     break;
    default:
        ESP_LOGW(TAG, "unknown command '%c'", c);
        return send_json(req, "400 Bad Request", "{\"ok\":false,\"err\":\"unknown c\"}\n");
    }

    ESP_LOGI(TAG, "command %c", c);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "LED: %s", esp_err_to_name(err));
    }
    return send_json(req, "200 OK", "{\"ok\":true}\n");
}

static void start_webserver(void)
{
    httpd_config_t config = HTTPD_DEFAULT_CONFIG();
    config.lru_purge_enable = true;

    httpd_handle_t server = NULL;
    ESP_ERROR_CHECK(httpd_start(&server, &config));

    static const httpd_uri_t routes[] = {
        { .uri = "/",     .method = HTTP_GET, .handler = handle_index },
        { .uri = "/ping", .method = HTTP_GET, .handler = handle_ping },
        { .uri = "/cmd",  .method = HTTP_GET, .handler = handle_cmd },
    };
    for (size_t i = 0; i < sizeof(routes) / sizeof(routes[0]); i++) {
        ESP_ERROR_CHECK(httpd_register_uri_handler(server, &routes[i]));
    }
    ESP_LOGI(TAG, "HTTP server started on port %d", config.server_port);
}

/* ---------------- Wi-Fi ---------------- */

static void wifi_event_handler(void *arg, esp_event_base_t base, int32_t id, void *data)
{
    (void)arg;

    if (base == WIFI_EVENT && id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (base == WIFI_EVENT && id == WIFI_EVENT_STA_DISCONNECTED) {
        /* Retry forever with exponential back-off, without blocking the event loop */
        ESP_LOGW(TAG, "Wi-Fi disconnected, retry in %d ms", s_retry_delay_ms);
        esp_timer_start_once(s_retry_timer, (uint64_t)s_retry_delay_ms * 1000);
        if (s_retry_delay_ms < WIFI_RETRY_MAX_DELAY_MS) {
            s_retry_delay_ms *= 2;
        }
    } else if (base == IP_EVENT && id == IP_EVENT_STA_GOT_IP) {
        const ip_event_got_ip_t *e = (const ip_event_got_ip_t *)data;
        ESP_LOGI(TAG, "dashboard at http://" IPSTR "/", IP2STR(&e->ip_info.ip));
        s_retry_delay_ms = 500;
        rgb_led_blink(0, 0, 80, 2, 200);
    }
}

static void wifi_init_sta(void)
{
    const esp_timer_create_args_t retry_args = { .callback = wifi_retry_cb, .name = "wifi_retry" };
    ESP_ERROR_CHECK(esp_timer_create(&retry_args, &s_retry_timer));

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
            .pmf_cfg = { .capable = true, .required = false },
        },
    };
    strlcpy((char *)cfg.sta.ssid, CONFIG_DASH_WIFI_SSID, sizeof(cfg.sta.ssid));
    strlcpy((char *)cfg.sta.password, CONFIG_DASH_WIFI_PASSWORD, sizeof(cfg.sta.password));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &cfg));
    ESP_ERROR_CHECK(esp_wifi_start());
}

void app_main(void)
{
    esp_err_t err = nvs_flash_init();
    if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        err = nvs_flash_init();
    }
    ESP_ERROR_CHECK(err);

    ESP_ERROR_CHECK(rgb_led_init(CONFIG_DASH_RGB_LED_GPIO));
    rgb_led_set(0, 0, 40);   /* dim blue while booting */

    wifi_init_sta();
    start_webserver();
}
