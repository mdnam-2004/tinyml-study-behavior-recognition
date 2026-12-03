/*
 * Line parser for the STM32 sensor hub link. No ESP-IDF dependencies, so it
 * is also built by the host unit test (test/test_stm32_link_parse.c).
 */
#include "stm32_link.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

#define LINK_LINE_MAX 128

static bool parse_float(const char *s, float *out)
{
    char *end = NULL;
    float v = strtof(s, &end);
    if (end == s || *end != '\0' || !isfinite(v)) {
        return false;
    }
    *out = v;
    return true;
}

bool stm32_link_parse_line(const char *line, stm32_pkt_t *out)
{
    char buf[LINK_LINE_MAX];
    size_t n = 0;
    while (n < sizeof(buf) && line[n] != '\0') {
        n++;
    }
    if (n == 0 || n >= sizeof(buf)) {
        return false;
    }
    memcpy(buf, line, n + 1);

    stm32_pkt_t p;
    memset(&p, 0, sizeof(p));
    bool has_rms = false, has_p = false;
    int env_fields = 0;

    for (char *tok = buf, *next; tok; tok = next) {
        char *comma = strchr(tok, ',');
        next = NULL;
        if (comma) {
            *comma = '\0';
            next = comma + 1;
        }
        while (*tok == ' ') tok++;
        char *colon = strchr(tok, ':');
        if (!colon) {
            return false;
        }
        *colon = '\0';
        const char *key = tok;
        const char *val = colon + 1;
        float v;
        if (!parse_float(val, &v)) {
            return false;
        }

        if (strcmp(key, "RMS") == 0) {
            if (v < 0.0f) return false;
            p.rms = v;
            has_rms = true;
        } else if (strcmp(key, "P") == 0) {
            if (v != 0.0f && v != 1.0f) return false;
            p.presence = (uint8_t)v;
            has_p = true;
        } else if (strcmp(key, "S") == 0) {
            if (v < 0.0f || v > 255.0f) return false;
            p.status = (uint8_t)v;
        } else if (strcmp(key, "T") == 0) {
            p.temp_c = v;
            env_fields++;
        } else if (strcmp(key, "H") == 0) {
            p.hum_pct = v;
            env_fields++;
        } else if (strcmp(key, "L") == 0) {
            p.lux = v;
            env_fields++;
        }
        /* Unknown keys are ignored for forward compatibility */
    }

    if (!has_rms || !has_p) {
        return false;
    }
    p.has_env = (env_fields == 3);
    *out = p;
    return true;
}
