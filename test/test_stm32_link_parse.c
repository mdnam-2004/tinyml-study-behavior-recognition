/*
 * Host unit test for the STM32 -> ESP32 link parser.
 *   cc -std=c11 -Wall -Wextra -I firmware/esp32s3_inference_node/components/stm32_link \
 *      test/test_stm32_link_parse.c \
 *      firmware/esp32s3_inference_node/components/stm32_link/stm32_link_parse.c -lm
 */
#include <math.h>
#include <stdio.h>

#include "stm32_link.h"

static int failures;

#define CHECK(cond)                                                    \
    do {                                                               \
        if (!(cond)) {                                                 \
            printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #cond);     \
            failures++;                                                \
        }                                                              \
    } while (0)

static int near(float a, float b)
{
    return fabsf(a - b) < 1e-4f;
}

int main(void)
{
    stm32_pkt_t p;

    /* Full line from the current hub firmware */
    CHECK(stm32_link_parse_line("RMS:0.002150,P:1,S:0,T:27.5,H:61.0,L:320", &p));
    CHECK(near(p.rms, 0.00215f) && p.presence == 1 && p.status == 0);
    CHECK(p.has_env && near(p.temp_c, 27.5f) && near(p.hum_pct, 61.0f) && near(p.lux, 320.0f));

    /* Legacy two-field line */
    CHECK(stm32_link_parse_line("RMS:0.004000,P:0", &p));
    CHECK(p.presence == 0 && p.status == 0 && !p.has_env);

    /* Faulty DHT22: T/H omitted, status bit set */
    CHECK(stm32_link_parse_line("RMS:0.000000,P:1,S:4,L:12", &p));
    CHECK(p.status == STM32_ST_DHT_FAULT && !p.has_env);

    /* Spaces after commas and unknown keys are accepted */
    CHECK(stm32_link_parse_line("RMS:0.001, P:1, X:9", &p));

    /* Rejected lines */
    CHECK(!stm32_link_parse_line("", &p));
    CHECK(!stm32_link_parse_line("P:1", &p));                 /* RMS missing */
    CHECK(!stm32_link_parse_line("RMS:0.001", &p));           /* P missing */
    CHECK(!stm32_link_parse_line("RMS:0.001,P:2", &p));       /* invalid presence */
    CHECK(!stm32_link_parse_line("RMS:-1,P:1", &p));          /* negative RMS */
    CHECK(!stm32_link_parse_line("RMS:0.0x1,P:1", &p));       /* trailing garbage */
    CHECK(!stm32_link_parse_line("RMS:nan,P:1", &p));         /* not finite */
    CHECK(!stm32_link_parse_line("RMS:0.001,P:1,S:300", &p)); /* status out of range */
    CHECK(!stm32_link_parse_line("RMS0.001,P:1", &p));        /* missing colon */

    if (failures == 0) {
        printf("PASS: stm32_link parser\n");
    }
    return failures ? 1 : 0;
}
