/*
 * Receiver for the STM32 sensor hub link (UART, 921600 8N1, ASCII lines).
 *
 * Line format, one per 100 ms:
 *   RMS:<vib_rms_g>,P:<0|1>,S:<status>[,T:<degC>,H:<%RH>,L:<lux>]\n
 * RMS and P are mandatory; the other fields are optional.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#ifndef STM32_UART_PORT
#define STM32_UART_PORT      UART_NUM_1   /* UART0 is the log console */
#endif
#ifndef STM32_UART_BAUD
#define STM32_UART_BAUD      921600
#endif
#ifndef STM32_UART_RX_PIN
#define STM32_UART_RX_PIN    18
#endif
#ifndef STM32_UART_TX_PIN
#define STM32_UART_TX_PIN    17
#endif
#define STM32_UART_BUF_SIZE  2048

/* Status bits reported by the sensor hub (field S) */
#define STM32_ST_IMU_FAULT     0x01   /* MPU6050 not responding */
#define STM32_ST_RADAR_FAULT   0x02   /* No valid LD2410 frame for 1 s */
#define STM32_ST_DHT_FAULT     0x04   /* DHT22 read failed 3 times in a row */
#define STM32_ST_LIGHT_FAULT   0x08   /* BH1750 not responding */

typedef struct {
    float    rms;        /* High-passed acceleration RMS, g */
    uint8_t  presence;   /* LD2410 presence, 0 or 1 */
    uint8_t  status;     /* STM32_ST_* bits */
    bool     has_env;    /* T/H/L fields present */
    float    temp_c;
    float    hum_pct;
    float    lux;
    uint32_t seq;        /* Incremented per valid line */
    int64_t  ts_us;      /* Receive time, esp_timer_get_time() */
} stm32_pkt_t;

/* Install the UART driver and start the reader task. */
int stm32_link_init(void);

/* Copy the latest packet. Returns false if no valid line has been received yet. */
bool stm32_link_get_latest(stm32_pkt_t *out);

/* Number of malformed lines dropped since start-up. */
uint32_t stm32_link_dropped(void);

/* Parse one line (without the newline). Exposed for unit tests. */
bool stm32_link_parse_line(const char *line, stm32_pkt_t *out);

#ifdef __cplusplus
}
#endif
