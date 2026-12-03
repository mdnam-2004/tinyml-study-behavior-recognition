#include "ld2410.h"

#include <string.h>

/*
 * Report frame:  F4 F3 F2 F1 | len (LE16) | body[len] | F8 F7 F6 F5
 * Body:          type (0x01 engineering, 0x02 basic) | 0xAA | target data | 0x55 | 0x00
 * Target data:   state, move dist (LE16), move energy, static dist (LE16),
 *                static energy, detect dist (LE16)
 * Engineering:   + N move, N static, move energies[N+1], static energies[M+1], 2 extra bytes
 */
#define RX_BUF_SIZE     128
#define BODY_MAX        64

#define TYPE_ENGINEERING 0x01
#define TYPE_BASIC       0x02

typedef enum { P_HDR, P_LEN_L, P_LEN_H, P_BODY, P_TAIL } parse_state_t;

static const uint8_t HDR[4]  = { 0xF4, 0xF3, 0xF2, 0xF1 };
static const uint8_t TAIL[4] = { 0xF8, 0xF7, 0xF6, 0xF5 };

static UART_HandleTypeDef *s_huart;
static uint8_t  s_rx[RX_BUF_SIZE];
static uint16_t s_rx_pos;

static parse_state_t s_ps;
static uint8_t  s_match;
static uint16_t s_len;
static uint16_t s_body_idx;
static uint8_t  s_body[BODY_MAX];

static volatile ld2410_frame_t s_latest;
static volatile uint32_t s_latest_tick;
static volatile bool     s_has_latest;
static volatile uint32_t s_frames;
static volatile uint32_t s_errors;

static uint16_t le16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (p[1] << 8));
}

static bool decode_body(const uint8_t *b, uint16_t len, ld2410_frame_t *f)
{
    if (len < 13 || b[1] != 0xAA || b[len - 2] != 0x55 || b[len - 1] != 0x00) {
        return false;
    }
    if (b[0] != TYPE_ENGINEERING && b[0] != TYPE_BASIC) {
        return false;
    }

    memset(f, 0, sizeof(*f));
    f->target_state   = b[2];
    f->move_dist_cm   = le16(&b[3]);
    f->move_energy    = b[5];
    f->static_dist_cm = le16(&b[6]);
    f->static_energy  = b[8];
    f->detect_dist_cm = le16(&b[9]);

    if (b[0] == TYPE_ENGINEERING) {
        uint8_t nm = (uint8_t)(b[11] + 1);
        uint8_t ns = (uint8_t)(b[12] + 1);
        if (nm > LD2410_MAX_GATES || ns > LD2410_MAX_GATES || 13u + nm + ns + 2u > len) {
            return false;
        }
        f->engineering    = true;
        f->n_move_gates   = nm;
        f->n_static_gates = ns;
        memcpy(f->move_gate, &b[13], nm);
        memcpy(f->static_gate, &b[13 + nm], ns);
    }
    return true;
}

static void parse_byte(uint8_t c)
{
    switch (s_ps) {
    case P_HDR:
        if (c == HDR[s_match]) {
            if (++s_match == sizeof(HDR)) {
                s_ps = P_LEN_L;
            }
        } else {
            s_match = (c == HDR[0]) ? 1 : 0;
        }
        break;

    case P_LEN_L:
        s_len = c;
        s_ps = P_LEN_H;
        break;

    case P_LEN_H:
        s_len |= (uint16_t)(c << 8);
        if (s_len < 4 || s_len > BODY_MAX) {
            s_errors++;
            s_ps = P_HDR;
            s_match = 0;
        } else {
            s_body_idx = 0;
            s_ps = P_BODY;
        }
        break;

    case P_BODY:
        s_body[s_body_idx++] = c;
        if (s_body_idx == s_len) {
            s_match = 0;
            s_ps = P_TAIL;
        }
        break;

    case P_TAIL:
        if (c != TAIL[s_match]) {
            s_errors++;
            s_ps = P_HDR;
            s_match = (c == HDR[0]) ? 1 : 0;
        } else if (++s_match == sizeof(TAIL)) {
            ld2410_frame_t f;
            if (decode_body(s_body, s_len, &f)) {
                s_latest = f;
                s_latest_tick = HAL_GetTick();
                s_has_latest = true;
                s_frames++;
            } else {
                s_errors++;
            }
            s_ps = P_HDR;
            s_match = 0;
        }
        break;
    }
}

static void start_rx(void)
{
    s_rx_pos = 0;
    s_ps = P_HDR;
    s_match = 0;
    HAL_UARTEx_ReceiveToIdle_DMA(s_huart, s_rx, RX_BUF_SIZE);
}

void LD2410_Init(UART_HandleTypeDef *huart)
{
    s_huart = huart;
    start_rx();
    LD2410_RequestEngineeringMode();
}

void LD2410_OnRxEvent(UART_HandleTypeDef *huart, uint16_t pos)
{
    if (huart != s_huart || pos > RX_BUF_SIZE) {
        return;
    }
    /* Circular DMA: consume [s_rx_pos, pos), wrapping at the buffer end */
    while (s_rx_pos != pos) {
        parse_byte(s_rx[s_rx_pos]);
        if (++s_rx_pos == RX_BUF_SIZE) {
            s_rx_pos = 0;
            if (pos == RX_BUF_SIZE) {
                break;
            }
        }
    }
}

void LD2410_OnError(UART_HandleTypeDef *huart)
{
    if (huart != s_huart) {
        return;
    }
    s_errors++;
    HAL_UART_AbortReceive(s_huart);
    start_rx();
}

static void send_cmd(const uint8_t *cmd, uint16_t len)
{
    HAL_UART_Transmit(s_huart, (uint8_t *)cmd, len, 20);
    HAL_Delay(50);
}

void LD2410_RequestEngineeringMode(void)
{
    static const uint8_t enable_cfg[]  = { 0xFD, 0xFC, 0xFB, 0xFA, 0x04, 0x00, 0xFF, 0x00,
                                           0x01, 0x00, 0x04, 0x03, 0x02, 0x01 };
    static const uint8_t engineering[] = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0x62, 0x00,
                                           0x04, 0x03, 0x02, 0x01 };
    static const uint8_t end_cfg[]     = { 0xFD, 0xFC, 0xFB, 0xFA, 0x02, 0x00, 0xFE, 0x00,
                                           0x04, 0x03, 0x02, 0x01 };
    if (!s_huart) {
        return;
    }
    send_cmd(enable_cfg, sizeof(enable_cfg));
    send_cmd(engineering, sizeof(engineering));
    send_cmd(end_cfg, sizeof(end_cfg));
}

bool LD2410_GetLatest(ld2410_frame_t *out, uint32_t *age_ms)
{
    if (!s_has_latest) {
        return false;
    }
    __disable_irq();
    *out = s_latest;
    uint32_t t = s_latest_tick;
    __enable_irq();
    if (age_ms) {
        *age_ms = HAL_GetTick() - t;
    }
    return true;
}

uint32_t LD2410_FrameCount(void)
{
    return s_frames;
}

uint32_t LD2410_ErrorCount(void)
{
    return s_errors;
}
