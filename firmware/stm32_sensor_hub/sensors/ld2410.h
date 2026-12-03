/*
 * HLK-LD2410 24 GHz presence radar (UART 256000 8N1).
 *
 * Reception uses circular DMA with idle-line events; a byte-level state machine
 * validates header, length, frame type, head/tail markers and the footer.
 * The driver switches the radar to engineering mode to get per-gate energies.
 */
#ifndef LD2410_H
#define LD2410_H

#include <stdbool.h>
#include <stdint.h>
#include "stm32f1xx_hal.h"

#define LD2410_MAX_GATES   9

typedef struct {
    uint8_t  target_state;      /* 0 none, 1 moving, 2 static, 3 both */
    uint16_t move_dist_cm;
    uint8_t  move_energy;       /* 0..100 */
    uint16_t static_dist_cm;
    uint8_t  static_energy;     /* 0..100 */
    uint16_t detect_dist_cm;
    bool     engineering;       /* Per-gate energies valid */
    uint8_t  n_move_gates;
    uint8_t  n_static_gates;
    uint8_t  move_gate[LD2410_MAX_GATES];
    uint8_t  static_gate[LD2410_MAX_GATES];
} ld2410_frame_t;

/* Start DMA reception and request engineering mode. */
void LD2410_Init(UART_HandleTypeDef *huart);

/* Forward HAL_UARTEx_RxEventCallback here (pos = DMA write index). */
void LD2410_OnRxEvent(UART_HandleTypeDef *huart, uint16_t pos);

/* Forward HAL_UART_ErrorCallback here: restarts reception after a UART error. */
void LD2410_OnError(UART_HandleTypeDef *huart);

/* Latest valid frame. Returns false if none was received yet. */
bool LD2410_GetLatest(ld2410_frame_t *out, uint32_t *age_ms);

/* Send the configuration sequence that enables engineering mode. */
void LD2410_RequestEngineeringMode(void);

uint32_t LD2410_FrameCount(void);
uint32_t LD2410_ErrorCount(void);

#endif /* LD2410_H */
