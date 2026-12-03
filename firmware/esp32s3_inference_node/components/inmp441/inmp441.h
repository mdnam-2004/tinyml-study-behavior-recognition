/*
 * INMP441 I2S MEMS microphone driver (16 kHz, mono, PCM16 output).
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MIC_SAMPLE_RATE_HZ   16000
#define MIC_FRAME_SAMPLES    512

typedef struct {
    float    rms_frame;     /* RMS of the last frame, PCM16 units */
    int16_t  peak_frame;    /* Absolute peak of the last frame */
    uint32_t frame_index;
    uint32_t time_ms;
} mic_debug_t;

/* Called from the microphone task with one frame of filtered PCM16 samples. */
typedef void (*mic_pcm16_cb_t)(const int16_t *pcm, int n);

void mic_set_pcm16_callback(mic_pcm16_cb_t cb);

/* Configure I2S and start the capture task. */
void mic_init_and_start(void);

/* Last frame statistics. Returns false before the first frame. */
bool mic_get_debug(mic_debug_t *out);

/*
 * True while the microphone is considered faulty: I2S read errors or a data
 * line stuck at a constant level (disconnected or unpowered microphone).
 */
bool mic_is_faulty(void);

#ifdef __cplusplus
}
#endif
