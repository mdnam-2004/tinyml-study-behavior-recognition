/*
 * MFCC front end (ESP-DL) matching the training pipeline:
 * 16 kHz, 25 ms Hann window, 10 ms hop, 40 mel bins, 20 cepstra, lifter 22.
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MFCC_WINDOW_SAMPLES  32000   /* 2.0 s at 16 kHz */
#define MFCC_FRAMES          198
#define MFCC_CEPS            20

/* Number of MFCC frames produced from a 2 s window. */
int mfcc_expected_frames_2s(void);

/* Create the MFCC engine. Call once at start-up. */
bool mfcc_init(void);

/*
 * Compute a [198 x 20] float32 feature matrix (row-major) from 2 s of PCM16.
 * The pre-emphasis state is reset for every window, as in training.
 */
bool mfcc_2s_198x20_match_train(const int16_t *pcm_32000, float *out_198x20);

#ifdef __cplusplus
}
#endif
