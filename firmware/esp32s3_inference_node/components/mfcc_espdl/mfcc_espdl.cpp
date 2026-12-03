#include "mfcc_espdl.h"

#include <cstring>

#include "esp_log.h"

#include "dl_mfcc.hpp"
#include "dl_speech_features.hpp"

static const char *TAG = "MFCC";

static constexpr int SR      = 16000;
static constexpr int WIN_LEN = 400;   /* 25 ms */
static constexpr int HOP     = 160;   /* 10 ms */

static dl::audio::MFCC *s_mfcc = nullptr;

int mfcc_expected_frames_2s(void)
{
    return MFCC_FRAMES;
}

bool mfcc_init(void)
{
    if (s_mfcc) {
        return true;
    }

    dl::audio::SpeechFeatureConfig cfg;
    cfg.sample_rate      = SR;
    cfg.frame_length     = 25;
    cfg.frame_shift      = 10;
    cfg.num_mel_bins     = 40;
    cfg.num_ceps         = MFCC_CEPS;
    cfg.preemphasis      = 0.97f;
    cfg.cepstral_lifter  = 22.0f;
    cfg.window_type      = dl::audio::WinType::HANNING;
    cfg.low_freq         = 50.0f;
    cfg.high_freq        = 7600.0f;
    cfg.use_power        = true;          /* power spectrum */
    cfg.use_log_fbank    = 1;             /* natural log */
    cfg.log_epsilon      = 1.1920928955078125e-07f;
    cfg.remove_dc_offset = true;
    cfg.raw_energy       = true;
    cfg.use_energy       = false;

    s_mfcc = new dl::audio::MFCC(cfg);
    if (!s_mfcc) {
        ESP_LOGE(TAG, "MFCC allocation failed");
        return false;
    }
    return true;
}

bool mfcc_2s_198x20_match_train(const int16_t *pcm_32000, float *out_198x20)
{
    if (!s_mfcc) {
        ESP_LOGE(TAG, "mfcc_init() not called");
        return false;
    }
    if (!pcm_32000 || !out_198x20) {
        return false;
    }

    float feat[MFCC_CEPS];
    int16_t prev = 0;   /* pre-emphasis history, reset per window */

    for (int i = 0; i < MFCC_FRAMES; i++) {
        const int16_t *frame = pcm_32000 + i * HOP;
        if (s_mfcc->process_frame(frame, WIN_LEN, feat, prev) != ESP_OK) {
            return false;
        }
        prev = frame[WIN_LEN - 1];
        std::memcpy(out_198x20 + i * MFCC_CEPS, feat, sizeof(feat));
    }
    return true;
}
