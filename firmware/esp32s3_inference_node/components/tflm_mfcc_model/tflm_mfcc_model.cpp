#include "tflm_mfcc_model.h"

#include <cmath>
#include <cstdint>

#include "esp_heap_caps.h"
#include "esp_log.h"

#include "tensorflow/lite/micro/micro_interpreter.h"
#include "tensorflow/lite/micro/micro_mutable_op_resolver.h"
/* esp-tflite-micro >= 1.4 moved the flatbuffer schema under micro/ */
#if __has_include("tensorflow/lite/micro/schema/schema_generated.h")
#include "tensorflow/lite/micro/schema/schema_generated.h"
#else
#include "tensorflow/lite/schema/schema_generated.h"
#endif

static const char *TAG = "TFLM";

/* model_1dcnn_int8.tflite embedded by CMake (EMBED_FILES) */
extern const uint8_t model_start[] asm("_binary_model_1dcnn_int8_tflite_start");
extern const uint8_t model_end[]   asm("_binary_model_1dcnn_int8_tflite_end");

static constexpr int    kFrames = 198;
static constexpr int    kCeps   = 20;
static constexpr size_t kTensorArenaSize = 900 * 1024;

static uint8_t *s_arena;
static tflite::MicroInterpreter *s_interpreter;
static TfLiteTensor *s_in;
static TfLiteTensor *s_out;

static bool alloc_arena()
{
    /* PSRAM first, internal RAM as fallback */
    s_arena = static_cast<uint8_t *>(
        heap_caps_malloc(kTensorArenaSize, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!s_arena) {
        s_arena = static_cast<uint8_t *>(
            heap_caps_malloc(kTensorArenaSize, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT));
    }
    return s_arena != nullptr;
}

bool tflm_mfcc_model_init(void)
{
    const tflite::Model *model = tflite::GetModel(model_start);
    if (model->version() != TFLITE_SCHEMA_VERSION) {
        ESP_LOGE(TAG, "schema mismatch: model %lu, runtime %d",
                 (unsigned long)model->version(), TFLITE_SCHEMA_VERSION);
        return false;
    }

    static tflite::MicroMutableOpResolver<9> resolver;
    resolver.AddQuantize();
    resolver.AddDequantize();
    resolver.AddExpandDims();
    resolver.AddConv2D();
    resolver.AddReshape();
    resolver.AddMaxPool2D();
    resolver.AddMean();
    resolver.AddFullyConnected();
    resolver.AddSoftmax();

    if (!alloc_arena()) {
        ESP_LOGE(TAG, "tensor arena allocation failed (%u bytes)", (unsigned)kTensorArenaSize);
        return false;
    }

    static tflite::MicroInterpreter interpreter(model, resolver, s_arena, kTensorArenaSize);
    s_interpreter = &interpreter;
    if (s_interpreter->AllocateTensors() != kTfLiteOk) {
        ESP_LOGE(TAG, "AllocateTensors failed (missing op or arena too small)");
        return false;
    }

    s_in  = s_interpreter->input(0);
    s_out = s_interpreter->output(0);

    if (s_in->type != kTfLiteInt8 || s_in->dims->size != 3 || s_in->dims->data[0] != 1 ||
        s_in->dims->data[1] != kFrames || s_in->dims->data[2] != kCeps) {
        ESP_LOGE(TAG, "unexpected input tensor, expected int8 [1,%d,%d]", kFrames, kCeps);
        return false;
    }
    if (s_out->type != kTfLiteInt8 || s_out->dims->size != 2 || s_out->dims->data[0] != 1 ||
        s_out->dims->data[1] != TFLM_N_CLASSES) {
        ESP_LOGE(TAG, "unexpected output tensor, expected int8 [1,%d]", TFLM_N_CLASSES);
        return false;
    }

    ESP_LOGI(TAG, "model %u bytes, arena used %u of %u bytes",
             (unsigned)(model_end - model_start),
             (unsigned)s_interpreter->arena_used_bytes(), (unsigned)kTensorArenaSize);
    return true;
}

bool tflm_mfcc_model_infer(const float *mfcc_198x20, float *out_prob_5)
{
    if (!s_interpreter || !mfcc_198x20 || !out_prob_5) {
        return false;
    }

    const float in_scale = s_in->params.scale;
    const int   in_zero  = s_in->params.zero_point;
    int8_t *dst = s_in->data.int8;
    for (int i = 0; i < kFrames * kCeps; i++) {
        int32_t q = static_cast<int32_t>(lrintf(mfcc_198x20[i] / in_scale)) + in_zero;
        if (q < -128) q = -128;
        if (q > 127)  q = 127;
        dst[i] = static_cast<int8_t>(q);
    }

    if (s_interpreter->Invoke() != kTfLiteOk) {
        ESP_LOGE(TAG, "Invoke failed");
        return false;
    }

    const float out_scale = s_out->params.scale;
    const int   out_zero  = s_out->params.zero_point;
    for (int i = 0; i < TFLM_N_CLASSES; i++) {
        out_prob_5[i] = (s_out->data.int8[i] - out_zero) * out_scale;
    }
    return true;
}
