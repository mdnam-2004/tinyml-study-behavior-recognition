/*
 * INT8 1D-CNN audio classifier (TensorFlow Lite Micro).
 * Input [1, 198, 20] int8 MFCC, output [1, 5] int8 class scores.
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

#define TFLM_N_CLASSES 5

/* Load the embedded model, allocate the tensor arena and check the I/O shapes. */
bool tflm_mfcc_model_init(void);

/* Quantize the float MFCC matrix, run the model and dequantize the outputs. */
bool tflm_mfcc_model_infer(const float *mfcc_198x20, float *out_prob_5);

#ifdef __cplusplus
}
#endif
