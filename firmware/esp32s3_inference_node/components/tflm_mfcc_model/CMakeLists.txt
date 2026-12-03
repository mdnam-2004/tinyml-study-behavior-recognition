idf_component_register(
    SRCS "tflm_mfcc_model.cpp"
    INCLUDE_DIRS "."
    EMBED_FILES "${CMAKE_CURRENT_LIST_DIR}/../../../../model/model_1dcnn_int8.tflite"
)
