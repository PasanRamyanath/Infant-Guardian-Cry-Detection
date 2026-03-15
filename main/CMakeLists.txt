# CMakeLists.txt for main component (ESP-IDF style)

# Gather all Edge Impulse SDK sources
file(GLOB_RECURSE EI_SDK_SOURCES 
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/dsp/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/CMSIS/NN/Source/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/CMSIS/DSP/Source/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/kernels/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/kernels/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/kernels/internal/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/*.c"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/kernels/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/kernels/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/memory_planner/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/micro/memory_planner/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/core/api/*.cpp"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow/lite/core/api/*.cc"
    "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/porting/espressif/*.cpp"
)

# TFLite model sources
file(GLOB TFLITE_MODEL_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/../tflite-model/*.cpp"
)

# Main application source
set(MAIN_SOURCES
    main.cpp
)

# Register component with ESP-IDF
idf_component_register(
    SRCS 
        ${MAIN_SOURCES}
        ${EI_SDK_SOURCES}
        ${TFLITE_MODEL_SOURCES}
    INCLUDE_DIRS
        "${CMAKE_CURRENT_SOURCE_DIR}/.."
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/classifier"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/dsp"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/porting"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/CMSIS/Core/Include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/CMSIS/DSP/Include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/CMSIS/NN/Include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/tensorflow"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/third_party/flatbuffers/include"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/third_party/gemmlowp"
        "${CMAKE_CURRENT_SOURCE_DIR}/../edge-impulse-sdk/third_party/ruy"
        "${CMAKE_CURRENT_SOURCE_DIR}/../model-parameters"
        "${CMAKE_CURRENT_SOURCE_DIR}/../tflite-model"
    REQUIRES
        driver
        esp_driver_i2s
        esp_wifi
        esp_event
        esp_netif
        mqtt
        esp-tls
        esp_http_client
        nvs_flash
        esp_timer
)

# Compiler definitions for Edge Impulse
target_compile_definitions(${COMPONENT_LIB} PUBLIC
    EI_PORTING_ESPRESSIF=1
    EI_CLASSIFIER_TFLITE_ENABLE_ESP_NN=0
    __XTENSA__=1
    ESP32=1
    EIDSP_USE_CMSIS_DSP=0
    EIDSP_LOAD_CMSIS_DSP_SOURCES=0
    EIDSP_USE_ESP_DSP=0
    EI_CLASSIFIER_ALLOCATION_STATIC=1
)

# Optimization flags for Edge Impulse
target_compile_options(${COMPONENT_LIB} PRIVATE
    -Wno-maybe-uninitialized
    -Wno-uninitialized
    -Wno-error=uninitialized
    -Wno-missing-field-initializers
    -Wno-type-limits
    -Wno-unused-function
)
