# Infant Guardian — Baby Cry Detection (Edge Impulse C++ Library)

Infant Guardian is a portable C++ library export generated from Edge Impulse for on-device baby-cry detection. It bundles the Edge Impulse inferencing SDK (feature extraction + inference) and a compiled TensorFlow Lite Micro model trained to distinguish between "crying" and "noise" from 16 kHz mono audio.

This repository is intended to be embedded into your own application (Zephyr RTOS, bare-metal, POSIX, or other embedded platforms). It does not provide a standalone executable by itself; instead, it provides sources and headers to add to your project and call the classifier APIs.


## Features

- Audio classification on-device: "crying" vs. "noise".
- 16 kHz mono audio, ~1 s model window, Spectrogram DSP.
- EON-compiled TensorFlow Lite Micro graph for small footprint.
- Cross-platform Edge Impulse SDK with many porting layers (Zephyr, Arduino, Mbed, POSIX, etc.).


## Model Specs (from `model-parameters`)

- Project: `Baby-cry-detector Mandy Madongyi` (ID: 825826)
- Classes: `crying`, `noise`
- Sensor: Microphone (audio)
- Sample rate: 16,000 Hz
- Model window: 16,000 samples (≈1.0 s)
- DSP: Spectrogram
  - Frame length: 20 ms
  - Frame stride: 10 ms
  - FFT length: 128
  - Noise floor: −52 dB
- NN input frame size: 6,435 features
- Output: 2 logits/probabilities (float32)
- Default threshold: 0.6 (see `EI_CLASSIFIER_THRESHOLD`)
- TFLM arena (approx.): 126,803 bytes (`EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE`)

Source of truth: `model-parameters/model_metadata.h` and `model-parameters/model_variables.h`.


## Repository Layout

- `edge-impulse-sdk/`: Edge Impulse Inference SDK (headers and sources).
- `model-parameters/`: Auto-generated project configuration and impulse definition.
- `tflite-model/`: Compiled model graph sources (`*_compiled.cpp/.h`).
- `CMakeLists.txt`: Helper CMake that adds model sources to an `app` target and wires Zephyr-specific options.
- `README.txt`: Minimal upstream README from Edge Impulse export.


## How To Use

You typically consume this repo in one of two ways:

1) Zephyr application (recommended if you’re using Zephyr)
- Your Zephyr app defines an `app` target; this repo’s `CMakeLists.txt` expects that and will attach the model sources and include paths.
- Add this repository as a subdirectory of your app, or vendor it as a module.

Example `CMakeLists.txt` (Zephyr):

```cmake
cmake_minimum_required(VERSION 3.20)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(infant_guardian)

# Your application sources
target_sources(app PRIVATE src/main.c)

# Bring in the Infant-Guardian library
add_subdirectory(${CMAKE_CURRENT_LIST_DIR}/Infant-Guardian)
```

Build (PowerShell example):

```powershell
$env:ZEPHYR_BASE  # make sure your Zephyr env is set
cmake -S . -B build -G "Ninja" -DBOARD=native_posix
cmake --build build
```

2) Generic CMake or other build systems (non‑Zephyr)
- You can directly compile the model sources in `tflite-model/*.cpp` and include the SDK headers.
- Note: This repo’s top-level `CMakeLists.txt` includes a Zephyr helper; if you are not using Zephyr, either:
  - Include the sources manually in your own build, or
  - Define an `app` target before adding this directory and accept the Zephyr include (it’s inert on non-Zephyr as long as paths resolve), or
  - Copy only the needed folders into your project.

Minimal CMake snippet (non‑Zephyr):

```cmake
cmake_minimum_required(VERSION 3.15)
project(infant_guardian_example CXX)
set(CMAKE_CXX_STANDARD 11)

add_executable(app src/main.cpp)

# Add include dirs for SDK + model
target_include_directories(app PRIVATE
    ${CMAKE_CURRENT_LIST_DIR}/Infant-Guardian
    ${CMAKE_CURRENT_LIST_DIR}/Infant-Guardian/edge-impulse-sdk
)

# Add model sources
file(GLOB MODEL_SOURCES "${CMAKE_CURRENT_LIST_DIR}/Infant-Guardian/tflite-model/*.cpp")
target_sources(app PRIVATE ${MODEL_SOURCES})

# Optionally link math library on some platforms
# target_link_libraries(app m)
```

Build (PowerShell example):

```powershell
cmake -S . -B build
cmake --build build --config Release
```


## Inference API (C++)

Include the Edge Impulse classifier header and pass a `signal_t` that describes your audio buffer. Use 16 kHz mono PCM with 1-second windows (16,000 samples). For best results, feed normalized `int16_t` or `float` data at the expected sample rate.

Basic one-shot classification:

```cpp
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include <vector>

int classify(const int16_t* pcm, size_t sample_count) {
    if (sample_count != EI_CLASSIFIER_RAW_SAMPLE_COUNT) return -1;

    signal_t signal;
    int err = numpy::signal_from_buffer(pcm, sample_count, &signal);
    if (err != 0) return err;

    ei_impulse_result_t result = {};
    bool debug = false;
    EI_IMPULSE_ERROR res = run_classifier(&signal, &result, debug);
    if (res != EI_IMPULSE_OK) return res;

    // Results: two labels: "crying", "noise"
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
        ei_printf("%s: %.5f\n", result.classification[ix].label,
                  result.classification[ix].value);
    }
    return 0;
}
```

Continuous classification (sliding window), useful for streaming mics:

```cpp
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"

static uint8_t slice_buf[EI_CLASSIFIER_SLICE_SIZE * sizeof(int16_t)];

void push_audio_and_classify(const int16_t* new_samples, size_t count) {
    // Append new_samples into a ring buffer, then expose via signal_t
    // Example assumes you maintain a 1-second rolling window at 16 kHz

    signal_t signal;
    numpy::signal_from_buffer((int16_t*)slice_buf, EI_CLASSIFIER_RAW_SAMPLE_COUNT, &signal);

    ei_impulse_result_t result = {};
    bool debug = false;
    EI_IMPULSE_ERROR res = run_classifier_continuous(&signal, &result, debug);
    if (res == EI_IMPULSE_OK && result.timing.dsp > 0) {
        // consume result.classification[*]
    }
}
```

Key constants available via `model-parameters/model_metadata.h`:

- `EI_CLASSIFIER_FREQUENCY` = 16000
- `EI_CLASSIFIER_RAW_SAMPLE_COUNT` = 16000
- `EI_CLASSIFIER_LABEL_COUNT` = 2
- `EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE` ≈ 126,803 bytes


## Audio Frontend Expectations

- Mono PCM at 16 kHz (microphone or WAV-decoded stream).
- 1-second windows; for streaming, feed at least `EI_CLASSIFIER_SLICE_SIZE` samples every step (4 slices per window by default).
- No built-in audio capture is provided here; you must integrate your platform’s ADC/I2S/ALSA/etc.


## Example Integration Notes (Zephyr)

- Make sure your board supports 16 kHz audio capture or that you handle resampling.
- Allocate at least the TFLM arena size; the SDK takes care of the internal arena if you use provided ports. For constrained MCUs, prefer static allocation.
- Disable floating-point printf on small MCUs if code size is tight, or use quantized models to reduce footprint (this model is float32 output, EON compiled).


## Troubleshooting

- Build error: "Please create a target named 'app'" — Ensure your build defines an `app` target (Zephyr does), or do not use this repo’s `CMakeLists.txt` and instead add `tflite-model/*.cpp` manually to your target.
- Mismatched sample rate — Always feed 16,000 Hz. Resample if needed.
- Wrong buffer size — The one-shot APIs expect exactly 16,000 samples per inference window.
- High RAM usage — Check `EI_CLASSIFIER_TFLITE_LARGEST_ARENA_SIZE`, reduce model size in Edge Impulse Studio, or use a quantized model.


## License and Usage

This export contains files generated by Edge Impulse and is governed by Edge Impulse’s Terms of Service as noted in the headers of `model-parameters/*.h`. Use of this SDK variant requires an active, eligible Edge Impulse subscription. See:

- Edge Impulse Terms of Service: https://edgeimpulse.com/legal/terms-of-service
- Enterprise Terms: https://edgeimpulse.com/legal/enterprise-terms-of-service

Other third-party components may carry their own licenses (see `edge-impulse-sdk/` and subfolders).


## Acknowledgements

- Model and SDK export: Edge Impulse
- Project repository: Infant Guardian

