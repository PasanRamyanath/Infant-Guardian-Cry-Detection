# Baby Cry Detector - ESP32 Implementation

## Overview

This project implements a baby cry detection system using an ESP32 microcontroller with the following workflow:

1. **Continuous Monitoring**: The ESP32 continuously records audio from an I2S microphone
2. **Local Detection**: Uses Edge Impulse's on-device ML model to detect if the baby is crying (1-second inference window)
3. **Cloud Prediction**: When crying is detected, captures 10 seconds of audio and sends it to Azure for detailed classification
4. **Interval Predictions**: Continues sending 10-second clips every 10 seconds while crying persists

## Hardware Requirements

- **Seeed XIAO ESP32-S3 Sense** (recommended — supports the Sense/expansion-board microphone and PSRAM on some revisions)
- **Power supply** (USB or battery)

### Sense / expansion-board microphone (PDM)

The Seeed XIAO ESP32-S3 Sense microphone (and the expansion-board mic wiring) is a **PDM microphone** connected via the ESP32-S3 I2S peripheral in **PDM RX** mode. This project is preconfigured with a `BOARD_SEEED_XIAO_ESP32S3_SENSE` profile in `main/main.cpp` — set it to `1` to use the defaults, or `0` to supply external microphone pins.

If you prefer an external **I2S (standard) microphone** (for example an INMP441), you can wire it to the pins defined by `I2S_BCK_PIN`, `I2S_WS_PIN`, and `I2S_DATA_IN_PIN` in `main/main.cpp` (the code uses the ESP-IDF v5.5+ “new I2S driver” in STD mode when the board profile is disabled).

## Software Requirements

- **ESP-IDF v5.5+** (Espressif IoT Development Framework; this repo uses the newer `esp_driver_i2s` APIs)
- **Python 3.8+** (for ESP-IDF tools)

## Project Structure

```
Infant-Guardian-Cry-Detection/
├── main/
│   ├── main.cpp              # Main application code
│   └── CMakeLists.txt        # Component build configuration
├── edge-impulse-sdk/         # Edge Impulse inference SDK
├── model-parameters/         # Model configuration (auto-generated)
├── tflite-model/            # Compiled TFLite model
├── CMakeLists_ESP32.txt     # Project CMake (rename to CMakeLists.txt for ESP-IDF)
├── sdkconfig.defaults       # Default SDK configuration
├── partitions.csv           # Custom partition table
└── README_ESP32.md          # This file
```

## Setup Instructions

### 1. Install ESP-IDF

Follow the [official ESP-IDF installation guide](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/get-started/).

### 2. Configure the Project

1. **Rename CMakeLists**:
   ```bash
   # Backup original CMakeLists.txt (for Zephyr)
   mv CMakeLists.txt CMakeLists_Zephyr.txt
   # Use ESP32 CMakeLists
   mv CMakeLists_ESP32.txt CMakeLists.txt
   ```

2. **Configure WiFi credentials** in `main/main.cpp`:
   ```cpp
   #define WIFI_SSID           "YOUR_WIFI_SSID"
   #define WIFI_PASS           "YOUR_WIFI_PASSWORD"
   ```

3. **Board profile / GPIO pins**

By default this repo includes a board profile for the Seeed XIAO ESP32-S3 Sense. Open `main/main.cpp` and verify:

```cpp
// Enable board profile for Seeed XIAO ESP32-S3 Sense (set to 0 to use custom pins)
#define BOARD_SEEED_XIAO_ESP32S3_SENSE 1

// If you set the profile to 0, customize pins below (STD I2S mic):
#define I2S_BCK_PIN         26
#define I2S_WS_PIN          25
#define I2S_DATA_IN_PIN     22
```

When `BOARD_SEEED_XIAO_ESP32S3_SENSE` is `1` (PDM mic), `I2S_WS_PIN` is treated as the **PDM clock pin** and `I2S_DATA_IN_PIN` as the **PDM data pin**.

Confirm pin numbers against your board revision. If you're unsure, leave the board profile enabled and check the Seeed documentation for your XIAO S3 Sense revision.

4. **Configure Azure endpoint** (if using a different backend):
   ```cpp
   #define AZURE_API_URL       "https://your-api.azurewebsites.net/api/predict"
   ```

### 3. Build and Flash

```bash
# Set up ESP-IDF environment
. ~/esp/esp-idf/export.sh  # Linux/macOS
# or
%USERPROFILE%\esp\esp-idf\export.bat  # Windows

# Configure the project (optional, for custom settings)
idf.py menuconfig

Important: `sdkconfig.defaults` in this repo includes PSRAM-related defaults (`CONFIG_SPIRAM=y`). If your XIAO board revision has PSRAM, keep PSRAM enabled to allow large Azure audio buffers. If your board lacks PSRAM, either reduce `AUDIO_CAPTURE_DURATION_SEC` or rely on the internal-RAM fallback allocation in `main/main.cpp`.

# Build the project
idf.py build

# Flash to ESP32
idf.py -p /dev/ttyUSB0 flash  # Linux
# or
idf.py -p COM3 flash          # Windows

# Monitor output
idf.py -p /dev/ttyUSB0 monitor
```

## Configuration Options

### Detection Thresholds

In `main/main.cpp`:

```cpp
#define CRY_CONFIDENCE_THRESHOLD    0.6f    // 60% confidence to trigger
#define AUDIO_CAPTURE_DURATION_SEC  10      // 10 seconds of audio for Azure
#define PREDICTION_INTERVAL_MS      10000   // Send to Azure every 10 seconds
```

### Model Specifications

The Edge Impulse model has these characteristics:
- **Classes**: `crying`, `noise`
- **Sample Rate**: 16,000 Hz (16 kHz)
- **Window Size**: 1 second (16,000 samples)
- **DSP**: Spectrogram (20ms frame, 10ms stride, 128-point FFT)
- **Threshold**: 0.6 (60% confidence)

## How It Works

### Audio Pipeline

```
┌─────────────┐    ┌──────────────┐    ┌─────────────┐
│ I2S Mic     │───▶│ 1-sec Buffer │───▶│ Local Model │
│ (16kHz)     │    │ (16K samples)│    │ (EI SDK)    │
└─────────────┘    └──────────────┘    └──────┬──────┘
                                              │
                         ┌────────────────────┴────────────────────┐
                         ▼                                         ▼
                   ┌───────────┐                            ┌───────────┐
                   │ Crying    │                            │ No Cry    │
                   │ Detected  │                            │ Continue  │
                   └─────┬─────┘                            └───────────┘
                         │
                         ▼
              ┌────────────────────┐
              │ Capture 10 seconds │
              │ (160K samples)     │
              └──────────┬─────────┘
                         │
                         ▼
              ┌────────────────────┐
              │ Create WAV file    │
              │ Send to Azure      │
              └──────────┬─────────┘
                         │
                         ▼
              ┌────────────────────┐
              │ Wait 10 seconds    │
              │ If still crying,   │
              │ repeat             │
              └────────────────────┘
```

### Memory Usage

- **Local inference buffer**: 32 KB (16,000 samples × 2 bytes)
- **Azure capture buffer**: 320 KB (160,000 samples × 2 bytes)
- **Edge Impulse arena**: ~127 KB
- **Total RAM needed**: ~500 KB

> **Note**: ESP32-S3 with PSRAM is recommended for the large Azure buffer

## API Integration

The ESP32 sends audio to Azure in the same format as the web interface:

```
POST /api/predict
Content-Type: multipart/form-data; boundary=----ESP32BoundaryABC123

------ESP32BoundaryABC123
Content-Disposition: form-data; name="file"; filename="cry.wav"
Content-Type: audio/wav

[WAV binary data - 10 seconds, 16kHz, mono, 16-bit PCM]
------ESP32BoundaryABC123--
```

Expected response:
```json
{
  "prediction": "hungry",
  "confidence": 0.85,
  "probs": [0.05, 0.02, 0.03, 0.85, 0.03, 0.02]
}
```

## Troubleshooting

### Common Issues

1. **"Failed to allocate audio buffers"**
   - Your ESP32 doesn't have enough RAM
   - Use ESP32-S3 with PSRAM, or reduce `AUDIO_CAPTURE_DURATION_SEC`

2. **"I2S read failed"**
   - Check microphone wiring
   - Verify GPIO pin configuration

3. **"WiFi disconnected"**
   - Check SSID/password
   - Ensure router is in range

4. **"HTTP POST failed"**
   - Check Azure endpoint URL
   - Verify internet connectivity
   - Check firewall/network settings

### Debug Output

Monitor serial output at 115200 baud:
```
I (1234) BABY_CRY: Local inference - Crying: 75.23%, Noise: 24.77% (DSP: 45 ms, Inference: 12 ms)
I (1234) BABY_CRY: *** CRY DETECTED! Starting 10-second capture for Azure ***
I (2234) BABY_CRY: Captured 16000 / 160000 samples for Azure (1.0 seconds)
...
I (11234) BABY_CRY: Sending 10-second audio clip to Azure...
I (12234) BABY_CRY: HTTP POST Status = 200
```

## Power Consumption

Typical power consumption:
- **Idle (monitoring)**: ~80 mA
- **During inference**: ~120 mA
- **WiFi transmission**: ~180 mA

For battery operation, consider:
- Reducing inference frequency when no crying is detected
- Using deep sleep between monitoring intervals
- Using a lower-power microcontroller (ESP32-C3)

## License

The Edge Impulse SDK and model are subject to Edge Impulse licensing terms.
Application code is provided as-is for educational purposes.
