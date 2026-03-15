/**
 * @file main.cpp
 * @brief ESP32 Baby Cry Detection with Azure Cloud Prediction
 * 
 * This application:
 * 1. Continuously records audio from I2S microphone
 * 2. Uses Edge Impulse model locally to detect if baby is crying
 * 3. When crying is detected, captures 10 seconds of audio
 * 4. Sends the 10-second WAV clip to Azure for detailed prediction
 * 5. Repeats prediction every 10 seconds while crying continues
 */

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>
#include <ctype.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "freertos/event_groups.h"
#include "esp_system.h"
#include "esp_log.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "mqtt_client.h"
#include "esp_http_client.h"
#include "esp_crt_bundle.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "esp_rom_sys.h"
#include "mbedtls/base64.h"
#include "mbedtls/md.h"
#include "nvs_flash.h"
#include "driver/gpio.h"
#include "driver/i2s_pdm.h"
#include "driver/i2s_std.h"

// Project configuration (menuconfig)
#include "sdkconfig.h"

// Edge Impulse includes
#include "edge-impulse-sdk/classifier/ei_run_classifier.h"
#include "edge-impulse-sdk/dsp/numpy.hpp"

static const char *TAG = "BABY_CRY";
static const char *TEMP_TAG = "TEMP";
static const char *MQTT_TAG = "IOTC";

static const char *wifi_authmode_to_str(wifi_auth_mode_t authmode) {
    switch (authmode) {
        case WIFI_AUTH_OPEN:
            return "OPEN";
        case WIFI_AUTH_WEP:
            return "WEP";
        case WIFI_AUTH_WPA_PSK:
            return "WPA_PSK";
        case WIFI_AUTH_WPA2_PSK:
            return "WPA2_PSK";
        case WIFI_AUTH_WPA_WPA2_PSK:
            return "WPA_WPA2_PSK";
        case WIFI_AUTH_WPA2_ENTERPRISE:
            return "WPA2_ENTERPRISE";
        case WIFI_AUTH_WPA3_PSK:
            return "WPA3_PSK";
        case WIFI_AUTH_WPA2_WPA3_PSK:
            return "WPA2_WPA3_PSK";
        case WIFI_AUTH_WAPI_PSK:
            return "WAPI_PSK";
        default:
            return "(unknown)";
    }
}

static const char *wifi_cipher_to_str(wifi_cipher_type_t cipher) {
    switch (cipher) {
        case WIFI_CIPHER_TYPE_NONE:
            return "NONE";
        case WIFI_CIPHER_TYPE_WEP40:
            return "WEP40";
        case WIFI_CIPHER_TYPE_WEP104:
            return "WEP104";
        case WIFI_CIPHER_TYPE_TKIP:
            return "TKIP";
        case WIFI_CIPHER_TYPE_CCMP:
            return "CCMP";
        case WIFI_CIPHER_TYPE_TKIP_CCMP:
            return "TKIP_CCMP";
        case WIFI_CIPHER_TYPE_AES_CMAC128:
            return "AES_CMAC128";
        default:
            return "(unknown)";
    }
}

static const char *wifi_disconnect_reason_to_str(uint8_t reason) {
    switch (reason) {
        case WIFI_REASON_UNSPECIFIED:
            return "UNSPECIFIED";
        case WIFI_REASON_AUTH_EXPIRE:
            return "AUTH_EXPIRE";
        case WIFI_REASON_AUTH_LEAVE:
            return "AUTH_LEAVE";
        case WIFI_REASON_ASSOC_EXPIRE:
            return "ASSOC_EXPIRE";
        case WIFI_REASON_ASSOC_TOOMANY:
            return "ASSOC_TOOMANY";
        case WIFI_REASON_NOT_AUTHED:
            return "NOT_AUTHED";
        case WIFI_REASON_NOT_ASSOCED:
            return "NOT_ASSOCED";
        case WIFI_REASON_ASSOC_LEAVE:
            return "ASSOC_LEAVE";
        case WIFI_REASON_ASSOC_NOT_AUTHED:
            return "ASSOC_NOT_AUTHED";
        case WIFI_REASON_DISASSOC_PWRCAP_BAD:
            return "DISASSOC_PWRCAP_BAD";
        case WIFI_REASON_DISASSOC_SUPCHAN_BAD:
            return "DISASSOC_SUPCHAN_BAD";
        case WIFI_REASON_IE_INVALID:
            return "IE_INVALID";
        case WIFI_REASON_MIC_FAILURE:
            return "MIC_FAILURE";
        case WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT:
            return "4WAY_HANDSHAKE_TIMEOUT";
        case WIFI_REASON_GROUP_KEY_UPDATE_TIMEOUT:
            return "GROUP_KEY_UPDATE_TIMEOUT";
        case WIFI_REASON_IE_IN_4WAY_DIFFERS:
            return "IE_IN_4WAY_DIFFERS";
        case WIFI_REASON_GROUP_CIPHER_INVALID:
            return "GROUP_CIPHER_INVALID";
        case WIFI_REASON_PAIRWISE_CIPHER_INVALID:
            return "PAIRWISE_CIPHER_INVALID";
        case WIFI_REASON_AKMP_INVALID:
            return "AKMP_INVALID";
        case WIFI_REASON_UNSUPP_RSN_IE_VERSION:
            return "UNSUPP_RSN_IE_VERSION";
        case WIFI_REASON_INVALID_RSN_IE_CAP:
            return "INVALID_RSN_IE_CAP";
        case WIFI_REASON_802_1X_AUTH_FAILED:
            return "802_1X_AUTH_FAILED";
        case WIFI_REASON_CIPHER_SUITE_REJECTED:
            return "CIPHER_SUITE_REJECTED";
        case WIFI_REASON_BEACON_TIMEOUT:
            return "BEACON_TIMEOUT";
        case WIFI_REASON_NO_AP_FOUND:
            return "NO_AP_FOUND";
        case WIFI_REASON_AUTH_FAIL:
            return "AUTH_FAIL";
        case WIFI_REASON_ASSOC_FAIL:
            return "ASSOC_FAIL";
        case WIFI_REASON_HANDSHAKE_TIMEOUT:
            return "HANDSHAKE_TIMEOUT";
        case WIFI_REASON_CONNECTION_FAIL:
            return "CONNECTION_FAIL";
        case WIFI_REASON_AP_TSF_RESET:
            return "AP_TSF_RESET";
        case WIFI_REASON_ROAMING:
            return "ROAMING";
        default:
            return "(unknown)";
    }
}

// If there are multiple APs broadcasting the same SSID (mesh/extenders/neighbors),
// picking the wrong BSSID can lead to endless auth failures. We keep a short list
// of candidates (sorted by RSSI) and rotate on repeated failures.
static wifi_ap_record_t g_ap_candidates[5];
static int g_ap_candidate_count = 0;
static int g_ap_candidate_index = 0;
static int g_wifi_fail_streak = 0;

static bool wifi_scan_and_log_target_ap(const char *ssid, wifi_ap_record_t *out_best_ap) {
    if (!ssid || ssid[0] == '\0') {
        return false;
    }

    wifi_scan_config_t scan_config = {};
    // Do a full scan (ssid-filtered scans can intermittently miss some APs/routers).
    scan_config.ssid = NULL;
    scan_config.show_hidden = true;

    ESP_LOGI(TAG, "WiFi scan: scanning for SSID '%s'...", ssid);
    esp_err_t err = esp_wifi_scan_start(&scan_config, true /* block */);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WiFi scan start failed: %s", esp_err_to_name(err));
        return false;
    }

    uint16_t ap_num = 0;
    err = esp_wifi_scan_get_ap_num(&ap_num);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WiFi scan get ap_num failed: %s", esp_err_to_name(err));
        return false;
    }
    if (ap_num == 0) {
        ESP_LOGW(TAG, "WiFi scan: SSID '%s' not found", ssid);
        return false;
    }

    g_ap_candidate_count = 0;
    g_ap_candidate_index = 0;
    wifi_ap_record_t best = {};
    bool found = false;

    // Fetch up to a small cap of results (targeted scan may still return multiple BSSIDs).
    const uint16_t max_records = 20;
    wifi_ap_record_t records[max_records];
    uint16_t record_num = ap_num;
    if (record_num > max_records) {
        record_num = max_records;
    }

    err = esp_wifi_scan_get_ap_records(&record_num, records);
    if (err != ESP_OK) {
        ESP_LOGW(TAG, "WiFi scan get records failed: %s", esp_err_to_name(err));
        return false;
    }

    for (uint16_t i = 0; i < record_num; i++) {
        const wifi_ap_record_t &r = records[i];
        if (strncmp((const char *)r.ssid, ssid, sizeof(r.ssid)) != 0) {
            continue;
        }

        ESP_LOGI(TAG,
                 "WiFi match: SSID='%s' BSSID=%02x:%02x:%02x:%02x:%02x:%02x ch=%d rssi=%d auth=%s",
                 (const char *)r.ssid,
                 r.bssid[0], r.bssid[1], r.bssid[2], r.bssid[3], r.bssid[4], r.bssid[5],
                 (int)r.primary,
                 (int)r.rssi,
                 wifi_authmode_to_str(r.authmode));

        // Insert into candidate list sorted by RSSI (descending).
        if (g_ap_candidate_count < (int)(sizeof(g_ap_candidates) / sizeof(g_ap_candidates[0]))) {
            int insert_at = g_ap_candidate_count;
            while (insert_at > 0 && r.rssi > g_ap_candidates[insert_at - 1].rssi) {
                g_ap_candidates[insert_at] = g_ap_candidates[insert_at - 1];
                insert_at--;
            }
            g_ap_candidates[insert_at] = r;
            g_ap_candidate_count++;
        }

        if (!found || r.rssi > best.rssi) {
            best = r;
            found = true;
        }
    }

    if (!found) {
        ESP_LOGW(TAG, "WiFi scan: SSID '%s' not found in returned records", ssid);
        return false;
    }

    ESP_LOGI(TAG,
             "WiFi AP: SSID='%s' BSSID=%02x:%02x:%02x:%02x:%02x:%02x ch=%d rssi=%d auth=%s pairwise=%s group=%s",
             (const char *)best.ssid,
             best.bssid[0], best.bssid[1], best.bssid[2], best.bssid[3], best.bssid[4], best.bssid[5],
             (int)best.primary,
             (int)best.rssi,
             wifi_authmode_to_str(best.authmode),
             wifi_cipher_to_str(best.pairwise_cipher),
             wifi_cipher_to_str(best.group_cipher));

    if (out_best_ap) {
        *out_best_ap = best;
    }
    return true;
}

// ======================= CONFIGURATION =======================
#ifndef CONFIG_BABY_CRY_AZURE_API_URL
#define CONFIG_BABY_CRY_AZURE_API_URL "https://babycry-classifier.azurewebsites.net/api/predict"
#endif

#ifndef CONFIG_BABY_CRY_IOTC_ID_SCOPE
#define CONFIG_BABY_CRY_IOTC_ID_SCOPE "0ne01015F43"
#endif

#ifndef CONFIG_BABY_CRY_IOTC_DEVICE_ID
#define CONFIG_BABY_CRY_IOTC_DEVICE_ID "kqofyk435t"
#endif

#ifndef CONFIG_BABY_CRY_IOTC_PRIMARY_KEY
#define CONFIG_BABY_CRY_IOTC_PRIMARY_KEY "rCFgHSP3b1lko98VdwgiGhvGwbx4DFyT/mZqoJGrbk4="
#endif

// WiFi credentials are hardcoded (per request).
// Note: this stores credentials in the firmware binary.
static const char *WIFI_SSID = "vishmith";
static const char *WIFI_PASS = "Vishmith0327";

// Azure prediction URL remains configurable via menuconfig.
#define AZURE_API_URL CONFIG_BABY_CRY_AZURE_API_URL

// Azure IoT Central/DPS configuration
#define IOTC_ID_SCOPE CONFIG_BABY_CRY_IOTC_ID_SCOPE
#define IOTC_DEVICE_ID CONFIG_BABY_CRY_IOTC_DEVICE_ID
#define IOTC_ENROLLMENT_KEY CONFIG_BABY_CRY_IOTC_PRIMARY_KEY
#define DPS_GLOBAL_ENDPOINT "global.azure-devices-provisioning.net"

#define DPS_REGISTER_RID "1"
#define DPS_QUERY_RID "2"
#define DPS_DONE_BIT BIT0
#define DPS_FAIL_BIT BIT1

// I2S Configuration for microphone
#define I2S_PORT            I2S_NUM_0
#define I2S_SAMPLE_RATE     16000       // Must match EI_CLASSIFIER_FREQUENCY
#define I2S_BITS_PER_SAMPLE I2S_BITS_PER_SAMPLE_16BIT
#define I2S_CHANNEL_NUM     1           // Mono

// Board profile: enable this to use Seeed XIAO ESP32-S3 Sense defaults
// If you use a different board or external mic, set to 0 and customize pins below.
#define BOARD_SEEED_XIAO_ESP32S3_SENSE 1

#if BOARD_SEEED_XIAO_ESP32S3_SENSE
// Seeed XIAO ESP32-S3 Sense includes an onboard PDM microphone.
// Use the board's recommended pins for the built-in mic:
//  - Word Select / LRCLK (WS): GPIO42
//  - Data input (SD/DIN): GPIO41
//  - Bit clock (BCK) not used for onboard PDM mic; mark as no-change.
// The microphone operates at 16 kHz, 16-bit, mono (PDM -> I2S conversion handled by driver).
#define I2S_BCK_PIN         I2S_PIN_NO_CHANGE
#define I2S_WS_PIN          42  // Word select / LRC (WS)
#define I2S_DATA_IN_PIN     41  // Data in (SD/DIN)
#else
// Pin configuration - UPDATE FOR YOUR BOARD!
#define I2S_BCK_PIN         26          // Bit clock
#define I2S_WS_PIN          25          // Word select (LRC)
#define I2S_DATA_IN_PIN     22          // Data input (SD)
#endif

// XIAO ESP32-S3 Sense: board pin D3 maps to ESP32 GPIO4.
#define DHT11_PIN 4

// Relay control (5V relay module input from ESP32 GPIO).
// Update this pin to the GPIO you wire to IN1 on the relay module.
#define RELAY_IN1_PIN 5
// Second channel for LED bulb relay (IN2 / K2).
#define RELAY_IN2_PIN 6
// Most 5V relay modules are active-low: GPIO LOW -> relay ON.
#define RELAY_ACTIVE_LOW 1

// Detection configuration
#define CRY_CONFIDENCE_THRESHOLD    0.71f   // Minimum confidence to consider as crying
#define AUDIO_CAPTURE_DURATION_SEC  10      // Seconds of audio to capture for Azure
#define PREDICTION_INTERVAL_MS      10000   // 10 second intervals between predictions

// Buffer sizes
#define SAMPLES_FOR_LOCAL_INFERENCE EI_CLASSIFIER_RAW_SAMPLE_COUNT  // 16000 samples (1 second)
#define SAMPLES_FOR_AZURE           (I2S_SAMPLE_RATE * AUDIO_CAPTURE_DURATION_SEC) // 160000 samples (10 seconds)
#define AZURE_UPLOAD_QUEUE_LENGTH   1

// ======================= GLOBAL VARIABLES =======================

static int16_t *audio_buffer_local = nullptr;       // Buffer for local inference (1 second)
static int16_t *audio_buffer_azure = nullptr;       // Buffer for 10-second capture

static i2s_chan_handle_t i2s_rx_handle = nullptr;

static SemaphoreHandle_t audio_mutex = nullptr;
static QueueHandle_t azure_upload_queue = nullptr;
static volatile bool azure_clip_inflight = false;
static volatile bool is_capturing_for_azure = false;
static volatile bool wifi_connected = false;
static volatile bool cry_detected = false;
static volatile float latest_temperature_c = 0.0f;
static volatile float latest_humidity_pct = 0.0f;
static volatile bool latest_temp_humidity_valid = false;
static portMUX_TYPE dht11_spinlock = portMUX_INITIALIZER_UNLOCKED;
static esp_netif_t *sta_netif = NULL;

static esp_mqtt_client_handle_t dps_mqtt_client = NULL;
static esp_mqtt_client_handle_t iotc_mqtt_client = NULL;
static EventGroupHandle_t dps_event_group = NULL;
static volatile bool mqtt_connected = false;
static volatile bool dps_done = false;
static volatile bool iotc_connecting = false;

static char dps_operation_id[96] = {0};
static char iotc_assigned_hub[128] = {0};
static char iotc_derived_device_key[96] = {0};
static char dps_sas_buf[512] = {0};
static char dps_username_buf[192] = {0};
static char hub_sas_buf[512] = {0};
static char hub_username_buf[256] = {0};
static char fan_state[8] = "off";
static char led_state[8] = "off";
static volatile bool fan_is_on = false;
static volatile bool led_is_on = false;

static esp_err_t http_event_handler(esp_http_client_event_t *evt);
static bool json_get_string_value(const char *json, const char *key, char *out, size_t out_size);

static void queue_audio_for_azure_upload(void) {
    if (azure_upload_queue == NULL) {
        ESP_LOGW(TAG, "Azure upload queue not ready");
        return;
    }

    const size_t clip_bytes = SAMPLES_FOR_AZURE * sizeof(int16_t);
    int16_t *clip = NULL;
    while (clip == NULL) {
        clip = (int16_t *)heap_caps_malloc(clip_bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        if (clip == NULL) {
            clip = (int16_t *)heap_caps_malloc(clip_bytes, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        }

        if (clip == NULL) {
            ESP_LOGW(TAG, "Failed to allocate clip buffer (%u bytes), retrying...", (unsigned)clip_bytes);
            vTaskDelay(pdMS_TO_TICKS(1000));
        }
    }

    memcpy(clip, audio_buffer_azure, clip_bytes);

    ESP_LOGI(TAG, "Queueing clip for Azure upload (queue depth: %u)",
             (unsigned)uxQueueMessagesWaiting(azure_upload_queue));

    if (xQueueSend(azure_upload_queue, &clip, portMAX_DELAY) != pdTRUE) {
        ESP_LOGE(TAG, "Failed to enqueue clip for Azure upload");
        free(clip);
    }
}

static void relay_set_fan(bool on) {
#if RELAY_ACTIVE_LOW
    gpio_set_level((gpio_num_t)RELAY_IN1_PIN, on ? 0 : 1);
#else
    gpio_set_level((gpio_num_t)RELAY_IN1_PIN, on ? 1 : 0);
#endif
    fan_is_on = on;
    strlcpy(fan_state, on ? "on" : "off", sizeof(fan_state));
    ESP_LOGI(TAG, "Relay fan state: %s", fan_state);
}

static void relay_set_led(bool on) {
#if RELAY_ACTIVE_LOW
    gpio_set_level((gpio_num_t)RELAY_IN2_PIN, on ? 0 : 1);
#else
    gpio_set_level((gpio_num_t)RELAY_IN2_PIN, on ? 1 : 0);
#endif
    led_is_on = on;
    strlcpy(led_state, on ? "on" : "off", sizeof(led_state));
    ESP_LOGI(TAG, "Relay LED state: %s", led_state);
}

static void relay_init(void) {
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << RELAY_IN1_PIN) | (1ULL << RELAY_IN2_PIN);
    io_conf.mode = GPIO_MODE_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_DISABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);

    // Safe default: fan and LED OFF at boot.
    relay_set_fan(false);
    relay_set_led(false);
}

static bool parse_on_off_value(const char *payload, bool *out_on) {
    if (!payload || !out_on) {
        return false;
    }

    char value[16] = {0};
    if (json_get_string_value(payload, "fan", value, sizeof(value)) ||
        json_get_string_value(payload, "led", value, sizeof(value)) ||
        json_get_string_value(payload, "state", value, sizeof(value)) ||
        json_get_string_value(payload, "value", value, sizeof(value))) {
        for (size_t i = 0; value[i] != '\0'; i++) {
            value[i] = (char)tolower((unsigned char)value[i]);
        }

        if (strcmp(value, "on") == 0 || strcmp(value, "1") == 0 || strcmp(value, "true") == 0) {
            *out_on = true;
            return true;
        }
        if (strcmp(value, "off") == 0 || strcmp(value, "0") == 0 || strcmp(value, "false") == 0) {
            *out_on = false;
            return true;
        }
    }

    if (strstr(payload, "\"fan\":true") || strstr(payload, "\"led\":true") || strstr(payload, "\"state\":true") || strstr(payload, "\"value\":true")) {
        *out_on = true;
        return true;
    }
    if (strstr(payload, "\"fan\":false") || strstr(payload, "\"led\":false") || strstr(payload, "\"state\":false") || strstr(payload, "\"value\":false")) {
        *out_on = false;
        return true;
    }

    return false;
}

static bool extract_topic_query_value(const char *topic, const char *key, char *out, size_t out_size) {
    if (!topic || !key || !out || out_size < 2) {
        return false;
    }

    char pattern[24] = {0};
    snprintf(pattern, sizeof(pattern), "%s=", key);
    const char *p = strstr(topic, pattern);
    if (!p) {
        return false;
    }

    p += strlen(pattern);
    size_t i = 0;
    while (p[i] != '\0' && p[i] != '&' && i < (out_size - 1)) {
        out[i] = p[i];
        i++;
    }
    out[i] = '\0';
    return i > 0;
}

static void iotc_respond_direct_method(esp_mqtt_client_handle_t client,
                                       const char *rid,
                                       int status,
                                       const char *payload) {
    if (!client || !rid || rid[0] == '\0') {
        return;
    }

    char resp_topic[128] = {0};
    snprintf(resp_topic,
             sizeof(resp_topic),
             "$iothub/methods/res/%d/?$rid=%s",
             status,
             rid);

    esp_mqtt_client_publish(client, resp_topic, payload ? payload : "{}", 0, 1, 0);
}

static void iotc_handle_direct_method(esp_mqtt_client_handle_t client,
                                      const char *topic,
                                      const char *payload) {
    if (!client || !topic) {
        return;
    }

    const char *prefix = "$iothub/methods/POST/";
    size_t prefix_len = strlen(prefix);
    if (strncmp(topic, prefix, prefix_len) != 0) {
        return;
    }

    const char *method_start = topic + prefix_len;
    const char *method_end = strstr(method_start, "/?");
    if (!method_end) {
        ESP_LOGW(MQTT_TAG, "Malformed direct method topic: %s", topic);
        return;
    }

    char method_name[64] = {0};
    size_t method_len = (size_t)(method_end - method_start);
    if (method_len >= sizeof(method_name)) {
        method_len = sizeof(method_name) - 1;
    }
    memcpy(method_name, method_start, method_len);

    char rid[64] = {0};
    if (!extract_topic_query_value(topic, "$rid", rid, sizeof(rid))) {
        ESP_LOGW(MQTT_TAG, "Direct method without rid: %s", topic);
        return;
    }

    ESP_LOGI(MQTT_TAG, "Direct method call: %s (rid=%s) payload=%s", method_name, rid, payload ? payload : "");

    if (strcmp(method_name, "fanControl") == 0) {
        bool on = fan_is_on;
        bool parsed = false;
        if (payload && payload[0] != '\0' && strcmp(payload, "null") != 0) {
            bool parsed_on = false;
            if (parse_on_off_value(payload, &parsed_on)) {
                on = parsed_on;
                parsed = true;
            }
        }

        // If no explicit value is provided (empty/null), treat method as toggle.
        if (!parsed) {
            on = !fan_is_on;
        }

        relay_set_fan(on);

        char response[96] = {0};
        snprintf(response,
                 sizeof(response),
                 "{\"result\":\"ok\",\"fan\":\"%s\"}",
                 fan_is_on ? "on" : "off");
        iotc_respond_direct_method(client, rid, 200, response);
        return;
    }

    if (strcmp(method_name, "CotMobile") == 0) {
        bool on = led_is_on;
        bool parsed = false;
        if (payload && payload[0] != '\0' && strcmp(payload, "null") != 0) {
            bool parsed_on = false;
            if (parse_on_off_value(payload, &parsed_on)) {
                on = parsed_on;
                parsed = true;
            }
        }

        // Keep behavior same as fan: empty/null payload toggles state.
        if (!parsed) {
            on = !led_is_on;
        }

        relay_set_led(on);

        char response[96] = {0};
        snprintf(response,
                 sizeof(response),
                 "{\"result\":\"ok\",\"led\":\"%s\"}",
                 led_is_on ? "on" : "off");
        iotc_respond_direct_method(client, rid, 200, response);
        return;
    }

    iotc_respond_direct_method(client, rid, 404, "{\"error\":\"unknown_method\"}");
}

static bool is_cloud_network_ready(void) {
    if (!wifi_connected || sta_netif == NULL) {
        return false;
    }

    esp_netif_ip_info_t ip_info = {};
    if (esp_netif_get_ip_info(sta_netif, &ip_info) != ESP_OK || ip_info.ip.addr == 0) {
        return false;
    }

    esp_netif_dns_info_t dns_info = {};
    if (esp_netif_get_dns_info(sta_netif, ESP_NETIF_DNS_MAIN, &dns_info) != ESP_OK) {
        return false;
    }

    return dns_info.ip.u_addr.ip4.addr != 0;
}

static bool json_get_string_value(const char *json, const char *key, char *out, size_t out_size) {
    if (!json || !key || !out || out_size < 2) {
        return false;
    }

    char pattern[64];
    snprintf(pattern, sizeof(pattern), "\"%s\"", key);

    const char *k = strstr(json, pattern);
    if (!k) {
        return false;
    }

    const char *colon = strchr(k + strlen(pattern), ':');
    if (!colon) {
        return false;
    }

    const char *v = colon + 1;
    while (*v == ' ' || *v == '\t' || *v == '\r' || *v == '\n') {
        v++;
    }

    if (*v != '"') {
        return false;
    }
    v++;

    size_t i = 0;
    while (*v && *v != '"' && i < (out_size - 1)) {
        out[i++] = *v++;
    }
    out[i] = '\0';

    return i > 0;
}

static bool url_encode(const char *src, char *dst, size_t dst_size) {
    if (!src || !dst || dst_size == 0) {
        return false;
    }

    size_t j = 0;
    for (size_t i = 0; src[i] != '\0'; i++) {
        unsigned char c = (unsigned char)src[i];
        if ((c >= 'a' && c <= 'z') ||
            (c >= 'A' && c <= 'Z') ||
            (c >= '0' && c <= '9') ||
            c == '-' || c == '_' || c == '.' || c == '~') {
            if (j + 1 >= dst_size) {
                return false;
            }
            dst[j++] = (char)c;
        } else {
            if (j + 3 >= dst_size) {
                return false;
            }
            snprintf(&dst[j], dst_size - j, "%%%02X", c);
            j += 3;
        }
    }

    if (j >= dst_size) {
        return false;
    }
    dst[j] = '\0';
    return true;
}

static bool hmac_sha256(const unsigned char *key, size_t key_len,
                        const unsigned char *input, size_t input_len,
                        unsigned char out[32]) {
    const mbedtls_md_info_t *md_info = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
    if (!md_info) {
        return false;
    }

    mbedtls_md_context_t ctx;
    mbedtls_md_init(&ctx);
    bool ok = false;

    if (mbedtls_md_setup(&ctx, md_info, 1) == 0 &&
        mbedtls_md_hmac_starts(&ctx, key, key_len) == 0 &&
        mbedtls_md_hmac_update(&ctx, input, input_len) == 0 &&
        mbedtls_md_hmac_finish(&ctx, out) == 0) {
        ok = true;
    }

    mbedtls_md_free(&ctx);
    return ok;
}

static bool derive_device_key_from_group_key(const char *group_key_b64,
                                             const char *device_id,
                                             char *out_device_key_b64,
                                             size_t out_size) {
    unsigned char group_key_bin[64] = {0};
    size_t group_key_bin_len = 0;
    if (mbedtls_base64_decode(group_key_bin,
                              sizeof(group_key_bin),
                              &group_key_bin_len,
                              (const unsigned char *)group_key_b64,
                              strlen(group_key_b64)) != 0) {
        return false;
    }

    unsigned char hmac_out[32] = {0};
    if (!hmac_sha256(group_key_bin,
                     group_key_bin_len,
                     (const unsigned char *)device_id,
                     strlen(device_id),
                     hmac_out)) {
        return false;
    }

    size_t encoded_len = 0;
    if (mbedtls_base64_encode((unsigned char *)out_device_key_b64,
                              out_size,
                              &encoded_len,
                              hmac_out,
                              sizeof(hmac_out)) != 0) {
        return false;
    }
    out_device_key_b64[encoded_len] = '\0';
    return true;
}

static bool generate_sas_token(const char *resource_uri,
                               const char *key_b64,
                               uint64_t expiry,
                               const char *key_name,
                               char *out_token,
                               size_t out_size) {
    char encoded_resource[256] = {0};
    if (!url_encode(resource_uri, encoded_resource, sizeof(encoded_resource))) {
        return false;
    }

    char to_sign[320] = {0};
    snprintf(to_sign, sizeof(to_sign), "%s\n%llu", encoded_resource, (unsigned long long)expiry);

    unsigned char key_bin[96] = {0};
    size_t key_bin_len = 0;
    if (mbedtls_base64_decode(key_bin,
                              sizeof(key_bin),
                              &key_bin_len,
                              (const unsigned char *)key_b64,
                              strlen(key_b64)) != 0) {
        return false;
    }

    unsigned char hmac_out[32] = {0};
    if (!hmac_sha256(key_bin,
                     key_bin_len,
                     (const unsigned char *)to_sign,
                     strlen(to_sign),
                     hmac_out)) {
        return false;
    }

    char signature_b64[128] = {0};
    size_t sig_len = 0;
    if (mbedtls_base64_encode((unsigned char *)signature_b64,
                              sizeof(signature_b64),
                              &sig_len,
                              hmac_out,
                              sizeof(hmac_out)) != 0) {
        return false;
    }
    signature_b64[sig_len] = '\0';

    char encoded_signature[256] = {0};
    if (!url_encode(signature_b64, encoded_signature, sizeof(encoded_signature))) {
        return false;
    }

    if (key_name && key_name[0] != '\0') {
        snprintf(out_token,
                 out_size,
                 "SharedAccessSignature sr=%s&sig=%s&se=%llu&skn=%s",
                 encoded_resource,
                 encoded_signature,
                 (unsigned long long)expiry,
                 key_name);
    } else {
        snprintf(out_token,
                 out_size,
                 "SharedAccessSignature sr=%s&sig=%s&se=%llu",
                 encoded_resource,
                 encoded_signature,
                 (unsigned long long)expiry);
    }

    return strlen(out_token) < out_size;
}

static void dps_publish_query(void) {
    if (!dps_mqtt_client || dps_operation_id[0] == '\0') {
        return;
    }

    char topic[192];
    snprintf(topic,
             sizeof(topic),
             "$dps/registrations/GET/iotdps-get-operationstatus/?$rid=%s&operationId=%s",
             DPS_QUERY_RID,
             dps_operation_id);

    esp_mqtt_client_publish(dps_mqtt_client, topic, "", 0, 1, 0);
}

static void dps_mqtt_event_handler(void *handler_args,
                                   esp_event_base_t base,
                                   int32_t event_id,
                                   void *event_data) {
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch (event_id) {
        case MQTT_EVENT_CONNECTED: {
            ESP_LOGI(MQTT_TAG, "DPS MQTT connected");
            esp_mqtt_client_subscribe(event->client, "$dps/registrations/res/#", 1);
            const char *payload = "{\"registrationId\":\"" IOTC_DEVICE_ID "\"}";
            esp_mqtt_client_publish(event->client,
                                    "$dps/registrations/PUT/iotdps-register/?$rid=" DPS_REGISTER_RID,
                                    payload,
                                    0,
                                    1,
                                    0);
            break;
        }

        case MQTT_EVENT_DATA: {
            char topic[192] = {0};
            char data[512] = {0};

            int tlen = event->topic_len < (int)(sizeof(topic) - 1) ? event->topic_len : (int)(sizeof(topic) - 1);
            int dlen = event->data_len < (int)(sizeof(data) - 1) ? event->data_len : (int)(sizeof(data) - 1);
            memcpy(topic, event->topic, tlen);
            memcpy(data, event->data, dlen);

            ESP_LOGI(MQTT_TAG, "DPS topic: %s", topic);
            ESP_LOGI(MQTT_TAG, "DPS payload: %s", data);

            if (strstr(topic, "/res/202/") != NULL) {
                if (json_get_string_value(data, "operationId", dps_operation_id, sizeof(dps_operation_id))) {
                    vTaskDelay(pdMS_TO_TICKS(2000));
                    dps_publish_query();
                } else {
                    xEventGroupSetBits(dps_event_group, DPS_FAIL_BIT);
                }
            } else if (strstr(topic, "/res/401/") != NULL) {
                ESP_LOGE(MQTT_TAG, "DPS unauthorized (401). Check ID scope / device ID / SAS key.");
                xEventGroupSetBits(dps_event_group, DPS_FAIL_BIT);
            } else if (strstr(topic, "/res/200/") != NULL) {
                char status[32] = {0};
                if (json_get_string_value(data, "status", status, sizeof(status)) && strcmp(status, "assigned") == 0) {
                    if (json_get_string_value(data, "assignedHub", iotc_assigned_hub, sizeof(iotc_assigned_hub))) {
                        dps_done = true;
                        xEventGroupSetBits(dps_event_group, DPS_DONE_BIT);
                    } else {
                        xEventGroupSetBits(dps_event_group, DPS_FAIL_BIT);
                    }
                } else if (json_get_string_value(data, "operationId", dps_operation_id, sizeof(dps_operation_id))) {
                    vTaskDelay(pdMS_TO_TICKS(2000));
                    dps_publish_query();
                } else {
                    xEventGroupSetBits(dps_event_group, DPS_FAIL_BIT);
                }
            }
            break;
        }

        case MQTT_EVENT_ERROR:
            ESP_LOGE(MQTT_TAG, "DPS MQTT error");
            xEventGroupSetBits(dps_event_group, DPS_FAIL_BIT);
            break;

        case MQTT_EVENT_DISCONNECTED:
            ESP_LOGW(MQTT_TAG, "DPS MQTT disconnected");
            break;

        default:
            break;
    }
}

static void iotc_handle_command_payload(const char *payload) {
    if (!payload) {
        return;
    }

    bool on = false;
    if (parse_on_off_value(payload, &on)) {
        relay_set_fan(on);
        ESP_LOGI(MQTT_TAG, "Command received via C2D: fan=%s", fan_state);
    } else {
        ESP_LOGW(MQTT_TAG, "Unsupported fan command payload: %s", payload);
    }
}

static void iotc_mqtt_event_handler(void *handler_args,
                                    esp_event_base_t base,
                                    int32_t event_id,
                                    void *event_data) {
    (void)handler_args;
    (void)base;
    esp_mqtt_event_handle_t event = (esp_mqtt_event_handle_t)event_data;

    switch (event_id) {
        case MQTT_EVENT_CONNECTED: {
            mqtt_connected = true;
            ESP_LOGI(MQTT_TAG, "IoT Central MQTT connected");

            char c2d_topic[128];
            snprintf(c2d_topic,
                     sizeof(c2d_topic),
                     "devices/%s/messages/devicebound/#",
                     IOTC_DEVICE_ID);
            esp_mqtt_client_subscribe(event->client, c2d_topic, 1);
            esp_mqtt_client_subscribe(event->client, "$iothub/methods/POST/#", 1);
            break;
        }

        case MQTT_EVENT_DISCONNECTED:
            mqtt_connected = false;
            ESP_LOGW(MQTT_TAG, "IoT Central MQTT disconnected, auto-reconnect active");
            break;

        case MQTT_EVENT_DATA: {
            char topic[192] = {0};
            char data[256] = {0};

            int tlen = event->topic_len < (int)(sizeof(topic) - 1) ? event->topic_len : (int)(sizeof(topic) - 1);
            int dlen = event->data_len < (int)(sizeof(data) - 1) ? event->data_len : (int)(sizeof(data) - 1);
            memcpy(topic, event->topic, tlen);
            memcpy(data, event->data, dlen);

            ESP_LOGI(MQTT_TAG, "MQTT command topic: %s", topic);
            ESP_LOGI(MQTT_TAG, "MQTT command payload: %s", data);
            if (strncmp(topic, "$iothub/methods/POST/", strlen("$iothub/methods/POST/")) == 0) {
                iotc_handle_direct_method(event->client, topic, data);
            } else {
                iotc_handle_command_payload(data);
            }
            break;
        }

        case MQTT_EVENT_ERROR:
            ESP_LOGE(MQTT_TAG, "IoT Central MQTT error");
            break;

        default:
            break;
    }
}

static bool iotc_run_dps_and_connect(void) {
    if (!is_cloud_network_ready()) {
        ESP_LOGW(MQTT_TAG, "Network not ready (IP/DNS); delaying IoT Central DPS/MQTT connect");
        return false;
    }

    if (iotc_mqtt_client != NULL) {
        if (!mqtt_connected) {
            ESP_LOGI(MQTT_TAG, "IoT Central client exists, requesting reconnect");
            esp_mqtt_client_reconnect(iotc_mqtt_client);
            return false;
        }
        ESP_LOGI(MQTT_TAG, "IoT Central already connected");
        return true;
    }

    // IoT Central device connection page may provide a per-device primary key.
    // Use it directly for DPS SAS auth.
    strlcpy(iotc_derived_device_key, IOTC_ENROLLMENT_KEY, sizeof(iotc_derived_device_key));

    char dps_resource_uri[192] = {0};
    snprintf(dps_resource_uri,
             sizeof(dps_resource_uri),
             "%s/registrations/%s",
             IOTC_ID_SCOPE,
             IOTC_DEVICE_ID);

    const uint64_t expiry = 4102444800ULL;
    if (!generate_sas_token(dps_resource_uri,
                            iotc_derived_device_key,
                            expiry,
                            NULL,
                            dps_sas_buf,
                            sizeof(dps_sas_buf))) {
        ESP_LOGE(MQTT_TAG, "Failed to generate DPS SAS token");
        return false;
    }

    snprintf(dps_username_buf,
             sizeof(dps_username_buf),
             "%s/registrations/%s/api-version=2019-03-31",
             IOTC_ID_SCOPE,
             IOTC_DEVICE_ID);

    dps_event_group = xEventGroupCreate();
    if (!dps_event_group) {
        ESP_LOGE(MQTT_TAG, "Failed to create DPS event group");
        return false;
    }

    esp_mqtt_client_config_t dps_cfg = {};
    dps_cfg.broker.address.hostname = DPS_GLOBAL_ENDPOINT;
    dps_cfg.broker.address.port = 8883;
    dps_cfg.broker.address.transport = MQTT_TRANSPORT_OVER_SSL;
    dps_cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
    dps_cfg.credentials.client_id = IOTC_DEVICE_ID;
    dps_cfg.credentials.username = dps_username_buf;
    dps_cfg.credentials.authentication.password = dps_sas_buf;
    dps_cfg.network.disable_auto_reconnect = false;
    dps_cfg.session.keepalive = 60;

    dps_mqtt_client = esp_mqtt_client_init(&dps_cfg);
    if (!dps_mqtt_client) {
        ESP_LOGE(MQTT_TAG, "Failed to init DPS MQTT client");
        vEventGroupDelete(dps_event_group);
        dps_event_group = NULL;
        return false;
    }

    esp_mqtt_client_register_event(dps_mqtt_client, MQTT_EVENT_ANY, dps_mqtt_event_handler, NULL);
    esp_mqtt_client_start(dps_mqtt_client);

    EventBits_t bits = xEventGroupWaitBits(dps_event_group,
                                           DPS_DONE_BIT | DPS_FAIL_BIT,
                                           pdTRUE,
                                           pdFALSE,
                                           pdMS_TO_TICKS(60000));

    esp_mqtt_client_stop(dps_mqtt_client);
    esp_mqtt_client_destroy(dps_mqtt_client);
    dps_mqtt_client = NULL;

    vEventGroupDelete(dps_event_group);
    dps_event_group = NULL;

    if ((bits & DPS_DONE_BIT) == 0 || iotc_assigned_hub[0] == '\0') {
        ESP_LOGE(MQTT_TAG, "DPS failed (bits=0x%02x)", (unsigned)bits);
        return false;
    }

    ESP_LOGI(MQTT_TAG, "DPS assigned hub: %s", iotc_assigned_hub);

    char hub_resource_uri[256] = {0};
    snprintf(hub_resource_uri,
             sizeof(hub_resource_uri),
             "%s/devices/%s",
             iotc_assigned_hub,
             IOTC_DEVICE_ID);

    if (!generate_sas_token(hub_resource_uri,
                            iotc_derived_device_key,
                            expiry,
                            NULL,
                            hub_sas_buf,
                            sizeof(hub_sas_buf))) {
        ESP_LOGE(MQTT_TAG, "Failed to generate IoT Hub SAS token");
        return false;
    }

    snprintf(hub_username_buf,
             sizeof(hub_username_buf),
             "%s/%s/?api-version=2021-04-12",
             iotc_assigned_hub,
             IOTC_DEVICE_ID);

    esp_mqtt_client_config_t hub_cfg = {};
    hub_cfg.broker.address.hostname = iotc_assigned_hub;
    hub_cfg.broker.address.port = 8883;
    hub_cfg.broker.address.transport = MQTT_TRANSPORT_OVER_SSL;
    hub_cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
    hub_cfg.credentials.client_id = IOTC_DEVICE_ID;
    hub_cfg.credentials.username = hub_username_buf;
    hub_cfg.credentials.authentication.password = hub_sas_buf;
    hub_cfg.network.disable_auto_reconnect = false;
    hub_cfg.session.keepalive = 60;

    iotc_mqtt_client = esp_mqtt_client_init(&hub_cfg);
    if (!iotc_mqtt_client) {
        ESP_LOGE(MQTT_TAG, "Failed to init IoT Hub MQTT client");
        return false;
    }

    esp_mqtt_client_register_event(iotc_mqtt_client, MQTT_EVENT_ANY, iotc_mqtt_event_handler, NULL);
    esp_mqtt_client_start(iotc_mqtt_client);
    return true;
}

static void iotc_connection_task(void *arg) {
    (void)arg;

    while (1) {
        if (wifi_connected && !mqtt_connected && !iotc_connecting) {
            iotc_connecting = true;
            ESP_LOGI(MQTT_TAG,
                     "Attempting IoT Central DPS/MQTT connection (free_internal=%u)...",
                     (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL));
            bool ok = iotc_run_dps_and_connect();
            if (!ok) {
                ESP_LOGW(MQTT_TAG, "IoT Central connect attempt failed; will retry");
            }
            iotc_connecting = false;
        }

        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

// ======================= DHT11 + TEMPERATURE REPORTING =======================

static void dht11_gpio_init(void) {
    gpio_config_t io_conf = {};
    io_conf.pin_bit_mask = (1ULL << DHT11_PIN);
    io_conf.mode = GPIO_MODE_INPUT_OUTPUT;
    io_conf.pull_up_en = GPIO_PULLUP_ENABLE;
    io_conf.pull_down_en = GPIO_PULLDOWN_DISABLE;
    io_conf.intr_type = GPIO_INTR_DISABLE;
    gpio_config(&io_conf);
    gpio_set_level((gpio_num_t)DHT11_PIN, 1);
}

static bool dht11_wait_level(int level, int timeout_us) {
    int64_t start = esp_timer_get_time();
    while (gpio_get_level((gpio_num_t)DHT11_PIN) != level) {
        if ((esp_timer_get_time() - start) > timeout_us) {
            return false;
        }
    }
    return true;
}

static bool dht11_read(float *temperature, float *humidity) {
    if (temperature == NULL || humidity == NULL) {
        return false;
    }

    uint8_t data[5] = {0};
    bool ok = true;
    int fail_stage = 0;

    gpio_pullup_en((gpio_num_t)DHT11_PIN);
    gpio_pulldown_dis((gpio_num_t)DHT11_PIN);
    gpio_set_direction((gpio_num_t)DHT11_PIN, GPIO_MODE_OUTPUT);
    gpio_set_level((gpio_num_t)DHT11_PIN, 1);
    esp_rom_delay_us(10);

    // Start signal: host pulls line low for >=18ms, then releases for 20-40us.
    gpio_set_level((gpio_num_t)DHT11_PIN, 0);
    esp_rom_delay_us(20000);
    gpio_set_level((gpio_num_t)DHT11_PIN, 1);
    esp_rom_delay_us(30);

    // Only lock during the response + 40-bit read window (~4ms).
    taskENTER_CRITICAL(&dht11_spinlock);

    gpio_set_direction((gpio_num_t)DHT11_PIN, GPIO_MODE_INPUT);
    gpio_pullup_en((gpio_num_t)DHT11_PIN);
    esp_rom_delay_us(5);

    // Sensor response: ~80us low + ~80us high, then starts first data bit.
    if (!dht11_wait_level(0, 500)) {
        ok = false;
        fail_stage = 1;
    }
    if (ok && !dht11_wait_level(1, 500)) {
        ok = false;
        fail_stage = 2;
    }
    if (ok && !dht11_wait_level(0, 500)) {
        ok = false;
        fail_stage = 3;
    }

    // Read 40 bits: each bit starts with ~50us low, then high pulse:
    // ~26-28us => 0, ~70us => 1.
    for (int i = 0; ok && i < 40; i++) {
        if (!dht11_wait_level(1, 250)) {
            ok = false;
            fail_stage = 10 + i;
            break;
        }

        int64_t high_start = esp_timer_get_time();
        if (!dht11_wait_level(0, 250)) {
            ok = false;
            fail_stage = 60 + i;
            break;
        }
        int64_t high_time = esp_timer_get_time() - high_start;

        uint8_t bit = (high_time > 40) ? 1 : 0;
        data[i / 8] = (uint8_t)((data[i / 8] << 1) | bit);
    }

    taskEXIT_CRITICAL(&dht11_spinlock);

    if (!ok) {
        ESP_LOGW(TEMP_TAG, "DHT11 read timeout at stage=%d on GPIO%d", fail_stage, DHT11_PIN);
        return false;
    }

    uint8_t checksum = (uint8_t)(data[0] + data[1] + data[2] + data[3]);
    if (checksum != data[4]) {
        ESP_LOGW(TEMP_TAG,
                 "DHT11 checksum mismatch: %u vs %u (raw=%u,%u,%u,%u,%u)",
                 (unsigned)checksum,
                 (unsigned)data[4],
                 (unsigned)data[0],
                 (unsigned)data[1],
                 (unsigned)data[2],
                 (unsigned)data[3],
                 (unsigned)data[4]);
        return false;
    }

    *humidity = (float)data[0] + ((float)data[1] * 0.1f);
    *temperature = (float)data[2] + ((float)data[3] * 0.1f);
    return true;
}

void send_temperature_to_server(float temperature, float humidity) {
    if (!wifi_connected || !mqtt_connected || iotc_mqtt_client == NULL) {
        ESP_LOGW(TEMP_TAG, "MQTT not connected, skipping telemetry publish");
        return;
    }

    char payload[192];
    snprintf(payload,
             sizeof(payload),
             "{\"temperature\":%.1f,\"humidity\":%.0f,\"cry_detected\":%s}",
             temperature,
             humidity,
             cry_detected ? "true" : "false");

    char topic[128];
    snprintf(topic,
             sizeof(topic),
             "devices/%s/messages/events/",
             IOTC_DEVICE_ID);

    int msg_id = esp_mqtt_client_publish(iotc_mqtt_client, topic, payload, 0, 1, 0);
    if (msg_id < 0) {
        ESP_LOGW(TEMP_TAG, "Telemetry publish failed (msg_id=%d): %s", msg_id, payload);
    } else {
        ESP_LOGI(TEMP_TAG, "Telemetry published (msg_id=%d): %s", msg_id, payload);
    }
}

void temperature_task(void *pvParameters) {
    (void)pvParameters;

    // DHT11 requires power-up stabilization time.
    vTaskDelay(pdMS_TO_TICKS(2000));

    while (1) {
        float temperature = 0.0f;
        float humidity = 0.0f;

        bool read_ok = false;
        for (int attempt = 0; attempt < 3; attempt++) {
            if (dht11_read(&temperature, &humidity)) {
                read_ok = true;
                break;
            }

            vTaskDelay(pdMS_TO_TICKS(50));
        }

        if (read_ok) {
            ESP_LOGI(TEMP_TAG, "DHT11: temperature=%.1f C humidity=%.0f%%", temperature, humidity);
            latest_temperature_c = temperature;
            latest_humidity_pct = humidity;
            latest_temp_humidity_valid = true;
            send_temperature_to_server(temperature, humidity);
        } else {
            ESP_LOGW(TEMP_TAG, "DHT11 read failed");
        }

        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}

// ======================= WAV FILE CREATION =======================

/**
 * @brief Create a WAV file header
 */
typedef struct {
    char riff[4];           // "RIFF"
    uint32_t file_size;     // File size - 8
    char wave[4];           // "WAVE"
    char fmt[4];            // "fmt "
    uint32_t fmt_size;      // 16 for PCM
    uint16_t audio_format;  // 1 for PCM
    uint16_t num_channels;  // 1 for mono
    uint32_t sample_rate;   // 16000
    uint32_t byte_rate;     // sample_rate * num_channels * bits_per_sample/8
    uint16_t block_align;   // num_channels * bits_per_sample/8
    uint16_t bits_per_sample; // 16
    char data[4];           // "data"
    uint32_t data_size;     // num_samples * num_channels * bits_per_sample/8
} wav_header_t;

/**
 * @brief Fill WAV header for the given number of samples
 */
static void create_wav_header(wav_header_t *header, uint32_t num_samples) {
    uint32_t data_size = num_samples * sizeof(int16_t);
    
    memcpy(header->riff, "RIFF", 4);
    header->file_size = 36 + data_size;
    memcpy(header->wave, "WAVE", 4);
    memcpy(header->fmt, "fmt ", 4);
    header->fmt_size = 16;
    header->audio_format = 1;       // PCM
    header->num_channels = 1;       // Mono
    header->sample_rate = I2S_SAMPLE_RATE;
    header->byte_rate = I2S_SAMPLE_RATE * 1 * sizeof(int16_t);
    header->block_align = 1 * sizeof(int16_t);
    header->bits_per_sample = 16;
    memcpy(header->data, "data", 4);
    header->data_size = data_size;
}

// ======================= I2S AUDIO FUNCTIONS =======================

/**
 * @brief Initialize I2S for audio input
 */
static esp_err_t i2s_init(void) {
    // ESP-IDF v5.5+: use the new I2S driver APIs (esp_driver_i2s).
    // XIAO ESP32S3 Sense mic hat uses a PDM mic, so we initialize PDM RX mode.

    i2s_chan_config_t chan_cfg = I2S_CHANNEL_DEFAULT_CONFIG(I2S_PORT, I2S_ROLE_MASTER);
    chan_cfg.dma_desc_num = 8;
    chan_cfg.dma_frame_num = 1024;

    esp_err_t ret = i2s_new_channel(&chan_cfg, NULL, &i2s_rx_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to create I2S channel: %s", esp_err_to_name(ret));
        return ret;
    }

#if BOARD_SEEED_XIAO_ESP32S3_SENSE
    // In PDM RX mode:
    //  - .gpio_cfg.clk is the PDM clock output
    //  - .gpio_cfg.din is the PDM data input
    i2s_pdm_rx_config_t pdm_rx_cfg = {
        .clk_cfg = I2S_PDM_RX_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
        .slot_cfg = I2S_PDM_RX_SLOT_PCM_FMT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .clk = (gpio_num_t)I2S_WS_PIN,
            .din = (gpio_num_t)I2S_DATA_IN_PIN,
            .invert_flags = {
                .clk_inv = false,
            },
        },
    };

    ret = i2s_channel_init_pdm_rx_mode(i2s_rx_handle, &pdm_rx_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init I2S PDM RX mode: %s", esp_err_to_name(ret));
        return ret;
    }
#else
    i2s_std_config_t std_cfg = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(I2S_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = I2S_GPIO_UNUSED,
            .bclk = (gpio_num_t)I2S_BCK_PIN,
            .ws = (gpio_num_t)I2S_WS_PIN,
            .dout = I2S_GPIO_UNUSED,
            .din = (gpio_num_t)I2S_DATA_IN_PIN,
            .invert_flags = {
                .mclk_inv = false,
                .bclk_inv = false,
                .ws_inv = false,
            },
        },
    };

    ret = i2s_channel_init_std_mode(i2s_rx_handle, &std_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to init I2S STD RX mode: %s", esp_err_to_name(ret));
        return ret;
    }
#endif

    ret = i2s_channel_enable(i2s_rx_handle);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "Failed to enable I2S RX channel: %s", esp_err_to_name(ret));
        return ret;
    }

    ESP_LOGI(TAG, "I2S initialized successfully (new driver)");
    return ESP_OK;
}

/**
 * @brief Read audio samples from I2S
 * @param buffer Buffer to store samples
 * @param num_samples Number of samples to read
 * @return Number of samples actually read
 */
static size_t i2s_read_samples(int16_t *buffer, size_t num_samples) {
    size_t bytes_read = 0;
    size_t bytes_to_read = num_samples * sizeof(int16_t);
    
    esp_err_t ret = i2s_channel_read(i2s_rx_handle, buffer, bytes_to_read, &bytes_read, portMAX_DELAY);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2S read failed: %s", esp_err_to_name(ret));
        return 0;
    }
    
    return bytes_read / sizeof(int16_t);
}

// ======================= EDGE IMPULSE LOCAL INFERENCE =======================

/**
 * @brief Callback to provide audio data to Edge Impulse
 */
static int get_audio_signal_data(size_t offset, size_t length, float *out_ptr) {
    // Convert int16_t samples to float (normalized to -1.0 to 1.0)
    for (size_t i = 0; i < length; i++) {
        out_ptr[i] = (float)audio_buffer_local[offset + i] / 32768.0f;
    }
    return 0;
}

/**
 * @brief Run local Edge Impulse inference on 1-second audio window
 * @return true if crying detected with high confidence
 */
static bool run_local_inference(void) {
    // Create signal from callback
    signal_t signal;
    signal.total_length = EI_CLASSIFIER_RAW_SAMPLE_COUNT;
    signal.get_data = &get_audio_signal_data;
    
    // Run classifier
    ei_impulse_result_t result = {0};
    EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
    
    if (err != EI_IMPULSE_OK) {
        ESP_LOGE(TAG, "Classifier error: %d", err);
        return false;
    }
    
    // Find the "crying" class result
    float crying_confidence = 0.0f;
    float noise_confidence = 0.0f;
    
    for (size_t ix = 0; ix < EI_CLASSIFIER_LABEL_COUNT; ix++) {
        if (strcmp(result.classification[ix].label, "crying") == 0) {
            crying_confidence = result.classification[ix].value;
        } else if (strcmp(result.classification[ix].label, "noise") == 0) {
            noise_confidence = result.classification[ix].value;
        }
    }
    
    ESP_LOGI(TAG, "Local inference - Crying: %.2f%%, Noise: %.2f%% (DSP: %d ms, Inference: %d ms)",
             crying_confidence * 100.0f, noise_confidence * 100.0f,
             result.timing.dsp, result.timing.classification);
    
    return (crying_confidence >= CRY_CONFIDENCE_THRESHOLD);
}

// ======================= WIFI FUNCTIONS =======================

static void enable_wifi_debug_logs(void) {
    // Increase verbosity to pinpoint where auth/4-way handshake fails.
    // These tags are provided by ESP-IDF components; if a tag doesn't exist,
    // esp_log_level_set() is harmless.
    esp_log_level_set("wifi", ESP_LOG_DEBUG);
    esp_log_level_set("wpa", ESP_LOG_DEBUG);
    esp_log_level_set("wpa2", ESP_LOG_DEBUG);
    esp_log_level_set("wpa_supplicant", ESP_LOG_DEBUG);
    esp_log_level_set("supplicant", ESP_LOG_DEBUG);
    esp_log_level_set("esp_supplicant", ESP_LOG_DEBUG);
    esp_log_level_set("eap", ESP_LOG_DEBUG);
    esp_log_level_set("pp", ESP_LOG_DEBUG);
    esp_log_level_set("net80211", ESP_LOG_DEBUG);
    esp_log_level_set("esp_netif", ESP_LOG_DEBUG);
}

static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        // Connection is initiated by wifi_init() after a scan/config step.
        ESP_LOGI(TAG, "WiFi STA started");
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_CONNECTED) {
        // Reset failure streak once we associate.
        g_wifi_fail_streak = 0;
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        wifi_connected = false;

        const wifi_event_sta_disconnected_t *disc = (const wifi_event_sta_disconnected_t *)event_data;
        if (disc) {
            ESP_LOGW(TAG, "WiFi disconnected (reason=%d/%s). Reconnecting...",
                     (int)disc->reason,
                     wifi_disconnect_reason_to_str(disc->reason));
            ESP_LOGW(TAG,
                     "WiFi disconnect details: ssid='%.*s' bssid=%02x:%02x:%02x:%02x:%02x:%02x",
                     (int)disc->ssid_len,
                     (const char *)disc->ssid,
                     disc->bssid[0], disc->bssid[1], disc->bssid[2], disc->bssid[3], disc->bssid[4], disc->bssid[5]);
        } else {
            ESP_LOGW(TAG, "WiFi disconnected. Reconnecting...");
        }

        const uint8_t reason = disc ? disc->reason : 0;
        // Treat auth/assoc/handshake failures as a single "link setup" failure bucket.
        // Different routers report different disconnect reasons for essentially the same failure.
        const bool is_security_failure = (reason == WIFI_REASON_AUTH_EXPIRE) ||
                         (reason == WIFI_REASON_AUTH_FAIL) ||
                         (reason == WIFI_REASON_HANDSHAKE_TIMEOUT) ||
                         (reason == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT) ||
                         (reason == WIFI_REASON_ASSOC_EXPIRE) ||
                         (reason == WIFI_REASON_ASSOC_FAIL) ||
                         (reason == WIFI_REASON_NOT_AUTHED) ||
                         (reason == WIFI_REASON_ASSOC_NOT_AUTHED) ||
                         (reason == WIFI_REASON_BEACON_TIMEOUT) ||
                         (reason == WIFI_REASON_CONNECTION_FAIL);

        if (is_security_failure) {
            g_wifi_fail_streak++;
        } else {
            g_wifi_fail_streak = 0;
        }

        // If we keep failing to authenticate, try the next BSSID candidate (mesh/extender/neighbors).
        if (is_security_failure && g_wifi_fail_streak >= 3 && g_ap_candidate_count > 1) {
            g_wifi_fail_streak = 0;
            g_ap_candidate_index = (g_ap_candidate_index + 1) % g_ap_candidate_count;
            const wifi_ap_record_t &cand = g_ap_candidates[g_ap_candidate_index];

            ESP_LOGW(TAG,
                     "WiFi: rotating to candidate %d/%d BSSID=%02x:%02x:%02x:%02x:%02x:%02x ch=%d rssi=%d auth=%s",
                     g_ap_candidate_index + 1,
                     g_ap_candidate_count,
                     cand.bssid[0], cand.bssid[1], cand.bssid[2], cand.bssid[3], cand.bssid[4], cand.bssid[5],
                     (int)cand.primary,
                     (int)cand.rssi,
                     wifi_authmode_to_str(cand.authmode));

            wifi_config_t wifi_config = {};
            strlcpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid));
            strlcpy((char *)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password));
            wifi_config.sta.threshold.authmode = WIFI_AUTH_OPEN;
            wifi_config.sta.pmf_cfg.capable = true;
            wifi_config.sta.pmf_cfg.required = false;
            wifi_config.sta.failure_retry_cnt = 10;
            wifi_config.sta.bssid_set = 1;
            memcpy(wifi_config.sta.bssid, cand.bssid, sizeof(wifi_config.sta.bssid));
            wifi_config.sta.channel = cand.primary;

            esp_wifi_disconnect();
            ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
            esp_wifi_connect();
            return;
        }

        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi connected! IP: " IPSTR, IP2STR(&event->ip_info.ip));
        wifi_connected = true;
        g_wifi_fail_streak = 0;
    }
}

static esp_err_t wifi_init(void) {
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    sta_netif = esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    // Avoid stale Wi-Fi data in NVS (old credentials/PMK/BSSID) causing auth loops.
    // Keep Wi-Fi config in RAM and clear any persisted Wi-Fi config.
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_restore());

    esp_event_handler_instance_t instance_any_id;
    esp_event_handler_instance_t instance_got_ip;
    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID,
                                                        &wifi_event_handler, NULL, &instance_any_id));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP,
                                                        &wifi_event_handler, NULL, &instance_got_ip));

    if (!WIFI_SSID || WIFI_SSID[0] == '\0') {
        ESP_LOGE(TAG, "WiFi SSID not configured.");
        return ESP_ERR_INVALID_ARG;
    }

    ESP_LOGI(TAG, "WiFi config: ssid_len=%d pass_len=%d",
             (int)strlen(WIFI_SSID),
             (int)(WIFI_PASS ? strlen(WIFI_PASS) : 0));

    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_start());

    // Power-save can cause frequent disconnects on some phone hotspots/routers.
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    // Force conservative, widely-compatible PHY settings.
    // Some routers in "n/ax only" or 40MHz-heavy configs can behave poorly;
    // forcing HT20 + b/g/n typically improves compatibility.
    {
        esp_err_t bw_err = esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW_HT20);
        if (bw_err != ESP_OK) {
            ESP_LOGW(TAG, "esp_wifi_set_bandwidth(HT20) failed: %s", esp_err_to_name(bw_err));
        }
        esp_err_t proto_err = esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
        if (proto_err != ESP_OK) {
            ESP_LOGW(TAG, "esp_wifi_set_protocol(b/g/n) failed: %s", esp_err_to_name(proto_err));
        }
    }

    // Scan and log AP details for diagnosis (authmode/ciphers/RSSI/channel).
    // We use scan results only to decide whether the AP is WPA3-only.
    wifi_ap_record_t best_ap = {};
    const bool ap_found = wifi_scan_and_log_target_ap(WIFI_SSID, &best_ap);

    wifi_config_t wifi_config = {};
    strlcpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid));
    strlcpy((char *)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password));
    // Router is configured as WPA2-PSK (AES). Use a WPA2 minimum to avoid
    // accidentally attempting weaker/mismatched networks with the same SSID.
    wifi_config.sta.threshold.authmode = WIFI_AUTH_WPA2_PSK;

    // Conservative scan/connect behavior.
    // Note: failure_retry_cnt only applies when scan_method is WIFI_ALL_CHANNEL_SCAN.
    wifi_config.sta.scan_method = WIFI_ALL_CHANNEL_SCAN;
    wifi_config.sta.sort_method = WIFI_CONNECT_AP_BY_SIGNAL;

    // Disable optional roaming/transition features to improve compatibility with
    // routers/mesh systems that advertise these capabilities but behave poorly.
    wifi_config.sta.rm_enabled = 0;
    wifi_config.sta.btm_enabled = 0;
    wifi_config.sta.mbo_enabled = 0;
    wifi_config.sta.ft_enabled = 0;
    wifi_config.sta.owe_enabled = 0;
    wifi_config.sta.transition_disable = 0;
    wifi_config.sta.listen_interval = 3;

    // PMF (802.11w):
    // - WPA3 requires PMF.
    // - Many WPA2/WPA3 transition-mode routers behave better when the STA is PMF-capable.
    // We always advertise PMF capability, and only REQUIRE PMF for WPA3-only networks.
    const bool ap_is_wpa3_only = (ap_found && best_ap.authmode == WIFI_AUTH_WPA3_PSK);
    wifi_config.sta.pmf_cfg.capable = true;
    wifi_config.sta.pmf_cfg.required = ap_is_wpa3_only;
    wifi_config.sta.failure_retry_cnt = 10;

    ESP_LOGI(TAG, "WiFi PMF: capable=%d required=%d", (int)wifi_config.sta.pmf_cfg.capable, (int)wifi_config.sta.pmf_cfg.required);

    // Do NOT pin BSSID/channel initially. Some routers/mesh setups can reject
    // pinned connects; we only pin when rotating candidates after repeated failures.
    wifi_config.sta.bssid_set = 0;
    wifi_config.sta.channel = 0;

#if CONFIG_ESP_WIFI_ENABLE_WPA3_SAE
    // Help WPA3-only and WPA2/WPA3 transition-mode networks.
    wifi_config.sta.sae_pwe_h2e = WPA3_SAE_PWE_BOTH;
#endif

    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_connect());

    ESP_LOGI(TAG, "WiFi initialization complete (SSID: %s)", WIFI_SSID);
    return ESP_OK;
}

// ======================= HTTP CLIENT FOR AZURE =======================

/**
 * @brief HTTP event handler for debugging
 */
static esp_err_t http_event_handler(esp_http_client_event_t *evt) {
    switch (evt->event_id) {
        case HTTP_EVENT_ERROR:
            ESP_LOGE(TAG, "HTTP error");
            break;
        case HTTP_EVENT_ON_DATA:
            ESP_LOGI(TAG, "HTTP response: %.*s", evt->data_len, (char *)evt->data);
            break;
        default:
            break;
    }
    return ESP_OK;
}

/**
 * @brief Send 10-second WAV audio to Azure for prediction
 * @param samples Audio samples buffer
 * @param num_samples Number of samples (should be SAMPLES_FOR_AZURE)
 */
static bool send_audio_to_azure(int16_t *samples, size_t num_samples) {
    if (!wifi_connected) {
        ESP_LOGW(TAG, "WiFi not connected, skipping Azure prediction");
        return false;
    }

    if (!is_cloud_network_ready()) {
        ESP_LOGW(TAG, "Network IP/DNS not ready, skipping Azure prediction");
        return false;
    }
    
    // Skip only when memory is critically low.
    const size_t internal_free = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    const size_t internal_largest = heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    if (internal_free < 25000 || internal_largest < 12000) {
        ESP_LOGW(TAG,
                 "Skipping Azure upload due low memory (internal_free=%u internal_largest=%u)",
                 (unsigned)internal_free,
                 (unsigned)internal_largest);
        return false;
    }

    ESP_LOGI(TAG, "Preparing to send %zu samples (%.1f seconds) to Azure...",
             num_samples, (float)num_samples / I2S_SAMPLE_RATE);

    // Heap diagnostics (helps identify fragmentation/capacity issues).
    ESP_LOGI(TAG,
             "Heap before upload: internal_free=%u internal_largest=%u psram_free=%u psram_largest=%u",
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
             (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
             (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
    
    // Create WAV file in memory
    wav_header_t wav_header;
    create_wav_header(&wav_header, num_samples);
    
    const size_t wav_size = sizeof(wav_header_t) + (num_samples * sizeof(int16_t));
    
    // Create multipart form data
    // Format: --boundary\r\nContent-Disposition: form-data; name="file"; filename="cry.wav"\r\n
    //         Content-Type: audio/wav\r\n\r\n[WAV DATA]\r\n--boundary--\r\n
    
    const char *boundary = "----ESP32BoundaryABC123";
    
    // Calculate total size for multipart data
    char header_part[256];
    snprintf(header_part, sizeof(header_part),
             "--%s\r\n"
             "Content-Disposition: form-data; name=\"file\"; filename=\"cry.wav\"\r\n"
             "Content-Type: audio/wav\r\n\r\n",
             boundary);
    
    char footer_part[64];
    snprintf(footer_part, sizeof(footer_part), "\r\n--%s--\r\n", boundary);
    
    size_t header_len = strlen(header_part);
    size_t footer_len = strlen(footer_part);
    size_t total_size = header_len + wav_size + footer_len;

    // Allocate the whole multipart payload in one contiguous buffer.
    // Prefer PSRAM to avoid internal heap fragmentation / low internal heap.
    uint8_t *post_data = (uint8_t *)heap_caps_malloc(total_size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (post_data == NULL) {
        post_data = (uint8_t *)heap_caps_malloc(total_size, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    if (post_data == NULL) {
        ESP_LOGE(TAG, "Failed to allocate POST buffer (%u bytes)", (unsigned)total_size);
        ESP_LOGI(TAG,
                 "Heap after alloc fail: internal_free=%u internal_largest=%u psram_free=%u psram_largest=%u",
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                 (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM),
                 (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_SPIRAM));
        return false;
    }

    // Assemble multipart data: header + WAV(header+PCM) + footer
    memcpy(post_data, header_part, header_len);
    memcpy(post_data + header_len, &wav_header, sizeof(wav_header_t));
    memcpy(post_data + header_len + sizeof(wav_header_t), samples, num_samples * sizeof(int16_t));
    memcpy(post_data + header_len + wav_size, footer_part, footer_len);
    
    // Configure HTTP client
    char content_type[64];
    snprintf(content_type, sizeof(content_type), "multipart/form-data; boundary=%s", boundary);
    
    // In C++ (ESP-IDF builds main as C++), designated initializers can be picky
    // about field order across toolchains/IDF versions. Use assignment-style init.
    esp_http_client_config_t config = {};
    config.url = AZURE_API_URL;
    config.event_handler = http_event_handler;
    config.crt_bundle_attach = esp_crt_bundle_attach;
    // Azure can take >30s to respond on some networks; allow a longer read timeout.
    config.timeout_ms = 60000;
    
    esp_http_client_handle_t client = esp_http_client_init(&config);
    
    esp_http_client_set_method(client, HTTP_METHOD_POST);
    esp_http_client_set_header(client, "Content-Type", content_type);
    esp_http_client_set_post_field(client, (char *)post_data, total_size);
    
    ESP_LOGI(TAG, "Sending %zu bytes to Azure...", total_size);
    
    esp_err_t err = esp_http_client_perform(client);
    bool upload_ok = false;
    if (err == ESP_OK) {
        int status_code = esp_http_client_get_status_code(client);
        ESP_LOGI(TAG, "HTTP POST Status = %d", status_code);
        upload_ok = (status_code >= 200 && status_code < 300);
        if (!upload_ok) {
            ESP_LOGW(TAG, "Azure returned non-success status: %d", status_code);
        }
    } else {
        ESP_LOGE(TAG, "HTTP POST failed: %s", esp_err_to_name(err));
    }
    
    esp_http_client_cleanup(client);
    free(post_data);
    return upload_ok;
}

// ======================= AUDIO CAPTURE TASK =======================

/**
 * @brief Task for continuous audio monitoring and cry detection
 */
static void audio_capture_task(void *arg) {
    ESP_LOGI(TAG, "Audio capture task started");
    
    // Initialize classifier for continuous mode
    run_classifier_init();
    
    uint32_t azure_capture_index = 0;
    bool currently_crying = false;
    bool azure_capture_active = false;
    bool discard_logged_while_busy = false;
    
    while (1) {
        // Read 1 second of audio for local inference
        if (xSemaphoreTake(audio_mutex, portMAX_DELAY) == pdTRUE) {
            size_t samples_read = i2s_read_samples(audio_buffer_local, SAMPLES_FOR_LOCAL_INFERENCE);
            xSemaphoreGive(audio_mutex);
            
            if (samples_read != SAMPLES_FOR_LOCAL_INFERENCE) {
                ESP_LOGW(TAG, "Only read %zu samples, expected %d", samples_read, SAMPLES_FOR_LOCAL_INFERENCE);
                continue;
            }
        }
        
        // Run local inference
        bool local_cry_detected = run_local_inference();

        if (local_cry_detected && !currently_crying) {
            currently_crying = true;
        } else if (!local_cry_detected && currently_crying) {
            ESP_LOGI(TAG, "Crying stopped");
            currently_crying = false;
        }

        // Start one full 10-second capture as soon as cry is detected once,
        // but only if no previous clip is still pending/uploading.
        if (local_cry_detected && !azure_capture_active && !azure_clip_inflight) {
            ESP_LOGI(TAG, "*** CRY DETECTED! Starting 10-second capture for Azure ***");
            azure_capture_active = true;
            azure_clip_inflight = true;
            is_capturing_for_azure = true;
            azure_capture_index = 0;
            discard_logged_while_busy = false;
        } else if (local_cry_detected && !azure_capture_active && azure_clip_inflight) {
            if (!discard_logged_while_busy) {
                ESP_LOGW(TAG, "Cry detected while previous 10-second clip is pending/uploading; discarding this trigger");
                discard_logged_while_busy = true;
            }
        } else if (!local_cry_detected) {
            discard_logged_while_busy = false;
        }

        // Continue filling the full 10-second clip even if local inference turns quiet.
        if (azure_capture_active && azure_capture_index < SAMPLES_FOR_AZURE) {
            size_t samples_to_copy = SAMPLES_FOR_LOCAL_INFERENCE;
            if (azure_capture_index + samples_to_copy > SAMPLES_FOR_AZURE) {
                samples_to_copy = SAMPLES_FOR_AZURE - azure_capture_index;
            }

            memcpy(&audio_buffer_azure[azure_capture_index],
                   audio_buffer_local,
                   samples_to_copy * sizeof(int16_t));
            azure_capture_index += samples_to_copy;

            ESP_LOGI(TAG, "Captured %lu / %d samples for Azure (%.1f seconds)",
                     (unsigned long)azure_capture_index, SAMPLES_FOR_AZURE,
                     (float)azure_capture_index / I2S_SAMPLE_RATE);
        }

        if (azure_capture_active && azure_capture_index >= SAMPLES_FOR_AZURE) {
            ESP_LOGI(TAG, "Queueing 10-second audio clip for Azure upload...");
            queue_audio_for_azure_upload();

            azure_capture_active = false;
            is_capturing_for_azure = false;
            azure_capture_index = 0;
        }
        
        cry_detected = currently_crying;
        
        // Small delay to prevent watchdog issues
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

static void azure_upload_task(void *arg) {
    (void)arg;

    while (1) {
        int16_t *clip = NULL;
        if (azure_upload_queue == NULL) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        if (xQueueReceive(azure_upload_queue, &clip, portMAX_DELAY) == pdTRUE && clip != NULL) {
            ESP_LOGI(TAG, "Uploading queued 10-second audio clip to Azure...");
            while (!send_audio_to_azure(clip, SAMPLES_FOR_AZURE)) {
                ESP_LOGW(TAG, "Azure upload failed, will retry this same 10-second clip in 5 seconds");
                vTaskDelay(pdMS_TO_TICKS(5000));
            }

            free(clip);
            azure_clip_inflight = false;
            ESP_LOGI(TAG, "Azure inference complete for queued clip; new cry triggers are now allowed");
        }
    }
}

// ======================= STATUS REPORTING TASK =======================

/**
 * @brief Task to periodically report system status
 */
static void status_task(void *arg) {
    while (1) {
        ESP_LOGI(TAG, "Status: WiFi=%s, Cry=%s, FreeHeap=%lu bytes",
                 wifi_connected ? "Connected" : "Disconnected",
                 cry_detected ? "CRYING" : "quiet",
                 (unsigned long)esp_get_free_heap_size());
        
        vTaskDelay(pdMS_TO_TICKS(5000));  // Report every 5 seconds
    }
}

// ======================= MAIN APPLICATION =======================

extern "C" void app_main(void) {
    ESP_LOGI(TAG, "====================================");
    ESP_LOGI(TAG, "  Baby Cry Detector - Starting...");
    ESP_LOGI(TAG, "====================================");
    ESP_LOGI(TAG, "Model: %s", EI_CLASSIFIER_PROJECT_NAME);
    ESP_LOGI(TAG, "Classes: crying, noise");
    ESP_LOGI(TAG, "Sample rate: %d Hz", EI_CLASSIFIER_FREQUENCY);
    ESP_LOGI(TAG, "Local window: %d samples (%.2f seconds)",
             EI_CLASSIFIER_RAW_SAMPLE_COUNT,
             (float)EI_CLASSIFIER_RAW_SAMPLE_COUNT / EI_CLASSIFIER_FREQUENCY);
    ESP_LOGI(TAG, "Azure capture: %d samples (%d seconds)",
             SAMPLES_FOR_AZURE, AUDIO_CAPTURE_DURATION_SEC);
    ESP_LOGI(TAG, "Prediction interval: %d ms", PREDICTION_INTERVAL_MS);
    ESP_LOGI(TAG, "====================================");
    
    // Initialize NVS (required for WiFi)
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    // Turn on verbose Wi-Fi/WPA logs for diagnosis.
    enable_wifi_debug_logs();
    
    // Allocate audio buffers
    audio_buffer_local = (int16_t *)heap_caps_malloc(
        SAMPLES_FOR_LOCAL_INFERENCE * sizeof(int16_t), 
        MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    
    audio_buffer_azure = (int16_t *)heap_caps_malloc(
        SAMPLES_FOR_AZURE * sizeof(int16_t),
        MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);  // Use PSRAM for large buffer

    // If PSRAM not available, try internal RAM
    if (audio_buffer_azure == NULL) {
        ESP_LOGW(TAG, "PSRAM not available, using internal RAM for Azure buffer");
        audio_buffer_azure = (int16_t *)heap_caps_malloc(
            SAMPLES_FOR_AZURE * sizeof(int16_t),
            MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
    }
    
    if (audio_buffer_local == NULL || audio_buffer_azure == NULL) {
        ESP_LOGE(TAG, "Failed to allocate audio buffers!");
        ESP_LOGE(TAG, "Local buffer: %s, Azure buffer: %s",
                 audio_buffer_local ? "OK" : "FAILED",
                 audio_buffer_azure ? "OK" : "FAILED");
        return;
    }
    
    ESP_LOGI(TAG, "Audio buffers allocated successfully");
    ESP_LOGI(TAG, "Local buffer: %d bytes", SAMPLES_FOR_LOCAL_INFERENCE * sizeof(int16_t));
    ESP_LOGI(TAG, "Azure buffer: %d bytes", SAMPLES_FOR_AZURE * sizeof(int16_t));
    
    // Create mutex for audio buffer access
    audio_mutex = xSemaphoreCreateMutex();
    if (audio_mutex == NULL) {
        ESP_LOGE(TAG, "Failed to create audio mutex");
        return;
    }

    azure_upload_queue = xQueueCreate(AZURE_UPLOAD_QUEUE_LENGTH, sizeof(int16_t *));
    if (azure_upload_queue == NULL) {
        ESP_LOGE(TAG, "Failed to create Azure upload queue");
        return;
    }
    
    // Initialize I2S
    ret = i2s_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "I2S initialization failed");
        return;
    }
    
    // Initialize WiFi
    ret = wifi_init();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "WiFi initialization failed");
        return;
    }
    
    // Wait a moment for WiFi to connect
    ESP_LOGI(TAG, "Waiting for WiFi connection...");
    vTaskDelay(pdMS_TO_TICKS(5000));

    // Give WiFi additional time so IoT Central can connect before audio load ramps up.
    for (int i = 0; i < 40 && !wifi_connected; i++) {
        vTaskDelay(pdMS_TO_TICKS(500));
    }

    dht11_gpio_init();
    relay_init();

    // First IoT Central connect attempt before starting heavy audio tasks.
    if (!iotc_run_dps_and_connect()) {
        ESP_LOGW(MQTT_TAG, "Initial IoT Central connect failed; background retries will continue");
    }
    
    // Create tasks
    xTaskCreatePinnedToCore(
        audio_capture_task,
        "audio_capture",
        8192,
        NULL,
        5,
        NULL,
        1  // Pin to core 1
    );

    xTaskCreatePinnedToCore(
        azure_upload_task,
        "azure_upload_task",
        8192,
        NULL,
        4,
        NULL,
        0
    );
    
    xTaskCreate(
        status_task,
        "status",
        4096,
        NULL,
        1,
        NULL
    );

    xTaskCreate(
        temperature_task,
        "temperature_task",
        4096,
        NULL,
        5,
        NULL
    );

    xTaskCreate(
        iotc_connection_task,
        "iotc_connection_task",
        8192,
        NULL,
        4,
        NULL
    );
    
    ESP_LOGI(TAG, "System initialized and running!");
}
