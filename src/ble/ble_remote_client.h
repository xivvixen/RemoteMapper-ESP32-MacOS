#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <Arduino.h>
#include "app_config.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    BLE_STATE_DISCONNECTED = 0,
    BLE_STATE_SCANNING,
    BLE_STATE_CONNECTING,
    BLE_STATE_CONNECTED,
    BLE_STATE_TALKING
} ble_remote_state_t;

/**
 * @brief Initialize NimBLE Client for Xiaomi Remote
 */
void ble_remote_init(void);

/**
 * @brief Main BLE task tick (handles state machine, watchdogs, and keep-alive packets)
 */
void ble_remote_task(void);

/**
 * @brief Get current BLE connection state
 */
ble_remote_state_t ble_remote_get_state(void);

/**
 * @brief Trigger manual reconnect / re-scan
 */
void ble_remote_trigger_reconnect(void);

/**
 * @brief Scan for nearby BLE devices and return JSON list
 */
String ble_remote_scan_devices_json(void);

/**
 * @brief Manually connect and pair to specific BLE device by MAC address, address type, and optional name
 */
bool ble_remote_connect_target(const String& mac_str, uint8_t addr_type, const String& dev_name);

/**
 * @brief Manually connect and pair to specific BLE device by MAC address
 */
bool ble_remote_connect_mac(const String& mac_str);

/**
 * @brief Unpair and clear saved remote MAC address
 */
void ble_remote_unpair(void);

/**
 * @brief Get connected remote name and MAC
 */
String ble_remote_get_connected_info(void);

/**
 * @brief Get connected remote battery level percentage (0~100, or -1 if unknown/disconnected)
 */
int ble_remote_get_battery_pct(void);

/**
 * @brief Ask the remote to open (true) or close (false) its ATVV microphone stream.
 *        Used by the host-side voice dispatch to keep the mic streaming after the
 *        physical button has been released (handsfree / toggle dictation).
 */
void ble_remote_mic_control(bool open);

/**
 * @brief Whether the host currently wants the remote microphone stream kept open
 */
bool ble_remote_mic_is_open(void);

/**
 * @brief ATVV audio notification statistics (frames / bytes / inter-frame gap)
 *        Used to identify the remote's real audio frame rate (8 kHz vs 16 kHz)
 *        and the BLE packet loss ratio.
 */
uint32_t ble_remote_audio_frames(void);
uint32_t ble_remote_audio_bytes(void);
uint32_t ble_remote_audio_gap_avg_us(void);
uint32_t ble_remote_audio_gap_min_us(void);
uint32_t ble_remote_audio_gap_max_us(void);
void     ble_remote_audio_stats_reset(void);

#ifdef __cplusplus
}
#endif
