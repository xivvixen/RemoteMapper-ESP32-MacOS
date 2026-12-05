#include "api_router.h"
#include "log/app_log.h"
#include "wifi/wifi_manager.h"
#include "version.h"
#include "ble/ble_remote_client.h"
#include "usb/uac_microphone.h"
#include "usb/usb_composite.h"
#include "audio/audio_pipeline.h"
#include "audio/audio_eq_settings.h"
#include "audio/audio_recorder.h"
#include "keymap/key_state_machine.h"
#include "keymap/key_config_storage.h"
#include "nvs/nvs_manager.h"
#include "wol_manager.h"
#include "net/home_assistant.h"
#include "led_indicator.h"
#include "ota/ota_manager.h"
#include "config/config_backup.h"
#include <ArduinoJson.h>

#ifndef REMOTEMAPPER_OTA
#define REMOTEMAPPER_OTA 0
#endif

extern key_mapper_engine_t g_key_engine;

// |H(e^jw)| of one RBJ biquad section, in linear magnitude.
static double api_biquad_mag(const audio_biquad_t *bq, double w) {
    if (!bq) return 1.0;
    const double c1 = cos(w), s1 = sin(w);
    const double c2 = cos(2.0 * w), s2 = sin(2.0 * w);
    const double nr = bq->b0 + bq->b1 * c1 + bq->b2 * c2;
    const double ni = -(bq->b1 * s1 + bq->b2 * s2);
    const double dr = 1.0 + bq->a1 * c1 + bq->a2 * c2;
    const double di = -(bq->a1 * s1 + bq->a2 * s2);
    const double den = sqrt(dr * dr + di * di);
    if (den < 1e-12) return 0.0;
    return sqrt(nr * nr + ni * ni) / den;
}

static String get_query_param(const String& query, const String& key) {
    if (query.length() == 0) return "";
    String needle = key + "=";
    int start = 0;
    while (start < (int)query.length()) {
        int amp = query.indexOf('&', start);
        String pair = (amp < 0) ? query.substring(start) : query.substring(start, amp);
        if (pair.startsWith(needle)) {
            return pair.substring(needle.length());
        }
        if (amp < 0) break;
        start = amp + 1;
    }
    return "";
}

static ApiResponse make_json(int status, const String& body, bool reboot = false) {
    ApiResponse r;
    r.status = status;
    r.content_type = "application/json";
    r.body = body;
    r.reboot_after = reboot;
    return r;
}

ApiResponse api_dispatch(const String& method, const String& uri, const String& body) {
    String path = uri;
    String query = "";
    int qpos = uri.indexOf('?');
    if (qpos >= 0) {
        path = uri.substring(0, qpos);
        query = uri.substring(qpos + 1);
    }

    bool is_get  = method.equalsIgnoreCase("GET");
    bool is_post = method.equalsIgnoreCase("POST");

    if (path == "/api/status" && is_get) {
        JsonDocument doc;
        doc["firmware"] = FIRMWARE_NAME;
        doc["version"] = FIRMWARE_VERSION;
        doc["uptime_sec"] = millis() / 1000;
        doc["ble_state"] = (int)ble_remote_get_state();
        doc["battery_pct"] = ble_remote_get_battery_pct();
        doc["frames_decoded"] = g_audio_pipeline.total_frames_decoded;
        doc["samples_pushed"] = g_audio_pipeline.total_samples_pushed;
        doc["aud_peak_last"] = g_audio_pipeline.dbg_peak_last;
        doc["aud_peak_max"] = g_audio_pipeline.dbg_peak_max;
        doc["aud_nz"] = g_audio_pipeline.dbg_frames_nonzero;
        doc["aud_ring_drop"] = g_audio_pipeline.dbg_ring_drop;
        doc["uac_streaming"] = uac_microphone_is_streaming() ? 1 : 0;
        doc["uac_alt"] = uac_microphone_get_alt();
        doc["uac_ep_in"] = (int)uac_microphone_get_ep_in();
        doc["uac_tx_ok"] = uac_microphone_get_tx_ok();
        doc["uac_tx_zero"] = uac_microphone_get_tx_zero();
        doc["uac_tx_err"] = uac_microphone_get_tx_err();
        doc["uac_tx_fail"] = uac_microphone_get_tx_fail();
        doc["uac_gap1ms"] = uac_microphone_get_gap_bin(0);
        doc["uac_gap2ms"] = uac_microphone_get_gap_bin(1);
        doc["uac_gap4ms"] = uac_microphone_get_gap_bin(2);
        doc["uac_gapbig"] = uac_microphone_get_gap_bin(3);
        doc["uac_test_tone"] = uac_microphone_test_tone_active() ? 1 : 0;
        doc["voice_toggle_active"] = usb_hid_voice_toggle_active() ? 1 : 0;
        doc["voice_mic_open"] = ble_remote_mic_is_open() ? 1 : 0;
        doc["atvv_frames"] = ble_remote_audio_frames();
        doc["atvv_bytes"] = ble_remote_audio_bytes();
        doc["atvv_gap_avg_us"] = ble_remote_audio_gap_avg_us();
        doc["atvv_gap_min_us"] = ble_remote_audio_gap_min_us();
        doc["atvv_gap_max_us"] = ble_remote_audio_gap_max_us();
        doc["aud_eq"] = audio_filter_voice_eq_enabled() ? 1 : 0;
        doc["free_heap"] = ESP.getFreeHeap();
        doc["free_psram"] = ESP.getFreePsram();
        doc["ap_ip"] = wifi_manager_get_ap_ip();
        doc["sta_ip"] = wifi_manager_get_sta_ip();
        doc["sta_connected"] = wifi_manager_is_sta_connected();
        doc["ap_ssid"] = AP_SSID;
        doc["ap_running"] = wifi_manager_is_ap_running();
        doc["mdns_url"] = wifi_manager_get_mdns_url();
        doc["wifi_enabled"] = wifi_manager_get_enabled();
        doc["wifi_policy"] = (int)wifi_manager_get_policy();
        doc["wifi_policy_str"] = wifi_manager_policy_str(wifi_manager_get_policy());
        doc["wifi_timeout_min"] = wifi_manager_get_timeout_min();
        doc["wifi_radio_state"] = (int)wifi_manager_get_radio_state();
        String ap_pass = wifi_manager_get_ap_pass();
        doc["ap_secured"] = (ap_pass.length() >= 8);
        doc["ap_pass"] = ap_pass;

        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    if (path == "/api/logs" && is_get) {
        return make_json(200, app_log_get_json());
    }

    if (path == "/api/logs/clear" && is_post) {
        app_log_clear();
        return make_json(200, "{\"status\":\"cleared\"}");
    }

    // Diagnostics: inject a 1 kHz tone into the USB microphone so the host audio path
    // can be verified without the BLE remote (GET /api/test/tone?on=1|0).
    if (path == "/api/test/tone" && is_get) {
        bool on = (query.indexOf("on=1") >= 0);
        uac_microphone_set_test_tone(on);
        JsonDocument doc;
        doc["test_tone"] = on ? 1 : 0;
        doc["uac_streaming"] = uac_microphone_is_streaming() ? 1 : 0;
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    // Diagnostics: toggle the voice-emphasis EQ (GET /api/test/eq?on=1|0) so the
    // same sentence can be captured with and without it.
    if (path == "/api/test/eq" && is_get) {
        bool on = (query.indexOf("on=0") < 0);
        audio_filter_voice_eq_set_enabled(on);
        JsonDocument doc;
        doc["aud_eq"] = on ? 1 : 0;
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    // -----------------------------------------------------------------------
    // Voice emphasis EQ (GET /api/audio/eq)
    //   (no args)                       -> report the curve applied right now
    //   en=0|1&hp=120&sh=2000&gn=9&sl=0.9[&save=1] -> apply live, maybe persist
    //   reset=1                         -> restore the factory curve
    // The response carries the *measured* magnitude response of the two
    // biquads currently in the pipeline (curve_hz / curve_db), so the Web UI can
    // plot what the device really does instead of re-deriving the RBJ maths.
    // -----------------------------------------------------------------------
    if (path == "/api/audio/eq" && is_get) {
        audio_eq_config_t cfg;
        audio_eq_settings_get(&cfg);

        bool changed = false;
        if (get_query_param(query, "reset") == "1") {
            audio_filter_eq_defaults(&cfg);
            changed = true;
        } else {
            String v;
            if ((v = get_query_param(query, "en")).length()) { cfg.enabled = (v == "1"); changed = true; }
            if ((v = get_query_param(query, "hp")).length())  { cfg.hp_hz = v.toFloat();   changed = true; }
            if ((v = get_query_param(query, "sh")).length())  { cfg.shelf_hz = v.toFloat(); changed = true; }
            if ((v = get_query_param(query, "gn")).length())  { cfg.gain_db = v.toFloat();  changed = true; }
            if ((v = get_query_param(query, "sl")).length())  { cfg.slope = v.toFloat();    changed = true; }
        }

        bool saved = false;
        if (changed) {
            bool persist = (get_query_param(query, "save") == "1");
            saved = audio_eq_settings_apply(&cfg, persist);
            audio_eq_settings_get(&cfg);   // read back the clamped values
            app_log("WEB", "Voice EQ set: %s HP %.0f Hz shelf %.0f Hz %+.1f dB S=%.2f%s",
                    cfg.enabled ? "on" : "off", cfg.hp_hz, cfg.shelf_hz, cfg.gain_db, cfg.slope,
                    saved ? " (saved)" : "");
        }

        JsonDocument doc;
        doc["enabled"]    = cfg.enabled ? 1 : 0;
        doc["hp_hz"]      = cfg.hp_hz;
        doc["shelf_hz"]   = cfg.shelf_hz;
        doc["gain_db"]    = cfg.gain_db;
        doc["slope"]      = cfg.slope;
        doc["sample_rate"] = (int)AUDIO_SAMPLE_RATE;
        doc["saved"]      = saved ? 1 : 0;
        doc["streaming"]  = uac_microphone_is_streaming() ? 1 : 0;

        // Magnitude response of the two cascaded sections, 48 log-spaced points.
        const audio_filter_state_t &flt = g_audio_pipeline.filter;
        JsonArray hz = doc["curve_hz"].to<JsonArray>();
        JsonArray db = doc["curve_db"].to<JsonArray>();
        const int points = 48;
        for (int i = 0; i < points; i++) {
            double hz_f = 50.0 * pow(8000.0 / 50.0, (double)i / (double)(points - 1));
            double w = 2.0 * 3.14159265358979 * hz_f / (double)AUDIO_SAMPLE_RATE;
            double mag = api_biquad_mag(&flt.eq_hp, w) * api_biquad_mag(&flt.eq_shelf, w);
            hz.add((int)(hz_f + 0.5));
            db.add(mag > 1e-6 ? 20.0 * log10(mag) : -120.0);
        }

        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    // -----------------------------------------------------------------------
    // Capture ring control (GET /api/audio/rec?clear=1).  The audio itself is
    // streamed as WAV by GET /api/audio/recording.wav in web_server.cpp.
    // -----------------------------------------------------------------------
    if (path == "/api/audio/rec" && is_get) {
        if (get_query_param(query, "clear") == "1") {
            audio_recorder_clear();
        }
        size_t samples = audio_recorder_snapshot();
        JsonDocument doc;
        doc["samples"]  = (uint32_t)samples;
        doc["seconds"]  = (float)samples / (float)AUDIO_RECORDER_RATE;
        doc["peak"]     = (uint32_t)audio_recorder_peak();
        doc["rms"]      = audio_recorder_rms();
        doc["rate"]     = (int)AUDIO_RECORDER_RATE;
        doc["capacity_seconds"] = (int)AUDIO_RECORDER_MAX_SECONDS;
        doc["streaming"] = uac_microphone_is_streaming() ? 1 : 0;
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    // Diagnostics: open/close the remote ATVV microphone from the host side
    // (GET /api/test/mic?open=1|0) to check whether host-driven streaming works.
    if (path == "/api/test/mic" && is_get) {
        bool open = (query.indexOf("open=0") < 0);
        ble_remote_mic_control(open);
        JsonDocument doc;
        doc["voice_mic_open"] = open ? 1 : 0;
        doc["ble_state"] = (int)ble_remote_get_state();
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    if (path == "/api/wifi/scan" && is_get) {
        if (!wifi_manager_get_enabled()) {
            return make_json(200, "[]");
        }
        return make_json(200, wifi_manager_scan_json());
    }

    if (path == "/api/wifi/config" && is_post) {
        if (body.length() == 0) return make_json(400, "{\"error\":\"missing_body\"}");
        JsonDocument doc;
        if (deserializeJson(doc, body)) return make_json(400, "{\"error\":\"invalid_json\"}");
        String ssid = doc["ssid"] | "";
        String pass = doc["pass"] | "";
        if (ssid.length() == 0) return make_json(400, "{\"error\":\"empty_ssid\"}");
        if (!wifi_manager_save_sta_config(ssid, pass)) {
            return make_json(500, "{\"error\":\"save_failed\"}");
        }
        return make_json(200, "{\"status\":\"ok\",\"hostname\":\"remotemapper.local\"}");
    }

    if (path == "/api/wifi/ap" && is_post) {
        if (body.length() == 0) return make_json(400, "{\"error\":\"missing_body\"}");
        JsonDocument doc;
        if (deserializeJson(doc, body)) return make_json(400, "{\"error\":\"invalid_json\"}");
        String ap_pass = doc["ap_pass"] | "";
        ap_pass.trim();
        if (ap_pass.length() > 0 && ap_pass.length() < 8) {
            return make_json(400, "{\"error\":\"password_too_short\",\"message\":\"AP 密码至少需要 8 位字符，或留空设置为开放热点\"}");
        }
        if (wifi_manager_save_ap_config(ap_pass)) {
            return make_json(200, "{\"status\":\"ok\",\"secured\":" + String(ap_pass.length() >= 8 ? "true" : "false") + "}");
        }
        return make_json(500, "{\"error\":\"save_failed\"}");
    }

    if (path == "/api/keymap" && is_get) {
        return make_json(200, key_config_to_json(&g_key_engine));
    }

    if (path == "/api/keymap/save" && is_post) {
        if (body.length() == 0) return make_json(400, "{\"error\":\"missing_body\"}");
        if (key_config_from_json(&g_key_engine, body)) {
            key_config_storage_save(&g_key_engine);
            return make_json(200, "{\"status\":\"saved\"}");
        }
        return make_json(400, "{\"error\":\"invalid_keymap_format\"}");
    }

    if (path == "/api/keymap/reset" && is_post) {
        key_config_storage_reset_defaults(&g_key_engine);
        app_log("KEYMAP", "Reset keymap to factory defaults via API");
        return make_json(200, "{\"status\":\"reset_ok\"}");
    }

    if (path == "/api/keymap/telemetry" && is_get) {
        return make_json(200, key_telemetry_to_json(&g_key_engine));
    }

    if (path == "/api/ble/scan" && is_get) {
        return make_json(200, ble_remote_scan_devices_json());
    }

    if (path == "/api/ble/connect" && is_post) {
        if (body.length() == 0) {
            app_log("WEB", "BLE connect rejected: missing POST body");
            return make_json(400, "{\"error\":\"missing_body\"}");
        }
        JsonDocument doc;
        if (deserializeJson(doc, body)) {
            app_log("WEB", "BLE connect rejected: invalid JSON payload");
            return make_json(400, "{\"error\":\"invalid_json\"}");
        }
        String mac = doc["mac"] | "";
        String name = doc["name"] | "";
        uint8_t type = doc["type"] | 0;
        if (mac.length() == 0) {
            app_log("WEB", "BLE connect rejected: empty MAC address");
            return make_json(400, "{\"error\":\"empty_mac\"}");
        }
        app_log("WEB", "Connecting to BLE target: %s (%s, Type: %d)",
                name.length() > 0 ? name.c_str() : "Unknown", mac.c_str(), (int)type);
        bool ok = ble_remote_connect_target(mac, type, name);
        return make_json(200, ok ? "{\"status\":\"ok\"}" : "{\"status\":\"failed\"}");
    }

    if (path == "/api/ble/unpair" && is_post) {
        app_log("WEB", "BLE unpair requested via API");
        ble_remote_unpair();
        return make_json(200, "{\"status\":\"ok\"}");
    }

    if (path == "/api/ble/info" && is_get) {
        return make_json(200, ble_remote_get_connected_info());
    }

    if (path == "/api/ble/reconnect" && is_post) {
        app_log("BLE", "Triggered manual reconnect scan via API");
        ble_remote_trigger_reconnect();
        return make_json(200, "{\"status\":\"reconnecting\"}");
    }

    if (path == "/api/system/restart" && is_post) {
        app_log("SYSTEM", "Rebooting ESP32 via API...");
        return make_json(200, "{\"status\":\"rebooting\"}", true);
    }

    if (path == "/api/power" && is_get) {
        JsonDocument doc;
        doc["policy"] = (int)wifi_manager_get_policy();
        doc["policy_str"] = wifi_manager_policy_str(wifi_manager_get_policy());
        doc["timeout_min"] = wifi_manager_get_timeout_min();
        doc["radio_state"] = (int)wifi_manager_get_radio_state();
        doc["radio_state_str"] = wifi_manager_state_str(wifi_manager_get_radio_state());
        doc["wifi_enabled"] = wifi_manager_get_enabled();
        doc["last_activity_sec"] = wifi_manager_get_last_activity_ms() / 1000;
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    if (path == "/api/power" && is_post) {
        if (body.length() == 0) return make_json(400, "{\"error\":\"missing_body\"}");
        JsonDocument doc;
        if (deserializeJson(doc, body)) return make_json(400, "{\"error\":\"invalid_json\"}");

        bool policy_changed = false;
        if (!doc["policy"].isNull()) {
            int p = doc["policy"] | -1;
            if (p < (int)WIFI_POLICY_ALWAYS_ON || p > (int)WIFI_POLICY_DISABLED) {
                return make_json(400, "{\"error\":\"invalid_policy\",\"hint\":\"0=always_on,1=on_demand,2=disabled\"}");
            }
            wifi_policy_t old_p = wifi_manager_get_policy();
            if (wifi_manager_set_policy((wifi_policy_t)p)) {
                policy_changed = (wifi_manager_get_policy() != old_p);
            }
        }
        if (!doc["timeout_min"].isNull()) {
            uint32_t t = doc["timeout_min"] | 0xFFFFFFFF;
            if (!wifi_manager_set_timeout_min(t)) {
                return make_json(400, "{\"error\":\"invalid_timeout\",\"hint\":\"1,5,10,30,0(never)\"}");
            }
        }

        JsonDocument res;
        res["status"] = "ok";
        res["policy"] = (int)wifi_manager_get_policy();
        res["policy_str"] = wifi_manager_policy_str(wifi_manager_get_policy());
        res["timeout_min"] = wifi_manager_get_timeout_min();
        res["reboot_required"] = policy_changed;
        String out;
        serializeJson(res, out);
        return make_json(200, out);
    }

    if (path == "/api/nvs" && is_get) {
        return make_json(200, nvs_manager_dump_json());
    }

    if (path == "/api/nvs/save" && is_post) {
        return make_json(403, "{\"error\":\"disabled\",\"message\":\"全量 NVS 直接回写功能已被禁用，按键配置请使用 /api/keymap/save 导入。\"}");
    }

    if (path == "/api/nvs/reset" && is_post) {
        if (nvs_manager_erase_all()) {
            return make_json(200, "{\"status\":\"erased\",\"message\":\"NVS已清空，系统即将重启...\"}", true);
        }
        return make_json(500, "{\"error\":\"erase_failed\"}");
    }

    if (path == "/api/ha" && is_get) {
        return make_json(200, ha_get_config_json());
    }

    if (path == "/api/ha" && is_post) {
        if (body.length() == 0) return make_json(400, "{\"error\":\"missing_body\"}");
        JsonDocument d;
        if (deserializeJson(d, body)) return make_json(400, "{\"error\":\"invalid_json\"}");
        String url = d["url"] | "", token = d["token"] | "";
        if (!ha_configure(url, token)) {
            return make_json(400, "{\"error\":\"invalid_config\",\"message\":\"请输入有效的 http(s) 地址和长期令牌\"}");
        }
        if (!wifi_manager_get_enabled()) {
            return make_json(200, "{\"connected\":false,\"message\":\"配置已保存（当前 Wi-Fi 已关闭，无法立即测试连通性）\"}");
        }
        String message;
        bool ok = ha_test_connection(&message);
        JsonDocument out;
        out["connected"] = ok;
        out["message"] = message;
        String json;
        serializeJson(out, json);
        return make_json(ok ? 200 : 502, json);
    }

    if (path == "/api/led" && is_get) {
        JsonDocument doc;
        doc["brightness"] = led_indicator_get_brightness();
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
    }

    if (path == "/api/led" && is_post) {
        if (body.length() == 0) return make_json(400, "{\"error\":\"missing_body\"}");
        JsonDocument doc;
        if (deserializeJson(doc, body) || doc["brightness"].isNull()) {
            return make_json(400, "{\"error\":\"invalid_payload\"}");
        }
        int b = doc["brightness"] | -1;
        if (b < 0 || b > 100) {
            return make_json(400, "{\"error\":\"invalid_brightness\"}");
        }
        led_indicator_set_brightness((uint8_t)b);
        JsonDocument out;
        out["status"] = "ok";
        out["brightness"] = led_indicator_get_brightness();
        String json;
        serializeJson(out, json);
        return make_json(200, json);
    }

    if (path == "/api/wol/test" && is_post) {
        if (!wifi_manager_get_enabled()) {
            return make_json(400, "{\"status\":\"error\",\"message\":\"当前 Wi-Fi 已关闭，无法发送局域网 WOL 魔术包\"}");
        }
        String mac = "";
        uint16_t port = 9;
        if (body.length() > 0) {
            JsonDocument doc;
            if (!deserializeJson(doc, body)) {
                if (doc["mac"].is<const char*>()) mac = doc["mac"].as<String>();
                if (doc["port"].is<int>()) port = (uint16_t)doc["port"].as<int>();
            }
        }
        if (mac.length() == 0) mac = get_query_param(query, "mac");
        String qport = get_query_param(query, "port");
        if (qport.length() > 0) port = (uint16_t)qport.toInt();
        if (port == 0) port = 9;

        mac.trim();
        if (mac.length() == 0) {
            return make_json(400, "{\"status\":\"error\",\"message\":\"缺少 MAC 地址\"}");
        }
        if (wol_manager_send_str(mac.c_str(), port)) {
            return make_json(200, "{\"status\":\"ok\",\"message\":\"Wake-on-LAN 唤醒魔术包已广播发送\"}");
        }
        return make_json(400, "{\"status\":\"error\",\"message\":\"发送失败，请检查 MAC 地址格式是否正确 (如 AA:BB:CC:DD:EE:FF)\"}");
    }

    if (path == "/api/ota/status" && is_get) {
#if REMOTEMAPPER_OTA
        const ota_status_t* st = ota_manager_get_status();
        JsonDocument doc;
        doc["supported"] = st->enabled;
        doc["in_progress"] = st->in_progress;
        doc["last_success"] = st->last_success;
        doc["last_error"] = ota_manager_error_str();
        doc["version"] = FIRMWARE_VERSION;
        doc["running_label"] = st->running_label ? st->running_label : "";
        doc["running_addr"] = st->running_addr;
        doc["target_label"] = st->target_label ? st->target_label : "";
        doc["target_addr"] = st->target_addr;
        doc["target_capacity"] = st->target_capacity;
        doc["received"] = st->received;
        doc["total"] = st->total;
        doc["rollback_armed"] = st->rollback_armed;
        doc["boot_fail_count"] = st->boot_fail_count;
        String out;
        serializeJson(doc, out);
        return make_json(200, out);
#else
        return make_json(200, "{\"supported\":false,\"message\":\"当前型号固件未启用在线升级\"}");
#endif
    }

    if (path == "/api/config/export" && is_get) {
        bool full = (get_query_param(query, "mode") == "full");
        ApiResponse r = make_json(200, config_backup_export(full));
        r.filename = String("RemoteMapper_Config_") + (full ? "full_" : "safe_") + FIRMWARE_VERSION + ".json";
        return r;
    }

    if (path == "/api/config/import" && is_post) {
        if (body.length() == 0) {
            return make_json(400, "{\"status\":\"error\",\"message\":\"缺少备份内容\"}");
        }
        String err = config_backup_import(body);
        if (err.length() == 0) {
            return make_json(200, "{\"status\":\"ok\",\"message\":\"配置已恢复，正在重启设备...\",\"reboot_required\":true}", true);
        }
        return make_json(400, String("{\"status\":\"error\",\"message\":\"恢复失败: ") + err + "\"}");
    }

    return make_json(404, "{\"error\":\"not_found\"}");
}
