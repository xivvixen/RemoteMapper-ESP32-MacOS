#include "web_server.h"
#include "web_ui.h"
#include "api_router.h"
#include "log/app_log.h"
#include "ota/ota_manager.h"
#include "audio/audio_recorder.h"
#include <WebServer.h>

static WebServer s_server(80);

// ---------------------------------------------------------------------------
// GET /api/audio/recording.wav
//
// Streams the PSRAM capture ring as a 16 kHz mono 16-bit WAV so the browser can
// play back exactly what the host is receiving (post EQ + post AGC).  The body
// is written straight to the socket: a 192 KB String would fragment the heap,
// and setContentLength() + sendContent() is what WebServer expects for binary.
// ---------------------------------------------------------------------------
static void handle_audio_wav() {
    const size_t samples = audio_recorder_snapshot();
    const int16_t *pcm = audio_recorder_snapshot_data();
    const uint32_t data_bytes = (uint32_t)(samples * sizeof(int16_t));
    const uint32_t rate = AUDIO_RECORDER_RATE;

    uint8_t hdr[44];
    memcpy(hdr + 0, "RIFF", 4);
    uint32_t riff = 36u + data_bytes;
    hdr[4] = riff & 0xFF; hdr[5] = (riff >> 8) & 0xFF; hdr[6] = (riff >> 16) & 0xFF; hdr[7] = (riff >> 24) & 0xFF;
    memcpy(hdr + 8, "WAVEfmt ", 8);
    hdr[16] = 16; hdr[17] = 0; hdr[18] = 0; hdr[19] = 0;   // fmt chunk size
    hdr[20] = 1;  hdr[21] = 0;                              // PCM
    hdr[22] = 1;  hdr[23] = 0;                              // mono
    hdr[24] = rate & 0xFF; hdr[25] = (rate >> 8) & 0xFF; hdr[26] = (rate >> 16) & 0xFF; hdr[27] = (rate >> 24) & 0xFF;
    uint32_t byte_rate = rate * 2u;
    hdr[28] = byte_rate & 0xFF; hdr[29] = (byte_rate >> 8) & 0xFF; hdr[30] = (byte_rate >> 16) & 0xFF; hdr[31] = (byte_rate >> 24) & 0xFF;
    hdr[32] = 2; hdr[33] = 0;                               // block align
    hdr[34] = 16; hdr[35] = 0;                              // bits per sample
    memcpy(hdr + 36, "data", 4);
    hdr[40] = data_bytes & 0xFF; hdr[41] = (data_bytes >> 8) & 0xFF;
    hdr[42] = (data_bytes >> 16) & 0xFF; hdr[43] = (data_bytes >> 24) & 0xFF;

    s_server.sendHeader("Cache-Control", "no-store");
    s_server.setContentLength(44u + data_bytes);
    s_server.send(200, "audio/wav", "");
    s_server.sendContent((const char *)hdr, sizeof(hdr));

    const uint8_t *bytes = (const uint8_t *)pcm;
    size_t offset = 0;
    while (offset < data_bytes) {
        size_t chunk = data_bytes - offset;
        if (chunk > 2048) chunk = 2048;
        s_server.sendContent((const char *)(bytes + offset), chunk);
        offset += chunk;
        delay(0);   // let the WiFi/TCP task drain between writes
    }
    s_server.client().flush();
}

#ifndef REMOTEMAPPER_OTA
#define REMOTEMAPPER_OTA 0
#endif

static void handle_root() {
    s_server.sendHeader("Connection", "close");
    s_server.send(200, "text/html; charset=utf-8", INDEX_HTML);
}

static void send_api_response(const ApiResponse& r) {
    if (r.filename.length() > 0) {
        s_server.sendHeader("Content-Disposition", String("attachment; filename=") + r.filename);
    }
    if (r.reboot_after) {
        s_server.sendHeader("Connection", "close");
    }
    s_server.send(r.status, r.content_type, r.body);
    if (r.reboot_after) {
        delay(400);
        ESP.restart();
    }
}

static void handle_api_dispatch(const char* method) {
    String uri = s_server.uri();
    // WebServer::uri() drops the query string, so rebuild it from the parsed
    // arguments. Previously only mode/mac/port were forwarded, which silently
    // broke /api/test/tone?on=1 and /api/test/mic?open=1.
    String query = "";
    for (int i = 0; i < s_server.args(); i++) {
        String name = s_server.argName(i);
        if (name == "plain" || name == "body") continue;
        query += (query.length() ? "&" : "") + name + "=" + s_server.arg(i);
    }
    if (query.length() > 0) {
        uri += "?" + query;
    }

    String body = "";
    if (s_server.hasArg("plain")) {
        body = s_server.arg("plain");
    } else if (s_server.hasArg("body")) {
        body = s_server.arg("body");
    }

    send_api_response(api_dispatch(method, uri, body));
}

static void handle_api_get()  { handle_api_dispatch("GET"); }
static void handle_api_post() { handle_api_dispatch("POST"); }

#if REMOTEMAPPER_OTA
static void handle_ota_upload() {
    HTTPUpload& upload = s_server.upload();
    switch (upload.status) {
        case UPLOAD_FILE_START:
            app_log("OTA", "Upload start: %s (%u bytes)", upload.filename.c_str(), upload.totalSize);
            if (!ota_manager_begin(upload.totalSize)) {
                app_log("OTA", "Upload rejected: %s", ota_manager_error_str());
            }
            break;
        case UPLOAD_FILE_WRITE:
            if (ota_manager_write(upload.buf, upload.currentSize) != upload.currentSize) {
                app_log("OTA", "Write error at +%u bytes: %s",
                        (unsigned int)ota_manager_get_status()->received,
                        ota_manager_error_str());
            }
            break;
        case UPLOAD_FILE_END:
            app_log("OTA", "Upload complete, verifying image...");
            ota_manager_end();
            break;
        case UPLOAD_FILE_ABORTED:
            app_log("OTA", "Upload aborted by client");
            ota_manager_abort();
            break;
        default:
            break;
    }
}

static void handle_ota_done() {
    const ota_status_t* st = ota_manager_get_status();
    if (st->last_success) {
        s_server.sendHeader("Connection", "close");
        s_server.send(200, "application/json", "{\"success\":true,\"message\":\"固件升级成功，设备重启中，请稍候约 20~40 秒...\"}");
        delay(300);
        ESP.restart();
    } else {
        s_server.sendHeader("Connection", "close");
        s_server.send(500, "application/json",
                      String("{\"success\":false,\"message\":\"固件升级失败: ") + ota_manager_error_str() + "\"}");
    }
}
#endif

static void handle_captive_portal() {
    String host = s_server.hostHeader();
    if (host != "192.168.4.1" && host != "remotemapper.local") {
        s_server.sendHeader("Location", "http://192.168.4.1/", true);
        s_server.send(302, "text/plain", "");
        return;
    }
    handle_root();
}

void web_server_init(void) {
    s_server.on("/", HTTP_GET, handle_root);
    s_server.on("/api/audio/recording.wav", HTTP_GET, handle_audio_wav);

    const char* get_routes[] = {
        "/api/status", "/api/logs", "/api/wifi/scan", "/api/keymap",
        "/api/keymap/telemetry", "/api/ble/scan", "/api/ble/info",
        "/api/nvs", "/api/power", "/api/ha", "/api/led",
        "/api/ota/status", "/api/config/export",
        // Diagnostic endpoints implemented in api_router.cpp.  They must be
        // whitelisted here: any unregistered path falls through to
        // handle_captive_portal() and answers 302 to 192.168.4.1.
        "/api/test/tone", "/api/test/mic", "/api/test/eq",
        // Voice emphasis tuning + capture playback for the Web UI.
        "/api/audio/eq", "/api/audio/rec"
    };
    for (const char* r : get_routes) {
        s_server.on(r, HTTP_GET, handle_api_get);
    }

    const char* post_routes[] = {
        "/api/logs/clear", "/api/wifi/config", "/api/wifi/ap",
        "/api/keymap/save", "/api/keymap/reset", "/api/wol/test",
        "/api/ha", "/api/led", "/api/ble/connect", "/api/ble/unpair",
        "/api/ble/reconnect", "/api/nvs/save", "/api/nvs/reset",
        "/api/power", "/api/system/restart", "/api/config/import"
    };
    for (const char* r : post_routes) {
        s_server.on(r, HTTP_POST, handle_api_post);
    }

#if REMOTEMAPPER_OTA
    s_server.on("/api/ota/upload", HTTP_POST, handle_ota_done, handle_ota_upload);
#else
    s_server.on("/api/ota/upload", HTTP_POST, []() {
        s_server.send(501, "application/json", "{\"supported\":false,\"message\":\"当前型号固件未启用在线升级\"}");
    });
#endif

    // Captive Portal probe redirects
    s_server.on("/generate_204", HTTP_GET, handle_captive_portal);
    s_server.on("/hotspot-detect.html", HTTP_GET, handle_captive_portal);
    s_server.on("/canonical.html", HTTP_GET, handle_captive_portal);
    s_server.on("/connecttest.txt", HTTP_GET, handle_captive_portal);
    s_server.onNotFound(handle_captive_portal);

    s_server.begin();
    app_log("WEB", "HTTP Web Server started on port 80");
}

void web_server_task(void) {
    s_server.handleClient();
}
