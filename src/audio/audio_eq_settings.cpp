#include "audio_eq_settings.h"
#include "audio/audio_pipeline.h"
#include "log/app_log.h"
#include <Preferences.h>

namespace {
constexpr const char *kNamespace = "audio_eq";
constexpr const char *kKeySaved   = "saved";
constexpr const char *kKeyEnabled = "en";
constexpr const char *kKeyHp      = "hp";
constexpr const char *kKeyShelf   = "sh";
constexpr const char *kKeyGain    = "gn";
constexpr const char *kKeySlope   = "sl";
}  // namespace

void audio_eq_settings_init(void) {
    audio_eq_config_t cfg;
    audio_filter_eq_defaults(&cfg);
    bool loaded = false;

    Preferences prefs;
    if (prefs.begin(kNamespace, true)) {
        loaded = prefs.getBool(kKeySaved, false);
        if (loaded) {
            cfg.enabled  = prefs.getBool(kKeyEnabled, cfg.enabled);
            cfg.hp_hz    = prefs.getFloat(kKeyHp, cfg.hp_hz);
            cfg.shelf_hz = prefs.getFloat(kKeyShelf, cfg.shelf_hz);
            cfg.gain_db  = prefs.getFloat(kKeyGain, cfg.gain_db);
            cfg.slope    = prefs.getFloat(kKeySlope, cfg.slope);
        }
        prefs.end();
    }

    audio_filter_eq_clamp(&cfg);
    audio_pipeline_apply_eq(&cfg);
    app_log("AUDIO", "Voice EQ %s from %s: HP %.0f Hz, shelf %.0f Hz %+.1f dB (S=%.2f)",
            cfg.enabled ? "ON" : "OFF", loaded ? "NVS" : "defaults",
            cfg.hp_hz, cfg.shelf_hz, cfg.gain_db, cfg.slope);
}

void audio_eq_settings_get(audio_eq_config_t *out) {
    audio_pipeline_get_eq(out);
}

bool audio_eq_settings_apply(const audio_eq_config_t *cfg, bool persist) {
    if (!cfg) return false;
    audio_eq_config_t applied = *cfg;
    audio_filter_eq_clamp(&applied);
    audio_pipeline_apply_eq(&applied);
    if (!persist) return false;

    Preferences prefs;
    if (!prefs.begin(kNamespace, false)) {
        app_log("AUDIO", "Failed to open NVS namespace %s, EQ change is volatile", kNamespace);
        return false;
    }
    prefs.putBool(kKeySaved, true);
    prefs.putBool(kKeyEnabled, applied.enabled);
    prefs.putFloat(kKeyHp, applied.hp_hz);
    prefs.putFloat(kKeyShelf, applied.shelf_hz);
    prefs.putFloat(kKeyGain, applied.gain_db);
    prefs.putFloat(kKeySlope, applied.slope);
    prefs.end();
    return true;
}