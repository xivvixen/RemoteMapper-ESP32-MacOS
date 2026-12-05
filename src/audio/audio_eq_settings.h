#pragma once

#include "audio/audio_filter.h"

#ifdef __cplusplus
extern "C" {
#endif

// Persistence for the user-tunable voice-emphasis curve (NVS namespace
// "audio_eq").  The curve is applied to the live audio pipeline immediately,
// so changing it in the Web UI is audible on the very next sentence.

void audio_eq_settings_init(void);
void audio_eq_settings_get(audio_eq_config_t *out);
// Applies and (optionally) persists.  Returns true when the value was stored.
bool audio_eq_settings_apply(const audio_eq_config_t *cfg, bool persist);

#ifdef __cplusplus
}
#endif