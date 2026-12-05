#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Second-order IIR section (transposed direct form II), RBJ cookbook design.
typedef struct {
    float b0, b1, b2;   // feed-forward coefficients (normalised by a0)
    float a1, a2;       // feedback coefficients
    float z1, z2;       // state
} audio_biquad_t;

typedef struct {
    int16_t prev_decoded;
    int16_t last_sample;
    float   dc_x;
    float   dc_y;
    audio_biquad_t eq_hp;      // rumble / breath high-pass
    audio_biquad_t eq_shelf;   // articulation high shelf
} audio_filter_state_t;

// User-tunable voice emphasis, exposed through /api/audio/eq and the Web UI.
typedef struct {
    bool  enabled;
    float hp_hz;        // high-pass corner, 40..400 Hz
    float shelf_hz;     // high shelf corner, 800..7000 Hz
    float gain_db;      // shelf gain, -12..+18 dB
    float slope;        // shelf slope S, 0.3..2.0
} audio_eq_config_t;

void audio_filter_init(audio_filter_state_t *state);
void audio_filter_declip(audio_filter_state_t *state, int16_t *samples, size_t count, int16_t threshold);
void audio_filter_lowpass(audio_filter_state_t *state, int16_t *samples, size_t count);
void audio_filter_dc_block(audio_filter_state_t *state, int16_t *samples, size_t count);
// Voice emphasis (high-pass + high shelf).  Runtime switchable so the effect can
// be A/B compared against the untouched chain on the same sentence.
void audio_filter_voice_eq(audio_filter_state_t *state, int16_t *samples, size_t count);
void audio_filter_voice_eq_set_enabled(bool enabled);
bool audio_filter_voice_eq_enabled(void);

// Fill in the factory curve: off none, 120 Hz high-pass + 9 dB shelf at 2 kHz.
void audio_filter_eq_defaults(audio_eq_config_t *cfg);
// Clamp every field into the range the UI is allowed to set.
void audio_filter_eq_clamp(audio_eq_config_t *cfg);
// Store the curve and re-design both biquads on the live filter state.  The
// configuration is remembered module-wide, so a later audio_filter_init()
// (each voice session resets the filter state) picks the same curve up again.
void audio_filter_configure_eq(audio_filter_state_t *state, const audio_eq_config_t *cfg);
void audio_filter_get_eq_config(audio_eq_config_t *out);

#ifdef __cplusplus
}
#endif
