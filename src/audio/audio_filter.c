#include "audio_filter.h"
#include "app_config.h"
#include <stdlib.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Voice-emphasis EQ
// ---------------------------------------------------------------------------
// Measured on the real remote: the long-term spectrum peaks around 300 Hz and
// is already ~20 dB down at 800 Hz and ~40 dB down at 4 kHz; the 3-tap triangle
// smoother in audio_pipeline.c then removes another ~6 dB at 4 kHz.  Everything
// the ASR needs (2-5 kHz articulation) is the part that got destroyed, so the
// result sounds muffled and dictation has to guess.
// Two fixed RBJ biquads put the missing band back:
//   * 2nd-order high-pass at 120 Hz - kills hand/table rumble and breath noise,
//     which otherwise eats AGC headroom and makes the file sound boomy;
//   * high shelf +9 dB above 2 kHz - lifts consonants.  A full pre-emphasis
//     (1 - 0.95 z^-1) was deliberately not used: it would add another ~12 dB at
//     4 kHz on top of IMA-ADPCM quantisation noise and turn hiss into whistle.
// Roughly 20 flops per sample per stage, i.e. well under 1 % of one core at
// 16 kHz.  The stage is runtime switchable (/api/test/eq) purely so it can be
// A/B compared on the same sentence.
#define EQ_PI                3.14159265358979323846f
#define EQ_HP_FREQ_HZ        120.0f
#define EQ_HP_Q              0.7071f
#define EQ_SHELF_FREQ_HZ     2000.0f
#define EQ_SHELF_GAIN_DB     9.0f
#define EQ_SHELF_SLOPE       0.9f

// Forward declarations: the config API below is deliberately next to the state
// it mutates, while the coefficient designers live further down.
static void biquad_design_highpass(audio_biquad_t *bq, float f0, float q, float fs);
static void biquad_design_highshelf(audio_biquad_t *bq, float f0, float gain_db, float slope, float fs);

static volatile bool s_eq_enabled = true;
// Live curve.  Defaults are the measured compensation for this remote; the Web
// UI can move them and audio_filter_configure_eq() keeps this in sync so a
// per-session audio_filter_init() reproduces the user's settings.
static audio_eq_config_t s_eq_cfg = {
    true, EQ_HP_FREQ_HZ, EQ_SHELF_FREQ_HZ, EQ_SHELF_GAIN_DB, EQ_SHELF_SLOPE
};

void audio_filter_eq_defaults(audio_eq_config_t *cfg) {
    if (!cfg) return;
    cfg->enabled  = true;
    cfg->hp_hz    = EQ_HP_FREQ_HZ;
    cfg->shelf_hz = EQ_SHELF_FREQ_HZ;
    cfg->gain_db  = EQ_SHELF_GAIN_DB;
    cfg->slope    = EQ_SHELF_SLOPE;
}

void audio_filter_eq_clamp(audio_eq_config_t *cfg) {
    if (!cfg) return;
    if (!(cfg->hp_hz    >= 40.0f))   cfg->hp_hz    = 40.0f;
    if (!(cfg->hp_hz    <= 400.0f))  cfg->hp_hz    = 400.0f;
    if (!(cfg->shelf_hz >= 800.0f))  cfg->shelf_hz = 800.0f;
    if (!(cfg->shelf_hz <= 7000.0f)) cfg->shelf_hz = 7000.0f;
    if (!(cfg->gain_db  >= -12.0f))  cfg->gain_db  = -12.0f;
    if (!(cfg->gain_db  <= 18.0f))   cfg->gain_db  = 18.0f;
    if (!(cfg->slope    >= 0.3f))    cfg->slope    = 0.3f;
    if (!(cfg->slope    <= 2.0f))    cfg->slope    = 2.0f;
}

void audio_filter_get_eq_config(audio_eq_config_t *out) {
    if (out) *out = s_eq_cfg;
}

void audio_filter_configure_eq(audio_filter_state_t *state, const audio_eq_config_t *cfg) {
    if (!cfg) return;
    audio_eq_config_t c = *cfg;
    audio_filter_eq_clamp(&c);
    s_eq_cfg = c;
    s_eq_enabled = c.enabled;
    if (!state) return;
    biquad_design_highpass(&state->eq_hp, c.hp_hz, EQ_HP_Q, (float)AUDIO_SAMPLE_RATE);
    biquad_design_highshelf(&state->eq_shelf, c.shelf_hz, c.gain_db, c.slope, (float)AUDIO_SAMPLE_RATE);
}

static void biquad_reset(audio_biquad_t *bq) {
    bq->z1 = 0.0f;
    bq->z2 = 0.0f;
}

// RBJ cookbook high-pass (Q form).
static void biquad_design_highpass(audio_biquad_t *bq, float f0, float q, float fs) {
    float w0    = 2.0f * EQ_PI * f0 / fs;
    float cosw  = cosf(w0);
    float alpha = sinf(w0) / (2.0f * q);
    float a0    = 1.0f + alpha;
    bq->b0 = ((1.0f + cosw) * 0.5f) / a0;
    bq->b1 = (-(1.0f + cosw)) / a0;
    bq->b2 = bq->b0;
    bq->a1 = (-2.0f * cosw) / a0;
    bq->a2 = (1.0f - alpha) / a0;
    biquad_reset(bq);
}

// RBJ cookbook high shelf (S form): gain_db applied above f0, unity below.
static void biquad_design_highshelf(audio_biquad_t *bq, float f0, float gain_db, float slope, float fs) {
    float A     = powf(10.0f, gain_db / 40.0f);
    float w0    = 2.0f * EQ_PI * f0 / fs;
    float cosw  = cosf(w0);
    float sinw  = sinf(w0);
    float alpha = sinw * 0.5f * sqrtf((A + 1.0f / A) * (1.0f / slope - 1.0f) + 2.0f);
    float two_sqrtA_alpha = 2.0f * sqrtf(A) * alpha;
    float a0 =        (A + 1.0f) - (A - 1.0f) * cosw + two_sqrtA_alpha;
    bq->b0 =  A * ((A + 1.0f) + (A - 1.0f) * cosw + two_sqrtA_alpha) / a0;
    bq->b1 = -2.0f * A * ((A - 1.0f) + (A + 1.0f) * cosw) / a0;
    bq->b2 =  A * ((A + 1.0f) + (A - 1.0f) * cosw - two_sqrtA_alpha) / a0;
    bq->a1 =  2.0f * ((A - 1.0f) - (A + 1.0f) * cosw) / a0;
    bq->a2 =   ((A + 1.0f) - (A - 1.0f) * cosw - two_sqrtA_alpha) / a0;
    biquad_reset(bq);
}

// In-place, transposed direct form II, saturating at the 16-bit rails.
static void biquad_process(audio_biquad_t *bq, int16_t *samples, size_t count) {
    float z1 = bq->z1;
    float z2 = bq->z2;
    for (size_t i = 0; i < count; i++) {
        float x = (float)samples[i];
        float y = bq->b0 * x + z1;
        z1 = bq->b1 * x - bq->a1 * y + z2;
        z2 = bq->b2 * x - bq->a2 * y;
        if (y > 32767.0f)  y = 32767.0f;
        else if (y < -32768.0f) y = -32768.0f;
        samples[i] = (int16_t)y;
    }
    // Flush denormals so a long silent stretch cannot slow the audio task down.
    if (fabsf(z1) < 1e-9f) z1 = 0.0f;
    if (fabsf(z2) < 1e-9f) z2 = 0.0f;
    bq->z1 = z1;
    bq->z2 = z2;
}

void audio_filter_voice_eq(audio_filter_state_t *state, int16_t *samples, size_t count) {
    if (!state || !samples || count == 0 || !s_eq_enabled) return;
    biquad_process(&state->eq_hp, samples, count);
    biquad_process(&state->eq_shelf, samples, count);
}

void audio_filter_voice_eq_set_enabled(bool enabled) { s_eq_enabled = enabled; s_eq_cfg.enabled = enabled; }
bool audio_filter_voice_eq_enabled(void)            { return s_eq_enabled; }

void audio_filter_init(audio_filter_state_t *state) {
    if (!state) return;
    state->prev_decoded = 0;
    state->last_sample = 0;
    state->dc_x = 0.0f;
    state->dc_y = 0.0f;
    // Re-design from the live curve: every voice session re-initialises the
    // filter state, and the user's saved shape must survive that.
    biquad_design_highpass(&state->eq_hp, s_eq_cfg.hp_hz, EQ_HP_Q, (float)AUDIO_SAMPLE_RATE);
    biquad_design_highshelf(&state->eq_shelf, s_eq_cfg.shelf_hz, s_eq_cfg.gain_db,
                            s_eq_cfg.slope, (float)AUDIO_SAMPLE_RATE);
}

void audio_filter_declip(audio_filter_state_t *state, int16_t *samples, size_t count, int16_t threshold) {
    if (!state || !samples || count == 0) return;

    int32_t prev = state->prev_decoded;
    for (size_t i = 0; i < count; i++) {
        int32_t p = (i == 0) ? prev : samples[i - 1];
        int32_t nx = (i == count - 1) ? samples[i] : samples[i + 1];
        int32_t cur = samples[i];

        int32_t dp = abs(cur - p);
        int32_t dn = abs(cur - nx);
        int32_t nd = abs(nx - p);
        int32_t min_d = (dp < dn) ? dp : dn;

        if (dp > threshold && dn > threshold && min_d > nd * 2) {
            samples[i] = (int16_t)((p + nx) / 2);
        }
    }
    state->prev_decoded = samples[count - 1];
}

void audio_filter_lowpass(audio_filter_state_t *state, int16_t *samples, size_t count) {
    if (!state || !samples || count == 0) return;

    int32_t prev = state->last_sample;
    for (size_t i = 0; i < count - 1; i++) {
        int32_t cur = samples[i];
        samples[i] = (int16_t)((prev + (cur * 2) + samples[i + 1]) >> 2);
        prev = cur;
    }
    // Smooth the boundary sample
    samples[count - 1] = (int16_t)((prev + (samples[count - 1] * 3)) >> 2);
    state->last_sample = samples[count - 1];
}

void audio_filter_dc_block(audio_filter_state_t *state, int16_t *samples, size_t count) {
    if (!state || !samples || count == 0) return;

    float y_prev = state->dc_y;
    float x_prev = state->dc_x;
    const float R = 0.985f; // ~80Hz High-Pass cutoff @ 16kHz sample rate

    for (size_t i = 0; i < count; i++) {
        float x = (float)samples[i];
        float y = x - x_prev + R * y_prev;
        x_prev = x;
        y_prev = y;

        if (y > 32767.0f) y = 32767.0f;
        else if (y < -32768.0f) y = -32768.0f;
        samples[i] = (int16_t)y;
    }

    state->dc_x = x_prev;
    state->dc_y = y_prev;
}
