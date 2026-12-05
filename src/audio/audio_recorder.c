#include "audio_recorder.h"
#include <string.h>
#include <math.h>
#include <esp_heap_caps.h>

// app_log.h pulls in Arduino.h (String), so plain C translation units declare
// the one entry point they need, exactly like audio_pipeline.c does.
extern void app_log(const char* tag, const char* format, ...);

#define REC_CAPACITY ((size_t)AUDIO_RECORDER_RATE * AUDIO_RECORDER_MAX_SECONDS)

static int16_t *s_ring = NULL;      // circular capture buffer (PSRAM)
static int16_t *s_snap = NULL;      // linear copy handed to the HTTP handler
static size_t   s_written = 0;      // monotonic sample counter
static size_t   s_snap_samples = 0;
static volatile bool s_ready = false;
// The HTTP task copies the ring while the USB callback keeps writing to it; a
// short busy flag keeps the WAV contiguous (a few dropped samples during the
// copy are inaudible, a torn buffer is not).
static volatile bool s_copying = false;

bool audio_recorder_init(void) {
    if (s_ring && s_snap) return true;
    s_ring = (int16_t *)heap_caps_malloc(REC_CAPACITY * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    s_snap = (int16_t *)heap_caps_malloc(REC_CAPACITY * sizeof(int16_t), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
    if (!s_ring || !s_snap) {
        if (s_ring) { heap_caps_free(s_ring); s_ring = NULL; }
        if (s_snap) { heap_caps_free(s_snap); s_snap = NULL; }
        app_log("REC", "PSRAM allocation for the %u s capture ring failed (PSRAM missing?)",
                (unsigned int)AUDIO_RECORDER_MAX_SECONDS);
        return false;
    }
    memset(s_ring, 0, REC_CAPACITY * sizeof(int16_t));
    s_written = 0;
    s_snap_samples = 0;
    s_ready = true;
    app_log("REC", "Audio capture ring ready: %u s, %u KB in PSRAM",
            (unsigned int)AUDIO_RECORDER_MAX_SECONDS, (unsigned int)((REC_CAPACITY * 2) / 1024));
    return true;
}

void audio_recorder_push(const int16_t *samples, size_t count) {
    if (!s_ready || s_copying || !samples || !count) return;
    size_t pos = s_written % REC_CAPACITY;
    size_t first = REC_CAPACITY - pos;
    if (first > count) first = count;
    memcpy(&s_ring[pos], samples, first * sizeof(int16_t));
    if (count > first) {
        memcpy(&s_ring[0], samples + first, (count - first) * sizeof(int16_t));
    }
    s_written += count;
}

void audio_recorder_clear(void) {
    if (!s_ready) return;
    memset(s_ring, 0, REC_CAPACITY * sizeof(int16_t));
    s_written = 0;
    s_snap_samples = 0;
}

size_t audio_recorder_snapshot(void) {
    if (!s_ready) return 0;
    s_copying = true;
    size_t avail = s_written < REC_CAPACITY ? s_written : REC_CAPACITY;
    if (!avail) { s_snap_samples = 0; s_copying = false; return 0; }
    size_t start = s_written % REC_CAPACITY;   // oldest sample once wrapped
    size_t first = REC_CAPACITY - start;
    if (first > avail) first = avail;
    memcpy(s_snap, &s_ring[start], first * sizeof(int16_t));
    if (avail > first) memcpy(&s_snap[first], &s_ring[0], (avail - first) * sizeof(int16_t));
    s_snap_samples = avail;
    s_copying = false;
    return avail;
}

const int16_t *audio_recorder_snapshot_data(void) { return s_snap; }

uint16_t audio_recorder_peak(void) {
    uint16_t peak = 0;
    for (size_t i = 0; i < s_snap_samples; i++) {
        int32_t v = s_snap[i];
        if (v < 0) v = -v;
        if (v > peak) peak = (uint16_t)v;
    }
    return peak;
}

uint32_t audio_recorder_rms(void) {
    if (!s_snap_samples) return 0;
    // Integer-only: sum of squares in 64 bit, then a floating point root.
    uint64_t acc = 0;
    for (size_t i = 0; i < s_snap_samples; i++) {
        int32_t v = s_snap[i];
        acc += (uint64_t)(v * v);
    }
    return (uint32_t)sqrt((double)acc / (double)s_snap_samples);
}