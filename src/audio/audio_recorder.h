#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

// Rolling capture of the samples the UAC microphone hands to the host, kept in
// PSRAM so the web UI can play back (and spectrally compare) what the ASR will
// actually receive.  Six seconds at 16 kHz mono 16-bit is 192 KB, which will not
// fit comfortably in internal RAM next to the BLE stack.
#define AUDIO_RECORDER_MAX_SECONDS 6
#define AUDIO_RECORDER_RATE        16000

bool   audio_recorder_init(void);
void   audio_recorder_push(const int16_t *samples, size_t count);
void   audio_recorder_clear(void);

// Copies the ring into a linear snapshot (oldest first) and returns its length
// in samples.  Pointers stay valid until the next snapshot call.
size_t audio_recorder_snapshot(void);
const int16_t *audio_recorder_snapshot_data(void);
uint16_t audio_recorder_peak(void);   // peak |sample| of the snapshot
uint32_t audio_recorder_rms(void);    // RMS of the snapshot, in sample units

#ifdef __cplusplus
}
#endif