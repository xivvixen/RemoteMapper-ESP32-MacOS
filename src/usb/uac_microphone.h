#pragma once

#include <stdint.h>
#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

bool uac_microphone_init(void);
void uac_microphone_task(void);
bool uac_microphone_is_streaming(void);
uint8_t uac_microphone_get_ep_in(void);

// --- Diagnostics / self test (exposed through /api/status and /api/test/*) ---
void     uac_microphone_set_test_tone(bool on);
bool     uac_microphone_test_tone_active(void);
uint32_t uac_microphone_get_tx_ok(void);
uint32_t uac_microphone_get_tx_zero(void);
uint32_t uac_microphone_get_tx_err(void);
uint32_t uac_microphone_get_tx_fail(void);
// Completion cadence histogram: bins are <1.5 ms, <2.5 ms, <4 ms and the rest.
uint32_t uac_microphone_get_gap_bin(int index);
uint8_t  uac_microphone_get_alt(void);

#ifdef __cplusplus
}
#endif
