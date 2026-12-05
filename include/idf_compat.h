#pragma once

// Cross-version shims for the ESP-IDF APIs this firmware touches.
//
// The firmware was written against the Arduino core 2.x line (ESP-IDF 4.4),
// so platformio.ini pins espressif32@^6.9.0.  The shims below keep a newer
// core (ESP-IDF 5.x) from exploding into "too few arguments" errors if the
// platform is ever bumped again.

#include "esp_idf_version.h"

// ---- TinyUSB usbd_edpt_xfer ---------------------------------------------
// ESP-IDF 5.x added a fifth `bool retry` argument.
#if ESP_IDF_VERSION_MAJOR >= 5
#define USB_EDPT_XFER(rhport, ep, buf, len) \
    usbd_edpt_xfer((rhport), (ep), (uint8_t*)(buf), (len), false)
#else
#define USB_EDPT_XFER(rhport, ep, buf, len) \
    usbd_edpt_xfer((rhport), (ep), (uint8_t*)(buf), (len))
#endif

// ---- NVS entry iterator -------------------------------------------------
// ESP-IDF 4.4: nvs_entry_find() RETURNS the iterator, nvs_entry_next() takes
// it by value.  ESP-IDF 5.x: both are out-parameters and the find call gained
// an extra argument, so the two spellings cannot be mixed in one loop body.
#if ESP_IDF_VERSION_MAJOR >= 5
#define NVS_ITER_BEGIN(it)                    \
    nvs_iterator_t it = nullptr;              \
    esp_err_t it_res = nvs_entry_find("nvs", NULL, NVS_TYPE_ANY, &it)
#define NVS_ITER_VALID(it) ((it_res) == ESP_OK && (it) != nullptr)
#define NVS_ITER_NEXT(it) ((void)((it_res) = nvs_entry_next(&(it))))
#define NVS_ITER_END(it)  do { if (it) nvs_release_iterator(it); } while (0)
#else
#define NVS_ITER_BEGIN(it) \
    nvs_iterator_t it = nvs_entry_find("nvs", NULL, NVS_TYPE_ANY)
#define NVS_ITER_VALID(it) ((it) != nullptr)
#define NVS_ITER_NEXT(it) ((void)((it) = nvs_entry_next(it)))
#define NVS_ITER_END(it)  do { if (it) nvs_release_iterator(it); } while (0)
#endif
