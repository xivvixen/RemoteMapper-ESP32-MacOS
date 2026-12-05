#include "usb/uac_microphone.h"
#include "esp32-hal-tinyusb.h"
#include "led_indicator.h"
#include "audio/audio_pipeline.h"
#include "audio/audio_recorder.h"
#include "log/app_log.h"
#include "tusb.h"
#include "device/usbd_pvt.h"
#include "soc/usb_struct.h"
#include "idf_compat.h"

#define UAC_DESC_TOTAL_LEN  108

static uint8_t s_uac_ep_in   = 0;
static uint8_t s_uac_itf_ac  = 0;
static uint8_t s_uac_itf_as  = 0;
static uint8_t s_uac_str_idx = 0;
static uint8_t s_uac_alt     = 0;
static volatile bool s_uac_streaming   = false;
static bool          s_uac_initialized = false;

// Controls
static uint8_t  s_mic_mute   = 0;
static int16_t  s_mic_volume = 0x0000;

// USB audio endpoint geometry.  A full-speed isochronous IN endpoint carries
// UAC_EP_WMAX bytes every UAC_EP_INTERVAL frames (1 frame = 1 ms), and 16 kHz
// mono 16-bit needs 32 bytes per ms on average.  32 B @ 1 ms is the textbook
// choice, but this controller only completes one transfer every ~2 ms (the
// completion callback always misses the following frame), so the host received
// just ~500 of the 1000 packets it asked for and the whole stream ran at half
// speed.  UAC_EP_WMAX 64 therefore puts two frames of audio in every packet,
// which keeps the *average* rate correct, and macOS AudUSBAudio accepts the
// stream unchanged (measured: 48128 samples in 3 s, i.e. 16000/s).
#ifndef UAC_EP_WMAX
#define UAC_EP_WMAX        64
#endif
#ifndef UAC_EP_INTERVAL
#define UAC_EP_INTERVAL    1
#endif
#define UAC_PKT_BYTES      UAC_EP_WMAX
#define UAC_PKTS_PER_XFER  1
#define UAC_XFER_BYTES     (UAC_PKT_BYTES * UAC_PKTS_PER_XFER)
#define UAC_XFER_SAMPLES   (UAC_XFER_BYTES / 2)

// Declared USB capture rate.  Measured on the device: one 120-byte IMA-ADPCM
// frame (240 samples) every ~15.4 ms => ~15.6 k samples/s, i.e. 16 kHz - the
// remote's native rate (ATVV CAPS reports frame_size=120 for 16 kHz audio).
// The controller only completes one isochronous IN transfer per two 1 ms
// frames, so throughput is 500 transfers/s * UAC_PKT_BYTES.  With 32-byte
// packets that is 500*16 = 8000 samples/s, exactly half of the source rate;
// macOS then played everything at double speed.  64-byte packets carry 32
// samples each => 500*32 = 16000 samples/s, a 1:1 match with no resampling.
#ifndef UAC_SAMPLE_RATE
#define UAC_SAMPLE_RATE    16000
#endif
#define UAC_RATE_B0        ((uint8_t)(UAC_SAMPLE_RATE & 0xFF))
#define UAC_RATE_B1        ((uint8_t)((UAC_SAMPLE_RATE >> 8) & 0xFF))
#define UAC_RATE_B2        ((uint8_t)((UAC_SAMPLE_RATE >> 16) & 0xFF))
// The 1 kHz test tone uses a 16-entry table describing one cycle at 16 kHz, so
// at a lower declared rate consecutive samples have to skip entries.
#define UAC_TONE_DECIM     (16000 / UAC_SAMPLE_RATE)
// The buffer MUST be 4-byte aligned: the DWC2 controller DMA-fetches the packet
// payload and silently truncates transfers whose buffer is not word aligned.
static DRAM_ATTR __attribute__((aligned(4))) int16_t s_tx_buf[UAC_XFER_SAMPLES];

// We cannot use xfer_cb because queuing inside xfer_cb misses alternating frames (500Hz).
// The solution: A dedicated 500Hz FreeRTOS task (every 2ms). It reads 32 samples
// (64 bytes) and sends them. Because 2ms > 1ms, the USB hardware is guaranteed to
// be free. The average rate is exactly 16000 samples/sec, which Windows UAC perfectly
// absorbs despite the 1ms endpoint polling rate.
// ---------------------------------------------------------------------------
static volatile uint32_t s_xfer_cb_count = 0;
static volatile bool     s_uac_ep_opened = false;
static volatile bool     s_watchdog_rearm_pending = false;

// TX diagnostics: these numbers tell us whether the isochronous endpoint is
// really moving bytes, as opposed to merely being "armed".
static volatile uint32_t s_tx_ok   = 0;   // completions that carried a payload
static volatile uint32_t s_tx_zero = 0;   // completions with 0 bytes transferred
static volatile uint32_t s_tx_err  = 0;   // completions with a non-success result
static volatile uint32_t s_tx_fail = 0;   // usbd_edpt_xfer() rejects
// Gap between two isochronous completions, binned in microseconds buckets.  The
// host asks for exactly one packet per frame, so a healthy stream lands in bin 0
// (about 1000 us apart) about a thousand times per second.
static volatile uint32_t s_gap_bins[4] = {0, 0, 0, 0};
static volatile int      s_tx_last_result = -1;

// SET_INTERFACE / queue diagnostics.  macOS probes the streaming interface at
// ~83 alt=1 / alt=0 pairs per second, so logging every single event drowns the
// log ring.  These counters are summarised once per second instead.
static volatile uint32_t s_dbg_alt1     = 0; // alt=1 requests seen
static volatile uint32_t s_dbg_alt0     = 0; // alt=0 requests seen
static volatile uint32_t s_dbg_q_ok     = 0; // isochronous IN transfer queued
static volatile uint32_t s_dbg_q_busy   = 0; // skipped: endpoint still busy
static uint32_t          s_dbg_verbose  = 0; // number of events logged verbosely
static uint32_t          s_dbg_last_ms  = 0; // last summary timestamp

// Tiny event trace: it answers the one question the counters cannot, namely
// "when exactly does the isochronous transfer complete relative to the host's
// alt=1 / alt=0 dance?"  Dumped on the first few alt=0 transitions.
static char     s_trace[40][8];
static uint8_t  s_trace_n = 0;
static uint32_t s_trace_dumps = 0;

static void uac_trace(char tag, uint32_t val) {
    if (s_trace_n >= 40) return;
    snprintf(s_trace[s_trace_n], sizeof(s_trace[0]), "%c%lu@%lu", tag,
             (unsigned long)val, (unsigned long)(uint32_t)millis());
    s_trace_n++;
}

static void uac_trace_dump(const char* why) {
    if (s_trace_dumps >= 3 || s_trace_n == 0) { s_trace_n = 0; return; }
    s_trace_dumps++;
    for (uint8_t i = 0; i < s_trace_n; i += 4) {
        app_log("UAC", "trace %s %s %s %s", s_trace[i],
                (i + 1 < s_trace_n) ? s_trace[i + 1] : "",
                (i + 2 < s_trace_n) ? s_trace[i + 2] : "",
                (i + 3 < s_trace_n) ? s_trace[i + 3] : "");
    }
    app_log("UAC", "trace end (%s)", why);
    s_trace_n = 0;
}

// Built-in 1 kHz test tone: verifies the whole UAC path (device -> host)
// without touching the remote control at all. 16 samples per cycle @ 16 kHz.
static volatile bool  s_test_tone = false;
static uint8_t        s_tone_idx  = 0;
static const int16_t  s_tone_lut[16] = {
    0, 4592, 8485, 11087, 12000, 11087, 8485, 4592,
    0, -4592, -8485, -11087, -12000, -11087, -8485, -4592
};

// ---------------------------------------------------------------------------
// Isochronous frame parity - why every packet carries two frames of audio
// ---------------------------------------------------------------------------
// A DWC2 isochronous IN endpoint only transmits in a frame whose parity matches
// DIEPCTL.SODDFRM (odd) / SEVNFRM (even).  TinyUSB derives that parity from
// DSTS.SOFFN when the transfer is queued, i.e. from the frame that has *just*
// carried the previous packet, so the new packet waits for the next frame of
// the same parity, one frame goes empty and the host receives 500 of the 1000
// packets per second it polls for (the completion-gap histogram below shows
// 100 % in the 1.5-2.5 ms bucket).
// Two ways to force one packet per frame were measured on hardware and both
// wedge the endpoint after 2-3 completions, so neither is used any more:
//  * writing SODDFRM/SEVNFRM right after usbd_edpt_xfer() (both bits have to be
//    cleared first - SODDFRM together with SEVNFRM is an invalid combination);
//  * arming the endpoint by hand (DIEPDMA/DIEPTSIZ/DIEPCTL/EPENA): this core
//    runs in slave/FIFO mode (GAHBCFG.DMAEN = 0), so DIEPDMA is ignored.
// The working answer is to put two frames of audio into every packet instead:
// UAC_EP_WMAX 64 - 500 transfers/s * 32 samples = 16000 samples/s, a 1:1 match
// with the 16 kHz stream (measured: frames_decoded * 240 == samples_pushed).
static void uac_rearm_iso_endpoint(uint8_t rhport, bool flip_frame_parity) {
    uint8_t ep_addr = (uint8_t)(s_uac_ep_in | 0x80);
    if (!s_uac_ep_opened) {
        tusb_desc_endpoint_t ep = {0};
        ep.bLength          = sizeof(tusb_desc_endpoint_t);
        ep.bDescriptorType  = TUSB_DESC_ENDPOINT;
        ep.bEndpointAddress = ep_addr;
        ep.bmAttributes.xfer = TUSB_XFER_ISOCHRONOUS;
        ep.bmAttributes.sync = 1;
        ep.wMaxPacketSize   = UAC_EP_WMAX;
        ep.bInterval        = UAC_EP_INTERVAL;
        s_uac_ep_opened = usbd_edpt_open(rhport, &ep);
        if (!s_uac_ep_opened) {
            // The endpoint is normally already opened by uac_driver_open() when the
            // host selects the configuration; a second open() then fails even though
            // the endpoint is perfectly usable. Only bail out when it really is not.
            if (usbd_edpt_ready(rhport, ep_addr)) {
                s_uac_ep_opened = true;
                app_log("UAC", "EP 0x%02X already open, reusing it", ep_addr);
            } else {
                app_log("UAC", "Warning: usbd_edpt_open(0x%02X) failed", ep_addr);
                return;
            }
        }
    }

    if (flip_frame_parity && s_uac_ep_in > 0 && s_uac_ep_in < 7U) {
        // Non-blocking parity flip (SEVNFRM bit 28 / SODDFRM bit 29) if ISO IN missed phase.
        // Never call usbd_edpt_stall() here: dcd_edpt_stall() busy-waits on INEPNAKEFF/EPDISBLD
        // and can deadlock the usbd task & freeze Windows audio URBs across PC reboot.
        uint32_t ctl = USB0.in_ep_reg[s_uac_ep_in].diepctl;
        uint32_t eonum = (ctl >> 16) & 1U;
        USB0.in_ep_reg[s_uac_ep_in].diepctl = ctl | (eonum ? (1U << 28) : (1U << 29));
    }

    if (!usbd_edpt_busy(rhport, ep_addr)) {
        memset(s_tx_buf, 0, UAC_XFER_BYTES);
        if (!USB_EDPT_XFER(rhport, ep_addr, s_tx_buf, UAC_XFER_BYTES)) {
            app_log("UAC", "Warning: initial usbd_edpt_xfer(0x%02X) failed", ep_addr);
        } else {
            s_dbg_q_ok++;
            uac_trace('Q', UAC_XFER_BYTES);
        }
    } else {
        // The host paused polling while a transfer was still queued; DWC2 offers
        // no usbd_edpt_abort() in this TinyUSB version, so the stale transfer is
        // simply allowed to complete on the next frame.
        s_dbg_q_busy++;
        uac_trace('S', 0);
    }
}

static void uac_watchdog_defer_cb(void* param) {
    (void)param;
    s_watchdog_rearm_pending = false;
    if (s_uac_streaming && tud_mounted() && !tud_suspended() && ((USB0.dsts & 1) == 0)) {
        uac_rearm_iso_endpoint(0, true);
    }
}

static void uac_watchdog_task(void* arg) {
    uint32_t last_count = 0;
    uint32_t stuck_ticks = 0;
    while(1) {
        vTaskDelay(pdMS_TO_TICKS(100));
        
        // ONLY monitor if USB is fully mounted, active, NOT suspended by host, and streaming
        if (tud_mounted() && !tud_suspended() && ((USB0.dsts & 1) == 0) && s_uac_streaming) {
            if (s_xfer_cb_count == last_count) {
                stuck_ticks += 100;
                if (stuck_ticks >= 3000 && !s_watchdog_rearm_pending) { // Relaxed to 3.0 seconds
                    app_log("UAC", "Watchdog: Isochronous IN idle/stalled for 3s. Rearming endpoint on usbd task...");
                    s_watchdog_rearm_pending = true;
                    usbd_defer_func(uac_watchdog_defer_cb, NULL, false);
                    last_count = s_xfer_cb_count;
                    stuck_ticks = 0;
                }
            } else {
                last_count = s_xfer_cb_count;
                stuck_ticks = 0;
            }
        } else {
            stuck_ticks = 0;
            last_count = s_xfer_cb_count;
        }
    }
}

// ---------------------------------------------------------------------------
// Descriptor
// ---------------------------------------------------------------------------
static uint16_t uac_load_descriptor(uint8_t *dst, uint8_t *itf) {
    if (!dst || !itf) return 0;

    s_uac_itf_ac = *itf;
    s_uac_itf_as = *itf + 1;
    *itf += 2;

    s_uac_str_idx = tinyusb_add_string_descriptor("RemoteMapper Wireless Microphone");

    uint8_t desc[UAC_DESC_TOTAL_LEN] = {
        // 1. IAD — 8 bytes
        0x08, 0x0B, s_uac_itf_ac, 0x02, 0x01, 0x00, 0x00, s_uac_str_idx,
        // 2. Standard AC Interface — 9 bytes
        0x09, 0x04, s_uac_itf_ac, 0x00, 0x00, 0x01, 0x01, 0x00, s_uac_str_idx,
        // 3. CS AC Header — 9 bytes
        0x09, 0x24, 0x01, 0x00, 0x01, 0x27, 0x00, 0x01, s_uac_itf_as,
        // 4. Input Terminal (Microphone) — 12 bytes
        0x0C, 0x24, 0x02, 0x01, 0x01, 0x02, 0x00, 0x01, 0x01, 0x00, 0x00, 0x00,
        // 5. Feature Unit (Mute + Volume) — 9 bytes
        0x09, 0x24, 0x06, 0x02, 0x01, 0x01, 0x01, 0x02, 0x00,
        // 6. Output Terminal (USB Streaming) — 9 bytes
        0x09, 0x24, 0x03, 0x03, 0x01, 0x01, 0x00, 0x02, 0x00,
        // 7. Standard AS Interface Alt 0 (Zero BW) — 9 bytes
        0x09, 0x04, s_uac_itf_as, 0x00, 0x00, 0x01, 0x02, 0x00, 0x00,
        // 8. Standard AS Interface Alt 1 (Active 16kHz) — 9 bytes
        0x09, 0x04, s_uac_itf_as, 0x01, 0x01, 0x01, 0x02, 0x00, 0x00,
        // 9. CS AS General — 7 bytes
        0x07, 0x24, 0x01, 0x03, 0x01, 0x01, 0x00,
        // 10. Format Type I (UAC_SAMPLE_RATE, 16-bit, Mono) — 11 bytes
        0x0B, 0x24, 0x02, 0x01, 0x01, 0x02, 0x10, 0x01,
        UAC_RATE_B0, UAC_RATE_B1, UAC_RATE_B2,
        // 11. Isochronous Endpoint — 9 bytes (wMaxPacketSize=64, bInterval=1)
        // 64 bytes = 32 samples of 16 kHz mono, i.e. two 1 ms frames of audio in
        // every packet, because the controller only manages one transfer per two
        // frames (see the parity note above).  bInterval=2 with 32 bytes made
        // macOS AudUSBAudio give up after ~12 ms of streaming, so the geometry
        // (bInterval=1 + one packet size the host is happy with) has to stay.
        // bmAttributes 0x01 = isochronous, adaptive.  It used to be 0x05
        // (asynchronous) which a UAC 1.0 source may only use together with a
        // feedback endpoint; macOS AudUSBAudio refuses to start such a stream
        // outright (AudioOutputUnitStart -> OSStatus 35) while Windows/Linux
        // tolerate it.  Adaptive needs no feedback endpoint.
        0x09, 0x05, (uint8_t)(s_uac_ep_in | 0x80), 0x01,
        (uint8_t)(UAC_EP_WMAX & 0xFF), (uint8_t)((UAC_EP_WMAX >> 8) & 0xFF),
        UAC_EP_INTERVAL, 0x00, 0x00,
        // 12. CS Endpoint General — 7 bytes
        0x07, 0x25, 0x01, 0x00, 0x00, 0x00, 0x00
    };

    memcpy(dst, desc, sizeof(desc));
    return sizeof(desc);
}

// ---------------------------------------------------------------------------
// TinyUSB Custom Class Driver
// ---------------------------------------------------------------------------
static void uac_driver_init(void) {}

static void uac_driver_reset(uint8_t rhport) {
    (void)rhport;
    s_uac_streaming = false;
    s_uac_alt = 0;
    s_xfer_cb_count = 0;
    s_uac_ep_opened = false;
    s_watchdog_rearm_pending = false;
    app_log("UAC", "USB Bus Reset detected -> UAC state reset");
}

static uint16_t uac_driver_open(uint8_t rhport, tusb_desc_interface_t const *desc_intf, uint16_t max_len) {
    if (desc_intf->bInterfaceClass != TUSB_CLASS_AUDIO) return 0;
    uint8_t const *p = (uint8_t const *)desc_intf;
    uint16_t len = 0;
    while (len < max_len) {
        if (p[1] == TUSB_DESC_INTERFACE) {
            if (((tusb_desc_interface_t const*)p)->bInterfaceClass != TUSB_CLASS_AUDIO) break;
        } else if (p[1] == TUSB_DESC_ENDPOINT) {
            if (usbd_edpt_open(rhport, (tusb_desc_endpoint_t const *)p)) {
                s_uac_ep_opened = true;
            } else {
                app_log("UAC", "Warning: uac_driver_open usbd_edpt_open failed");
            }
        }
        len += p[0]; p += p[0];
    }
    return len;
}

static bool uac_driver_control_xfer_cb(uint8_t rhport, uint8_t stage,
                                         tusb_control_request_t const *req) {
    if (stage == CONTROL_STAGE_ACK) {
        if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_CLASS && req->bRequest == 0x01) {
            uint8_t target_itf = (uint8_t)req->wIndex;
            if (target_itf == s_uac_itf_ac || target_itf == s_uac_itf_as || target_itf == 0x02) {
                uint8_t cs = (uint8_t)(req->wValue >> 8);
                if (cs == 0x01) {
                    app_log("UAC", "Host SET_CUR Mute = %u", s_mic_mute);
                } else if (cs == 0x02) {
                    app_log("UAC", "Host SET_CUR Volume = %d", (int)s_mic_volume);
                }
            }
        }
        return true;
    }
    if (stage != CONTROL_STAGE_SETUP) return true;

    // 1. Standard USB Requests
    if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD) {
        if (req->bRequest == TUSB_REQ_SET_INTERFACE) {
            uint8_t itf = (uint8_t)req->wIndex;
            if (itf != s_uac_itf_as && itf != s_uac_itf_ac) {
                return false; // Crucial: Let other class drivers (HID, CDC) handle their own interfaces!
            }
            uint8_t alt = (uint8_t)req->wValue;
            s_uac_alt       = alt;
            s_uac_streaming = (alt == 1);
            if (alt == 1) s_dbg_alt1++; else s_dbg_alt0++;
            uac_trace(alt == 1 ? 'A' : 'a', 0);
            // macOS retries the streaming interface dozens of times per second;
            // log the first few transitions verbosely, then one summary line per
            // second so the ring buffer still keeps the TX / warning records.
            uint32_t now_ms = (uint32_t)millis();
            if (s_dbg_verbose < 4) {
                s_dbg_verbose++;
                s_dbg_last_ms = now_ms;
                app_log("UAC", "SET_INTERFACE itf=%u alt=%u (streaming=%d, mute=%u)",
                        itf, alt, s_uac_streaming ? 1 : 0, s_mic_mute);
            } else if ((uint32_t)(now_ms - s_dbg_last_ms) >= 1000) {
                s_dbg_last_ms = now_ms;
                app_log("UAC", "alt1=%lu alt0=%lu queued=%lu busy=%lu tx_ok=%lu cb=%lu err=%lu",
                        (unsigned long)s_dbg_alt1, (unsigned long)s_dbg_alt0,
                        (unsigned long)s_dbg_q_ok, (unsigned long)s_dbg_q_busy,
                        (unsigned long)s_tx_ok, (unsigned long)s_xfer_cb_count,
                        (unsigned long)s_tx_err);
            }
            
            if (alt == 1) {
                uac_rearm_iso_endpoint(rhport, false);
            } else {
                // alt=0 only means "the host stopped polling"; the endpoint itself
                // must stay open. Closing it here was the bug behind the endless
                // macOS alt=1 / alt=0 probe loop: DWC2 refuses to re-open an
                // isochronous IN endpoint that was closed, so every following alt=1
                // logged "usbd_edpt_open(0x83) failed" and the host never received a
                // single packet. xfer_cb() already stops re-arming while
                // streaming == 0, so keeping the endpoint open lets the next alt=1
                // resume instantly.
                uint8_t ep_addr = (uint8_t)(s_uac_ep_in | 0x80);
                if (!s_uac_ep_opened) {
                    app_log("UAC", "alt=0 but EP 0x%02X is not open", ep_addr);
                }
                uac_trace_dump("alt0");
            }
            return tud_control_status(rhport, req);
        } else if (req->bRequest == TUSB_REQ_GET_INTERFACE) {
            uint8_t itf = (uint8_t)req->wIndex;
            if (itf != s_uac_itf_as && itf != s_uac_itf_ac) {
                return false; // Crucial: Let other class drivers handle their own interfaces!
            }
            return tud_control_xfer(rhport, req, &s_uac_alt, 1);
        }
        return false;
    }

    // 2. Class-Specific USB Requests
    if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_CLASS) {
        uint8_t idx = (uint8_t)req->wIndex;
        uint8_t r   = req->bRequest;
        uint8_t cs  = (uint8_t)(req->wValue >> 8);
        bool    idx_is_ep = (idx & 0x80U) != 0;   // endpoint targeted (0x83)
        // Audio function: the AC interface, the AS interface(s) and our IN
        // endpoint.  Everything else belongs to HID / CDC and must fall through.
        if (!idx_is_ep && idx != s_uac_itf_ac && idx != s_uac_itf_as && idx != 0x02) {
            return false;
        }
        // Every one of these requests used to be answered blindly with the mute
        // byte, which is only correct for "GET_CUR MUTE on the Feature Unit".
        // A GET_CUR SAMPLING_FREQ answered with one byte instead of three makes
        // macOS AudUSBAudio conclude the stream format is unusable and request a
        // configuration change right after starting IO.  Log them once so the
        // host's real request pattern stays visible.
        static uint32_t s_ctl_logged = 0;
        if (s_ctl_logged < 20) {
            s_ctl_logged++;
            app_log("UAC", "ctl r=0x%02X cs=0x%02X idx=0x%02X len=%u dir_in=%d",
                    r, cs, idx, (unsigned)req->wLength,
                    req->bmRequestType_bit.direction == TUSB_DIR_IN ? 1 : 0);
        }

        // Sampling frequency control (AS interface or the streaming endpoint):
        // 3-byte little endian value, we only ever offer 16000 Hz.
        static uint8_t s_rate[3] = { UAC_RATE_B0, UAC_RATE_B1, UAC_RATE_B2 };
        if ((idx_is_ep || idx == s_uac_itf_as) && cs == 0x01 && (r == 0x81 || r == 0x01)) {
            if (r == 0x81) return tud_control_xfer(rhport, req, s_rate, 3);
            return tud_control_xfer(rhport, req, s_rate, 3); // accept / ignore new rate
        }
        // GET_MIN / GET_MAX / GET_RES for the same control.
        if ((idx_is_ep || idx == s_uac_itf_as) && (r == 0x82 || r == 0x83 || r == 0x84)) {
            static uint8_t s_rate_only[3] = { UAC_RATE_B0, UAC_RATE_B1, UAC_RATE_B2 };
            return tud_control_xfer(rhport, req, s_rate_only, 3);
        }
        // GET_MEM: one zero byte, used by the host to pad a request.
        if (r == 0x85) {
            static uint8_t s_mem0 = 0;
            return tud_control_xfer(rhport, req, &s_mem0, 1);
        }

        // Feature Unit (mute / volume) requests are addressed to the AC interface.
        if (!idx_is_ep && idx == s_uac_itf_ac) {
            if (r == 0x81) {   // GET_CUR
                if (cs == 0x01) return tud_control_xfer(rhport, req, &s_mic_mute,   1);
                if (cs == 0x02) return tud_control_xfer(rhport, req, &s_mic_volume, 2);
            }
            if (r == 0x01) {   // SET_CUR
                if (cs == 0x01) return tud_control_xfer(rhport, req, &s_mic_mute,   1);
                if (cs == 0x02) return tud_control_xfer(rhport, req, &s_mic_volume, 2);
            }
            static int16_t vol_min = -32768, vol_max = 0, vol_res = 256;
            if (r == 0x82) return tud_control_xfer(rhport, req, &vol_min, 2);
            if (r == 0x83) return tud_control_xfer(rhport, req, &vol_max, 2);
            if (r == 0x84) return tud_control_xfer(rhport, req, &vol_res, 2);
        }
        return false;
    }
    return false;
}

static bool uac_driver_xfer_cb(uint8_t rhport, uint8_t ep_addr,
                                 xfer_result_t result, uint32_t xferred_bytes) {
    if (ep_addr == (uint8_t)(s_uac_ep_in | 0x80)) {
        s_tx_last_result = (int)result;
        if (result != XFER_RESULT_SUCCESS) s_tx_err++;
        if (xferred_bytes == 0) s_tx_zero++; else s_tx_ok++;
        uac_trace('C', xferred_bytes);
        {
            static uint32_t s_last_us = 0;
            uint32_t now_us = (uint32_t)micros();
            if (s_last_us) {
                uint32_t d = now_us - s_last_us;
                if (d < 1500)      s_gap_bins[0]++;
                else if (d < 2500) s_gap_bins[1]++;
                else if (d < 4000) s_gap_bins[2]++;
                else               s_gap_bins[3]++;
            }
            s_last_us = now_us;
        }

        // Log the very first completions: "result=0 bytes=64" means the endpoint
        // works and the host is draining it; "bytes=0" or a non-zero result means
        // the host set alt=1 but never actually polls us.
        static uint32_t s_tx_logged = 0;
        if (s_tx_logged < 3) {
            s_tx_logged++;
            app_log("UAC", "TX #%lu: result=%d bytes=%lu streaming=%d",
                    (unsigned long)s_tx_logged, (int)result, (unsigned long)xferred_bytes,
                    s_uac_streaming ? 1 : 0);
        }

        if (s_uac_streaming) {
            memset(s_tx_buf, 0, UAC_XFER_BYTES);
            if (s_test_tone) {
                for (int i = 0; i < UAC_XFER_SAMPLES; i++) {
                    s_tx_buf[i] = s_tone_lut[((uint32_t)s_tone_idx * UAC_TONE_DECIM) & 0x0F];
                    s_tone_idx++;
                }
            } else if (!s_mic_mute) {
                audio_pipeline_read_for_usb(&g_audio_pipeline, s_tx_buf, UAC_XFER_SAMPLES);
            }
            // Tap AFTER the pipeline (EQ + AGC, and the silence/fade path above)
            // so /api/audio/recording.wav replays exactly what the host receives.
            audio_recorder_push(s_tx_buf, UAC_XFER_SAMPLES);
            // Queue the next packet.  See the parity note above for why the
            // packet itself has to carry two frames' worth of samples instead
            // of trying to hit every frame.
            if (!USB_EDPT_XFER(rhport, ep_addr, s_tx_buf, UAC_XFER_BYTES)) {
                s_tx_fail++;
                uac_trace('F', 0);
                static uint32_t s_last_fail_log_ms = 0;
                uint32_t now = millis();
                if (now - s_last_fail_log_ms > 2000) {
                    s_last_fail_log_ms = now;
                    app_log("UAC", "Warning: usbd_edpt_xfer(0x%02X) rejected in xfer_cb (busy=%d)", ep_addr, usbd_edpt_busy(rhport, ep_addr) ? 1 : 0);
                }
            } else {
                uac_trace('R', UAC_XFER_BYTES);
            }

            s_xfer_cb_count++;
            if (s_xfer_cb_count % 1000 == 0) {
                app_log("UAC", "USB TX alive: ok=%lu zero=%lu err=%lu fail=%lu, ringbuf avail: %d, mute: %u",
                        (unsigned long)s_tx_ok, (unsigned long)s_tx_zero, (unsigned long)s_tx_err,
                        (unsigned long)s_tx_fail, audio_ring_buffer_available_read(&g_audio_pipeline.ring_buf), s_mic_mute);
            }
        }
        return true;
    }
    return true;
}

static usbd_class_driver_t const s_uac_driver = {
#if CFG_TUSB_DEBUG >= CFG_TUD_LOG_LEVEL
    .name             = "UAC_MIC",
#endif
    .init             = uac_driver_init,
    .reset            = uac_driver_reset,
    .open             = uac_driver_open,
    .control_xfer_cb  = uac_driver_control_xfer_cb,
    .xfer_cb          = uac_driver_xfer_cb,
    .sof              = NULL
};

usbd_class_driver_t const* usbd_app_driver_get_cb(uint8_t* driver_count) {
    *driver_count = 1;
    return &s_uac_driver;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------
extern "C" {

bool uac_microphone_init(void) {
    if (s_uac_initialized) return true;
    audio_pipeline_init(&g_audio_pipeline);
    
    if (s_uac_ep_in == 0) {
        s_uac_ep_in = tinyusb_get_free_in_endpoint();
    }
    
    // Spawn recovery watchdog
    xTaskCreatePinnedToCore(uac_watchdog_task, "uac_wdg", 4096, NULL, 5, NULL, 1);

    esp_err_t err = tinyusb_enable_interface(USB_INTERFACE_CUSTOM, UAC_DESC_TOTAL_LEN, uac_load_descriptor);
    if (err != ESP_OK) {
        app_log("UAC", "Failed to enable UAC interface: %d", err);
        return false;
    }
    s_uac_initialized = true;
    app_log("UAC", "UAC 1.0 Microphone ready (EP %d IN, Interrupt + Watchdog)", s_uac_ep_in);
    return true;
}

void uac_microphone_task(void) {
    // Nothing — entirely driven by USB hardware xfer_cb
}

bool uac_microphone_is_streaming(void) {
    return s_uac_streaming;
}

uint8_t uac_microphone_get_ep_in(void) {
    return s_uac_ep_in;
}

void uac_microphone_set_test_tone(bool on) {
    s_test_tone = on;
    s_tone_idx  = 0;
    if (on && !s_uac_streaming) {
        app_log("UAC", "Test tone ON, but the host has not opened the stream yet (alt=0)");
    }
    app_log("UAC", "Test tone %s (1 kHz @ 16 kHz mono)", on ? "ON" : "OFF");
}

bool uac_microphone_test_tone_active(void) {
    return s_test_tone;
}

uint32_t uac_microphone_get_tx_ok(void)   { return s_tx_ok; }
uint32_t uac_microphone_get_tx_zero(void) { return s_tx_zero; }
uint32_t uac_microphone_get_tx_err(void)  { return s_tx_err; }
uint32_t uac_microphone_get_tx_fail(void) { return s_tx_fail; }
uint32_t uac_microphone_get_gap_bin(int index) {
    if (index < 0 || index > 3) return 0;
    return s_gap_bins[index];
}
uint8_t  uac_microphone_get_alt(void)     { return s_uac_alt; }

} // extern "C"
