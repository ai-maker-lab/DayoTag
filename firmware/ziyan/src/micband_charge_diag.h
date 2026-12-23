#ifndef MICBAND_CHARGE_DIAG_H
#define MICBAND_CHARGE_DIAG_H

/* The platform header includes generated rtconfig.h before the V1/V2 split. */
#include "micband_sf32_platform.h"

/* Release builds must not record persistent diagnostics by accident. The
 * recorder exists only in an explicitly enabled V1 diagnostic build; V2 stays
 * a compile-time no-op even when the flag is supplied. */
#ifndef MICBAND_ENABLE_CHARGE_DIAG
#define MICBAND_ENABLE_CHARGE_DIAG 0
#endif

#if MICBAND_ENABLE_CHARGE_DIAG == 1 && !defined(MICBAND_HW_V2)
#define MICBAND_CHARGE_DIAG_ENABLED 1
#else
#define MICBAND_CHARGE_DIAG_ENABLED 0
#endif

#ifdef __cplusplus
extern "C" {
#endif

enum MicbandDiagEvent {
  MICBAND_DIAG_BOOT = 1,
  MICBAND_DIAG_KEY_RAW = 10,
  MICBAND_DIAG_KEY_STABLE = 11,
  MICBAND_DIAG_KEY_SINGLE = 12,
  MICBAND_DIAG_KEY_DOUBLE = 13,
  MICBAND_DIAG_KEY_REJECT = 14,
  MICBAND_DIAG_KEY_OVERFLOW = 15,
  MICBAND_DIAG_KEY_LONG = 16,
  MICBAND_DIAG_REPAIR_REQUEST = 20,
  MICBAND_DIAG_REPAIR_STEP = 21,
  MICBAND_DIAG_BLE_STATE = 22,
  MICBAND_DIAG_CHARGE_IRQ = 30,
  MICBAND_DIAG_CHARGE_SAMPLE = 31,
  MICBAND_DIAG_FRAME_BEGIN = 40,
  MICBAND_DIAG_FRAME_BAND = 41,
  MICBAND_DIAG_LCD_SUBMIT = 42,
  MICBAND_DIAG_LCD_DONE = 43,
  MICBAND_DIAG_LCD_WAIT_FAIL = 44,
  MICBAND_DIAG_FRAME_END = 45,
  MICBAND_DIAG_FRAME_REQUEST = 46,
  MICBAND_DIAG_FRAME_CAUSE = 47,
  MICBAND_DIAG_BAND_SLOW = 48,
  MICBAND_DIAG_RENDER_SCHED = 49,
  MICBAND_DIAG_IDEA_REQUEST = 50,
  MICBAND_DIAG_IDEA_CONSUME = 51,
  MICBAND_DIAG_IDEA_STATE = 52,
  MICBAND_DIAG_HEARTBEAT = 60,
  MICBAND_DIAG_STORAGE_SLOW = 70,
  MICBAND_DIAG_BLE_ADV_EVENT = 71
};

#if MICBAND_CHARGE_DIAG_ENABLED
/* ISR-safe. Fixed RAM queue only: no allocation, filesystem, printing or wakeup.
 * a/b/c are numeric diagnostics ONLY; never pass pairing codes/tokens or audio.
 * Sequence numbers count attempted events, including drops, and reset at boot.
 * Call sites document their a/b/c schema beside the corresponding event. */
void micband_diag_event(uint16_t event, uint32_t a, uint32_t b, uint32_t c);

/* Call once from a thread ONLY AFTER /micband is mounted. Events may be queued
 * before this call. */
void micband_diag_start(void);
#else
/* Compile call sites away in production and in every V2 build. Keeping the
 * no-op in the header avoids an otherwise empty runtime function call from
 * high-frequency paths such as the key ISR and display band renderer. */
static inline void micband_diag_event(uint16_t event, uint32_t a,
                                      uint32_t b, uint32_t c) {
  (void)event;
  (void)a;
  (void)b;
  (void)c;
}
static inline void micband_diag_start(void) {}
#endif

#ifdef __cplusplus
}
#endif

#endif
