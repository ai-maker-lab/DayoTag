#ifndef MICBAND_EPD_STATUS_PATCH_H
#define MICBAND_EPD_STATUS_PATCH_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Native panel coordinates after the existing 180-degree software rotation.
 * The 17x24 logical W at (199,24) occupies native x=24..40, y=192..215.
 * x=41 is retained solely to align the 4bpp region to complete bytes.
 * These are software packing bounds, not a claim about controller alignment. */
#define MB_EPD_STATUS_X 24u
#define MB_EPD_STATUS_Y 192u
#define MB_EPD_STATUS_WIDTH 18u
#define MB_EPD_STATUS_HEIGHT 24u
#define MB_EPD_STATUS_BYTES 216u

typedef struct {
  uint8_t base[MB_EPD_STATUS_BYTES];
  uint8_t presented[MB_EPD_STATUS_BYTES];
  uint32_t generation;
  bool known;
  bool visible;
} MicbandEpdStatusState;

typedef struct {
  uint8_t old_pixels[MB_EPD_STATUS_BYTES];
  uint8_t new_pixels[MB_EPD_STATUS_BYTES];
  uint32_t generation;
  bool visible;
} MicbandEpdStatusPatch;

typedef enum {
  MB_EPD_STATUS_READY = 0,
  MB_EPD_STATUS_UNCHANGED,
  MB_EPD_STATUS_UNKNOWN,
  MB_EPD_STATUS_INVALID
} MicbandEpdStatusPrepareResult;

/* Zero-initialize state before first use. All frame pointers refer to a full
 * 240x240, 4bpp (28800-byte) native frame; even x is the high nibble.
 * Calls require caller serialization, and frame/state/patch must not alias.
 * This module only prepares pixel data. It neither sends commands nor proves
 * that this panel supports physical partial refresh. */

/* Seed only from a clean, W-free native frame that was successfully presented.
 * Every successful seed invalidates outstanding patches. Invalid ROI color
 * codes are rejected without modifying state; 4/7 are never treated as KEEP. */
bool micband_epd_status_seed_clean(MicbandEpdStatusState *state,
                                  const uint8_t *frame);

/* Does not change state. READY and UNCHANGED both return a complete patch.
 * UNCHANGED can still change visible semantics (e.g. yellow W on yellow base);
 * commit it without a physical refresh. UNKNOWN/INVALID clear the output. */
MicbandEpdStatusPrepareResult micband_epd_status_prepare(
    const MicbandEpdStatusState *state, bool visible,
    MicbandEpdStatusPatch *patch);

/* Commit READY only after physical success. UNCHANGED needs no hardware work.
 * Reject stale, invalidated, or modified patches; accepted commits advance the
 * generation (skipping zero), including commits of unchanged pixel data. */
bool micband_epd_status_commit(MicbandEpdStatusState *state,
                              const MicbandEpdStatusPatch *patch);

/* Call when the physical contents become unknown, not on unsupported/no-op
 * attempts that sent no commands. Outstanding patches become invalid. */
void micband_epd_status_invalidate(MicbandEpdStatusState *state);

/* Copy a previously prepared patch's new pixels into the software full frame.
 * Only the packed ROI bytes are written. No state commit or hardware action. */
void micband_epd_status_apply_to_frame(uint8_t *frame,
                                     const MicbandEpdStatusPatch *patch);

#ifdef __cplusplus
}
#endif

#endif
