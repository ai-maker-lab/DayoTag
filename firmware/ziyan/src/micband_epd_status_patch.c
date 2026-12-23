#include "micband_epd_status_patch.h"

#include <stddef.h>
#include <string.h>

#define STATUS_FRAME_WIDTH 240u
#define STATUS_FRAME_HEIGHT 240u
#define STATUS_FRAME_STRIDE (STATUS_FRAME_WIDTH / 2u)
#define STATUS_PATCH_STRIDE (MB_EPD_STATUS_WIDTH / 2u)
#define STATUS_LOGICAL_X 199u
#define STATUS_LOGICAL_Y 24u
#define STATUS_GLYPH_WIDTH 17u
#define STATUS_GLYPH_HEIGHT 24u
#define STATUS_YELLOW 0x2u

/* Same W rows and integer block scaling as micband_font_row('W') and
 * micband_display_v2_warning_glyph. No background or outline is painted. */
static const uint8_t status_w_rows[7] = {
    0x11u, 0x11u, 0x11u, 0x15u, 0x15u, 0x15u, 0x0au};

static uint32_t status_next_generation(uint32_t generation) {
  ++generation;
  return generation ? generation : 1u;
}

static bool status_color_valid(uint8_t code) {
  return code == 0u || code == 1u || code == 2u || code == 3u ||
         code == 5u || code == 6u;
}

static size_t status_frame_offset(unsigned row) {
  return (MB_EPD_STATUS_Y + row) * STATUS_FRAME_STRIDE +
         MB_EPD_STATUS_X / 2u;
}

static void status_yellow_pixel(uint8_t *pixels, unsigned native_x,
                                unsigned native_y) {
  const unsigned x = native_x - MB_EPD_STATUS_X;
  const unsigned y = native_y - MB_EPD_STATUS_Y;
  uint8_t *packed = pixels + y * STATUS_PATCH_STRIDE + x / 2u;
  if ((x & 1u) == 0u) {
    *packed = (uint8_t)((*packed & 0x0fu) | (STATUS_YELLOW << 4));
  } else {
    *packed = (uint8_t)((*packed & 0xf0u) | STATUS_YELLOW);
  }
}

static void status_compose(const MicbandEpdStatusState *state, bool visible,
                           uint8_t *pixels) {
  memcpy(pixels, state->base, MB_EPD_STATUS_BYTES);
  if (!visible) return;
  for (unsigned row = 0; row < 7u; ++row) {
    for (unsigned col = 0; col < 5u; ++col) {
      if ((status_w_rows[row] & (1u << (4u - col))) == 0u) continue;
      const unsigned x0 = col * STATUS_GLYPH_WIDTH / 5u;
      const unsigned x1 = (col + 1u) * STATUS_GLYPH_WIDTH / 5u;
      const unsigned y0 = row * STATUS_GLYPH_HEIGHT / 7u;
      const unsigned y1 = (row + 1u) * STATUS_GLYPH_HEIGHT / 7u;
      for (unsigned y = y0; y < y1; ++y) {
        for (unsigned x = x0; x < x1; ++x) {
          status_yellow_pixel(
              pixels, STATUS_FRAME_WIDTH - 1u - (STATUS_LOGICAL_X + x),
              STATUS_FRAME_HEIGHT - 1u - (STATUS_LOGICAL_Y + y));
        }
      }
    }
  }
}

bool micband_epd_status_seed_clean(MicbandEpdStatusState *state,
                                  const uint8_t *frame) {
  if (!state || !frame) return false;
  /* Validate before changing state so malformed input is not a partial seed. */
  for (unsigned y = 0; y < MB_EPD_STATUS_HEIGHT; ++y) {
    const uint8_t *row = frame + status_frame_offset(y);
    for (unsigned x = 0; x < STATUS_PATCH_STRIDE; ++x) {
      if (!status_color_valid(row[x] >> 4) ||
          !status_color_valid(row[x] & 0x0fu)) return false;
    }
  }
  for (unsigned y = 0; y < MB_EPD_STATUS_HEIGHT; ++y) {
    memcpy(state->base + y * STATUS_PATCH_STRIDE,
           frame + status_frame_offset(y), STATUS_PATCH_STRIDE);
  }
  memcpy(state->presented, state->base, MB_EPD_STATUS_BYTES);
  state->known = true;
  state->visible = false;
  state->generation = status_next_generation(state->generation);
  return true;
}

MicbandEpdStatusPrepareResult micband_epd_status_prepare(
    const MicbandEpdStatusState *state, bool visible,
    MicbandEpdStatusPatch *patch) {
  if (!patch) return MB_EPD_STATUS_INVALID;
  memset(patch, 0, sizeof(*patch));
  if (!state) return MB_EPD_STATUS_INVALID;
  if (!state->known || state->generation == 0u) return MB_EPD_STATUS_UNKNOWN;
  memcpy(patch->old_pixels, state->presented, MB_EPD_STATUS_BYTES);
  status_compose(state, visible, patch->new_pixels);
  patch->generation = state->generation;
  patch->visible = visible;
  return memcmp(patch->old_pixels, patch->new_pixels, MB_EPD_STATUS_BYTES) == 0
             ? MB_EPD_STATUS_UNCHANGED : MB_EPD_STATUS_READY;
}

bool micband_epd_status_commit(MicbandEpdStatusState *state,
                              const MicbandEpdStatusPatch *patch) {
  if (!state || !patch || !state->known || patch->generation == 0u ||
      state->generation != patch->generation ||
      memcmp(state->presented, patch->old_pixels, MB_EPD_STATUS_BYTES) != 0) {
    return false;
  }
  uint8_t expected[MB_EPD_STATUS_BYTES];
  status_compose(state, patch->visible, expected);
  if (memcmp(expected, patch->new_pixels, sizeof(expected)) != 0) return false;
  memcpy(state->presented, patch->new_pixels, MB_EPD_STATUS_BYTES);
  state->visible = patch->visible;
  state->generation = status_next_generation(state->generation);
  return true;
}

void micband_epd_status_invalidate(MicbandEpdStatusState *state) {
  if (!state) return;
  state->known = false;
  state->visible = false;
  state->generation = status_next_generation(state->generation);
}

void micband_epd_status_apply_to_frame(uint8_t *frame,
                                     const MicbandEpdStatusPatch *patch) {
  if (!frame || !patch) return;
  for (unsigned y = 0; y < MB_EPD_STATUS_HEIGHT; ++y) {
    memcpy(frame + status_frame_offset(y),
           patch->new_pixels + y * STATUS_PATCH_STRIDE, STATUS_PATCH_STRIDE);
  }
}
