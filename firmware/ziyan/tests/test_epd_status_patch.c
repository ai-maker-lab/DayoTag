#include "../src/micband_epd_status_patch.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

#define FRAME_WIDTH 240u
#define FRAME_HEIGHT 240u
#define FRAME_BYTES (FRAME_WIDTH * FRAME_HEIGHT / 2u)

static const uint8_t colors[] = {0u, 1u, 2u, 3u, 5u, 6u};
static uint8_t clean_frame[FRAME_BYTES];
static uint8_t output_frame[FRAME_BYTES];

static uint8_t pixel_at(const uint8_t *frame, unsigned x, unsigned y) {
  const uint8_t byte = frame[y * FRAME_WIDTH / 2u + x / 2u];
  return (x & 1u) ? byte & 0x0fu : byte >> 4;
}

static bool expected_ink(unsigned native_x, unsigned native_y) {
  /* Independent inverse mapping, not the implementation's scaled-block loops. */
  const unsigned x = FRAME_WIDTH - 1u - native_x;
  const unsigned y = FRAME_HEIGHT - 1u - native_y;
  if (x < 199u || x >= 216u || y < 24u || y >= 48u) return false;
  const unsigned column = ((x - 199u + 1u) * 5u - 1u) / 17u;
  const unsigned row = ((y - 24u + 1u) * 7u - 1u) / 24u;
  const uint8_t bits = row < 3u ? 0x11u : row < 6u ? 0x15u : 0x0au;
  return (bits & (1u << (4u - column))) != 0u;
}

static void assert_outside_roi_unchanged(void) {
  for (unsigned y = 0; y < FRAME_HEIGHT; ++y) {
    for (unsigned x = 0; x < FRAME_WIDTH; x += 2u) {
      if (y >= MB_EPD_STATUS_Y && y < MB_EPD_STATUS_Y + MB_EPD_STATUS_HEIGHT &&
          x >= MB_EPD_STATUS_X && x < MB_EPD_STATUS_X + MB_EPD_STATUS_WIDTH) {
        continue;
      }
      const unsigned offset = y * FRAME_WIDTH / 2u + x / 2u;
      assert(output_frame[offset] == clean_frame[offset]);
    }
  }
}

static void assert_show_pixels(void) {
  for (unsigned y = 0; y < FRAME_HEIGHT; ++y) {
    for (unsigned x = 0; x < FRAME_WIDTH; ++x) {
      const uint8_t expected = expected_ink(x, y) ? 2u : pixel_at(clean_frame, x, y);
      assert(pixel_at(output_frame, x, y) == expected);
    }
  }
  /* The extra x=41 low nibble shares a byte with W's x=40 high nibble. */
  for (unsigned y = 192u; y < 216u; ++y) {
    assert(pixel_at(output_frame, 41u, y) == pixel_at(clean_frame, 41u, y));
  }
  assert_outside_roi_unchanged();
}

static void round_trip(bool all_yellow) {
  MicbandEpdStatusState state = {0};
  MicbandEpdStatusPatch show, clear, repeated;
  assert(micband_epd_status_seed_clean(&state, clean_frame));
  assert(state.known && !state.visible && state.generation != 0u);
  MicbandEpdStatusState before;
  memcpy(&before, &state, sizeof(before));
  assert(micband_epd_status_prepare(&state, true, &show) ==
         (all_yellow ? MB_EPD_STATUS_UNCHANGED : MB_EPD_STATUS_READY));
  assert(memcmp(&state, &before, sizeof(state)) == 0); /* Prepare is read-only. */
  memcpy(output_frame, clean_frame, sizeof(output_frame));
  micband_epd_status_apply_to_frame(output_frame, &show);
  assert_show_pixels();
  assert(micband_epd_status_commit(&state, &show));
  assert(state.visible);
  assert(!micband_epd_status_commit(&state, &show)); /* Single-use generation. */
  assert(micband_epd_status_prepare(&state, true, &repeated) == MB_EPD_STATUS_UNCHANGED);
  assert(micband_epd_status_commit(&state, &repeated));
  assert(micband_epd_status_prepare(&state, false, &clear) ==
         (all_yellow ? MB_EPD_STATUS_UNCHANGED : MB_EPD_STATUS_READY));
  micband_epd_status_apply_to_frame(output_frame, &clear);
  assert(memcmp(output_frame, clean_frame, sizeof(output_frame)) == 0);
  assert(micband_epd_status_commit(&state, &clear));
  assert(!state.visible);
  assert(micband_epd_status_prepare(&state, false, &repeated) == MB_EPD_STATUS_UNCHANGED);
  assert(micband_epd_status_commit(&state, &repeated));
}

static void test_solid_and_patterned_backgrounds(void) {
  for (unsigned c = 0; c < sizeof(colors); ++c) {
    memset(clean_frame, (int)((colors[c] << 4) | colors[c]), sizeof(clean_frame));
    round_trip(colors[c] == 2u);
  }
  for (unsigned y = 0; y < FRAME_HEIGHT; ++y) {
    for (unsigned x = 0; x < FRAME_WIDTH; x += 2u) {
      const uint8_t hi = colors[(x * 3u + y * 5u) % 6u];
      const uint8_t lo = colors[((x + 1u) * 5u + y * 3u + 1u) % 6u];
      clean_frame[y * FRAME_WIDTH / 2u + x / 2u] = (uint8_t)((hi << 4) | lo);
    }
  }
  round_trip(false);
  memset(clean_frame, 0, sizeof(clean_frame));
  round_trip(false);
  /* Explicit rotation orientation: original top corners stay ink; original
   * bottom corners do not. A non-rotated or mirrored W would fail these. */
  MicbandEpdStatusState state = {0};
  MicbandEpdStatusPatch patch;
  assert(micband_epd_status_seed_clean(&state, clean_frame));
  assert(micband_epd_status_prepare(&state, true, &patch) == MB_EPD_STATUS_READY);
  memcpy(output_frame, clean_frame, sizeof(output_frame));
  micband_epd_status_apply_to_frame(output_frame, &patch);
  assert(pixel_at(output_frame, 24u, 215u) == 2u);
  assert(pixel_at(output_frame, 40u, 215u) == 2u);
  assert(pixel_at(output_frame, 24u, 192u) == 0u);
  assert(pixel_at(output_frame, 40u, 192u) == 0u);
}

static void test_failed_stale_and_invalidated_patches(void) {
  memset(clean_frame, 0x11, sizeof(clean_frame));
  MicbandEpdStatusState state = {0};
  MicbandEpdStatusPatch old, retry, newer, altered;
  assert(micband_epd_status_prepare(&state, true, &old) == MB_EPD_STATUS_UNKNOWN);
  assert(old.generation == 0u);
  assert(micband_epd_status_seed_clean(&state, clean_frame));
  assert(micband_epd_status_prepare(&state, true, &old) == MB_EPD_STATUS_READY);
  MicbandEpdStatusState before;
  memcpy(&before, &state, sizeof(before));
  /* Simulated I/O failure: no commit. Preparing again yields identical pixels
   * and the same generation; the confirmed state remains untouched. */
  assert(micband_epd_status_prepare(&state, true, &retry) == MB_EPD_STATUS_READY);
  assert(memcmp(&state, &before, sizeof(state)) == 0);
  assert(memcmp(&old, &retry, sizeof(old)) == 0);
  altered = old;
  altered.new_pixels[0] ^= 1u;
  assert(!micband_epd_status_commit(&state, &altered));
  altered = old;
  altered.old_pixels[0] ^= 1u;
  assert(!micband_epd_status_commit(&state, &altered));
  assert(memcmp(&state, &before, sizeof(state)) == 0);
  assert(micband_epd_status_commit(&state, &retry));
  assert(!micband_epd_status_commit(&state, &old));
  assert(micband_epd_status_prepare(&state, false, &newer) == MB_EPD_STATUS_READY);
  micband_epd_status_invalidate(&state);
  assert(!state.known);
  assert(!micband_epd_status_commit(&state, &newer));
  assert(micband_epd_status_prepare(&state, false, &retry) == MB_EPD_STATUS_UNKNOWN);
  assert(micband_epd_status_seed_clean(&state, clean_frame));
  assert(micband_epd_status_prepare(&state, true, &old) == MB_EPD_STATUS_READY);
  assert(micband_epd_status_seed_clean(&state, clean_frame));
  assert(!micband_epd_status_commit(&state, &old));
  state.generation = UINT32_MAX;
  assert(micband_epd_status_prepare(&state, true, &old) == MB_EPD_STATUS_READY);
  assert(micband_epd_status_commit(&state, &old));
  assert(state.generation == 1u);
  assert(!micband_epd_status_commit(&state, &old));
}

static void test_invalid_arguments_and_color_codes(void) {
  MicbandEpdStatusState state = {0};
  MicbandEpdStatusPatch patch;
  assert(!micband_epd_status_seed_clean(NULL, clean_frame));
  assert(!micband_epd_status_seed_clean(&state, NULL));
  assert(micband_epd_status_prepare(NULL, true, &patch) == MB_EPD_STATUS_INVALID);
  assert(patch.generation == 0u);
  assert(micband_epd_status_prepare(&state, true, NULL) == MB_EPD_STATUS_INVALID);
  assert(!micband_epd_status_commit(NULL, &patch));
  assert(!micband_epd_status_commit(&state, NULL));
  micband_epd_status_invalidate(NULL);
  micband_epd_status_apply_to_frame(NULL, &patch);
  micband_epd_status_apply_to_frame(output_frame, NULL);
  memset(clean_frame, 0x11, sizeof(clean_frame));
  assert(micband_epd_status_seed_clean(&state, clean_frame));
  MicbandEpdStatusState before;
  memcpy(&before, &state, sizeof(before));
  const unsigned edge = 215u * FRAME_WIDTH / 2u + 40u / 2u;
  clean_frame[edge] = 0x14u;
  assert(!micband_epd_status_seed_clean(&state, clean_frame));
  assert(memcmp(&state, &before, sizeof(state)) == 0);
  clean_frame[edge] = 0x71u;
  assert(!micband_epd_status_seed_clean(&state, clean_frame));
  assert(memcmp(&state, &before, sizeof(state)) == 0);
}

int main(void) {
  test_solid_and_patterned_backgrounds();
  test_failed_stale_and_invalidated_patches();
  test_invalid_arguments_and_color_codes();
  puts("EPD status patch tests passed: software pixels/state only; no physical partial-refresh claim.");
  return 0;
}
