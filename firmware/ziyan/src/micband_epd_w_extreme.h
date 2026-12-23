#ifndef MICBAND_EPD_W_EXTREME_H
#define MICBAND_EPD_W_EXTREME_H

#include <stdbool.h>
#include <stdint.h>

/* Experimental W mask; verify optical and erase behavior on hardware.
 * Base frame CRC32 a585735a; logical W (201,27), 14x19, uses the centered
 * 5x7 sampler in micband_epd_adaptive_glyphs.h.
 * All 28 points are original WHITE and a subset of the current 53 even-parity
 * W points. Start with even parity AND ((x/2+y/2)&1)==0 (27 points), then retain
 * native (31,197), logical (208,42), to preserve font cell 28. Coverage remains
 * 15/17 font cells, exactly the 53-point subset's coverage (not full strokes).
 * Each row is MSB-first: bit 15 is native x=25; low two bits are unused.
 * Caller must gate exact immutable base CRC, W-only state, and use this SAME
 * mask for show and hide. Never change the mask while its W is visible.
 * Fixed to this wallpaper/geometry; reject other frames, do not adapt.
 */
#define EPD_W_EXTREME_BASE_CRC UINT32_C(0xa585735a)
#define EPD_W_EXTREME_X 25u
#define EPD_W_EXTREME_Y 194u
#define EPD_W_EXTREME_WIDTH 14u
#define EPD_W_EXTREME_HEIGHT 19u
#define EPD_W_EXTREME_PIXEL_COUNT 28u
#define EPD_W_EXTREME_FONT_CELL_COUNT 15u
#define EPD_W_EXTREME_ANCHOR_X 31u
#define EPD_W_EXTREME_ANCHOR_Y 197u

static bool epd_w_extreme_keep(unsigned native_x, unsigned native_y) {
  static const uint16_t rows[EPD_W_EXTREME_HEIGHT] = {
    0x0440u, 0x0020u, 0x1000u, 0x8208u, 0x4004u,
    0x2200u, 0x0110u, 0x8008u, 0x4004u, 0x2200u,
    0x0110u, 0x0008u, 0x0004u, 0x0000u, 0x0010u,
    0x8008u, 0x0004u, 0x0000u, 0x0010u
  };
  if (native_x < EPD_W_EXTREME_X || native_x - EPD_W_EXTREME_X >= EPD_W_EXTREME_WIDTH ||
      native_y < EPD_W_EXTREME_Y || native_y - EPD_W_EXTREME_Y >= EPD_W_EXTREME_HEIGHT)
    return false;
  return (rows[native_y - EPD_W_EXTREME_Y] &
          (UINT16_C(0x8000) >> (native_x - EPD_W_EXTREME_X))) != 0u;
}

#endif
