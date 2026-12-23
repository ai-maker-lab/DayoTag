#ifndef MICBAND_EPD_ADAPTIVE_GLYPHS_H
#define MICBAND_EPD_ADAPTIVE_GLYPHS_H

#include <stdbool.h>
#include <stdint.h>

/* Pure logical-coordinate geometry, independent of wallpaper and drive codes.
 * This header never reads a base frame, chooses polarity, writes SPI or claims
 * legibility. Caller supplies its current immutable base to a separate policy.
 * Standard 5x7 cells are the existing micband_font_row glyphs, including
 * slashed zero and uppercase B/D; all 16 hex symbols have distinct geometry.
 * Source: micband_sf32_platform_port.c, micband_font_row digits/letters.
 * No accepted fixed-mask header is replaced or included here.
 *
 * All coordinates below are LOGICAL 240x240, not the rotated native buffer.
 * CHG/FULL: original anchors (102,8)/(96,8), cells 10x14, step 12.
 * W: 14x19 at (201,27), within half a pixel of the original center.
 * ID: four 11x15 glyphs, anchors x=93,107,121,135, y=110. Each glyph is
 * about 20% smaller than 14x19 (width -21.4%, height -21.1%). The whole
 * 53x15 ink box keeps exact center (119,117), with three-pixel gaps so the
 * one-pixel outlines of adjacent glyphs cannot overlap. ID columns use pixel
 * centers; floor-scaled rows retain usable strokes on the accepted old base.
 * A one-pixel Chebyshev outline
 * is outside ink only, including the inside edges of glyph counters. Its
 * enclosing box is (92,109,55,17); no filled rectangle/background is emitted.
 * Invalid/non-four-hex ID disables ID only. Lowercase hex is accepted.
 */

enum {
  EPD_ADAPTIVE_NONE = 0,
  EPD_ADAPTIVE_CHARGE_INK = 1,
  EPD_ADAPTIVE_WARNING_INK = 2,
  EPD_ADAPTIVE_ID_INK = 3,
  EPD_ADAPTIVE_ID_OUTLINE = 4
};

enum {
  EPD_ADAPTIVE_AREA_CHARGE = 1,
  EPD_ADAPTIVE_AREA_WARNING = 2,
  EPD_ADAPTIVE_AREA_ID = 4
};

#define EPD_ADAPTIVE_CHARGE_OFF 0u
#define EPD_ADAPTIVE_CHARGE_CHG 1u
#define EPD_ADAPTIVE_CHARGE_FULL 2u
#define EPD_ADAPTIVE_CHARGE_X 96u
#define EPD_ADAPTIVE_CHARGE_Y 8u
#define EPD_ADAPTIVE_CHARGE_WIDTH 46u
#define EPD_ADAPTIVE_CHARGE_HEIGHT 14u
#define EPD_ADAPTIVE_WARNING_X 201u
#define EPD_ADAPTIVE_WARNING_Y 27u
#define EPD_ADAPTIVE_WARNING_WIDTH 14u
#define EPD_ADAPTIVE_WARNING_HEIGHT 19u
#define EPD_ADAPTIVE_ID_X 92u
#define EPD_ADAPTIVE_ID_Y 109u
#define EPD_ADAPTIVE_ID_WIDTH 55u
#define EPD_ADAPTIVE_ID_HEIGHT 17u
#define EPD_ADAPTIVE_ID_INK_X 93u
#define EPD_ADAPTIVE_ID_INK_Y 110u
#define EPD_ADAPTIVE_ID_INK_WIDTH 53u
#define EPD_ADAPTIVE_ID_INK_HEIGHT 15u
#define EPD_ADAPTIVE_ID_GLYPH_WIDTH 11u
#define EPD_ADAPTIVE_ID_GLYPH_HEIGHT 15u
#define EPD_ADAPTIVE_ID_GLYPH_STRIDE 14u
#define EPD_ADAPTIVE_MAX_CELLS 140u

static bool epd_adaptive_inside(unsigned x, unsigned y, unsigned left,
                                unsigned top, unsigned width, unsigned height) {
  return x >= left && x - left < width && y >= top && y - top < height;
}

/* O(1) conservative area superset for every charge/W/hex configuration.
 * It deliberately includes spacing and counters: this is a fast filter, NOT
 * permission to paint all pixels or a per-glyph support/admission proof.
 * No scan of possible hex characters is needed for whole-frame rows. */
static uint8_t epd_adaptive_potential(unsigned x, unsigned y) {
  uint8_t areas = 0;
  if (x >= 240u || y >= 240u) return 0;
  if (epd_adaptive_inside(x,y,EPD_ADAPTIVE_CHARGE_X,EPD_ADAPTIVE_CHARGE_Y,
                         EPD_ADAPTIVE_CHARGE_WIDTH,EPD_ADAPTIVE_CHARGE_HEIGHT))
    areas |= EPD_ADAPTIVE_AREA_CHARGE;
  if (epd_adaptive_inside(x,y,EPD_ADAPTIVE_WARNING_X,EPD_ADAPTIVE_WARNING_Y,
                         EPD_ADAPTIVE_WARNING_WIDTH,EPD_ADAPTIVE_WARNING_HEIGHT))
    areas |= EPD_ADAPTIVE_AREA_WARNING;
  if (epd_adaptive_inside(x,y,EPD_ADAPTIVE_ID_X,EPD_ADAPTIVE_ID_Y,
                         EPD_ADAPTIVE_ID_WIDTH,EPD_ADAPTIVE_ID_HEIGHT))
    areas |= EPD_ADAPTIVE_AREA_ID;
  return areas;
}

static int epd_adaptive_hex_value(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  return -1;
}

static bool epd_adaptive_id_valid(const char id[5]) {
  if (!id) return false;
  for (unsigned i = 0; i < 4u; ++i) {
    if (epd_adaptive_hex_value(id[i]) < 0) return false;
  }
  return id[4] == '\0';
}

static uint8_t epd_adaptive_font_row(char c, unsigned row) {
  static const uint8_t hex[16][7] = {
    {0x0e,0x11,0x13,0x15,0x19,0x11,0x0e}, /* 0 */
    {0x04,0x0c,0x04,0x04,0x04,0x04,0x0e}, /* 1 */
    {0x0e,0x11,0x01,0x02,0x04,0x08,0x1f}, /* 2 */
    {0x1f,0x02,0x04,0x02,0x01,0x11,0x0e}, /* 3 */
    {0x02,0x06,0x0a,0x12,0x1f,0x02,0x02}, /* 4 */
    {0x1f,0x10,0x1e,0x01,0x01,0x11,0x0e}, /* 5 */
    {0x06,0x08,0x10,0x1e,0x11,0x11,0x0e}, /* 6 */
    {0x1f,0x01,0x02,0x04,0x08,0x08,0x08}, /* 7 */
    {0x0e,0x11,0x11,0x0e,0x11,0x11,0x0e}, /* 8 */
    {0x0e,0x11,0x11,0x0f,0x01,0x02,0x0c}, /* 9 */
    {0x0e,0x11,0x11,0x1f,0x11,0x11,0x11}, /* A */
    {0x1e,0x11,0x11,0x1e,0x11,0x11,0x1e}, /* B */
    {0x0e,0x11,0x10,0x10,0x10,0x11,0x0e}, /* C */
    {0x1e,0x11,0x11,0x11,0x11,0x11,0x1e}, /* D */
    {0x1f,0x10,0x10,0x1e,0x10,0x10,0x1f}, /* E */
    {0x1f,0x10,0x10,0x1e,0x10,0x10,0x10}  /* F */
  };
  static const uint8_t g[7] = {0x0e,0x11,0x10,0x17,0x11,0x11,0x0e};
  static const uint8_t h[7] = {0x11,0x11,0x11,0x1f,0x11,0x11,0x11};
  static const uint8_t l[7] = {0x10,0x10,0x10,0x10,0x10,0x10,0x1f};
  static const uint8_t u[7] = {0x11,0x11,0x11,0x11,0x11,0x11,0x0e};
  static const uint8_t w[7] = {0x11,0x11,0x11,0x15,0x15,0x15,0x0a};
  if (row >= 7u) return 0;
  const int value = epd_adaptive_hex_value(c);
  if (value >= 0) return hex[value][row];
  switch (c) {
    case 'G': return g[row];
    case 'H': return h[row];
    case 'L': return l[row];
    case 'U': return u[row];
    case 'W': return w[row];
    default: return 0;
  }
}

/* Font cell c covers [floor(c*w/5), floor((c+1)*w/5)). Inverse mapping
 * must therefore use ceil((dx+1)*5/w)-1, NOT floor(dx*5/w).
 * The returned 1..35 includes zero cells only if that font cell is ink. */
static uint8_t epd_adaptive_scaled_cell(char c, unsigned dx, unsigned dy,
                                       unsigned width, unsigned height) {
  if (dx >= width || dy >= height || width == 0u || height == 0u) return 0;
  const unsigned col = ((dx + 1u) * 5u - 1u) / width;
  const unsigned row = ((dy + 1u) * 7u - 1u) / height;
  if ((epd_adaptive_font_row(c,row) & (0x10u >> col)) == 0u) return 0;
  return (uint8_t)(row * 5u + col + 1u);
}

/* Symmetric nearest-cell sampling for the small W and ID. Unlike the top text,
 * its boundaries are round(c*w/5) and round(r*h/7), not floor. Sampling at
 * pixel centers makes 14x19 cells symmetric (3/3/2/3/3 across the columns). */
static uint8_t epd_adaptive_centered_cell(char c, unsigned dx, unsigned dy,
                                         unsigned width, unsigned height) {
  if (dx >= width || dy >= height || width == 0u || height == 0u) return 0;
  const unsigned col = ((2u * dx + 1u) * 5u) / (2u * width);
  const unsigned row = ((2u * dy + 1u) * 7u) / (2u * height);
  if ((epd_adaptive_font_row(c,row) & (0x10u >> col)) == 0u) return 0;
  return (uint8_t)(row * 5u + col + 1u);
}

static uint8_t epd_adaptive_id_cell_validated(unsigned x, unsigned y,
                                             const char id[5]) {
  if (!epd_adaptive_inside(x,y,EPD_ADAPTIVE_ID_INK_X,EPD_ADAPTIVE_ID_INK_Y,
                          EPD_ADAPTIVE_ID_INK_WIDTH,EPD_ADAPTIVE_ID_INK_HEIGHT))
    return 0;
  const unsigned dx = x - EPD_ADAPTIVE_ID_INK_X;
  const unsigned slot = dx / EPD_ADAPTIVE_ID_GLYPH_STRIDE;
  const unsigned local_x = dx % EPD_ADAPTIVE_ID_GLYPH_STRIDE;
  if (local_x >= EPD_ADAPTIVE_ID_GLYPH_WIDTH) return 0u;
  const unsigned col = ((2u * local_x + 1u) * 5u) / (2u * EPD_ADAPTIVE_ID_GLYPH_WIDTH);
  const unsigned row = ((y - EPD_ADAPTIVE_ID_INK_Y + 1u) * 7u - 1u) /
      EPD_ADAPTIVE_ID_GLYPH_HEIGHT;
  if ((epd_adaptive_font_row(id[slot],row) & (0x10u >> col)) == 0u) return 0u;
  return (uint8_t)(slot * 35u + row * 5u + col + 1u);
}

static uint8_t epd_adaptive_ink_lookup(unsigned x, unsigned y, uint8_t charge,
                                      bool warning, const char id[5],
                                      bool valid_id, uint8_t *cell_out) {
  *cell_out = 0;
  if (x >= 240u || y >= 240u) return EPD_ADAPTIVE_NONE;
  if (charge == EPD_ADAPTIVE_CHARGE_CHG || charge == EPD_ADAPTIVE_CHARGE_FULL) {
    const char *text = charge == EPD_ADAPTIVE_CHARGE_CHG ? "CHG" : "FULL";
    const unsigned left = charge == EPD_ADAPTIVE_CHARGE_CHG ? 102u : 96u;
    const unsigned slots = charge == EPD_ADAPTIVE_CHARGE_CHG ? 3u : 4u;
    if (x >= left && x - left < slots * 12u && y >= 8u && y - 8u < 14u) {
      const unsigned dx = x - left, slot = dx / 12u;
      const uint8_t cell = epd_adaptive_scaled_cell(text[slot],dx % 12u,y - 8u,10u,14u);
      if (cell) {
        *cell_out = (uint8_t)(slot * 35u + cell);
        return EPD_ADAPTIVE_CHARGE_INK;
      }
    }
  }
  if (warning && epd_adaptive_inside(x,y,EPD_ADAPTIVE_WARNING_X,EPD_ADAPTIVE_WARNING_Y,
                                     EPD_ADAPTIVE_WARNING_WIDTH,EPD_ADAPTIVE_WARNING_HEIGHT)) {
    const uint8_t cell = epd_adaptive_centered_cell(
        'W', x - EPD_ADAPTIVE_WARNING_X, y - EPD_ADAPTIVE_WARNING_Y,
        EPD_ADAPTIVE_WARNING_WIDTH, EPD_ADAPTIVE_WARNING_HEIGHT);
    if (cell) {
      *cell_out = cell;
      return EPD_ADAPTIVE_WARNING_INK;
    }
  }
  if (valid_id) {
    const uint8_t cell = epd_adaptive_id_cell_validated(x,y,id);
    if (cell) {
      *cell_out = cell;
      return EPD_ADAPTIVE_ID_INK;
    }
  }
  return EPD_ADAPTIVE_NONE;
}

/* Active ink cell ID, independent within each intent area:
 * slot*35 + font_row*5 + font_col + 1; maximum 140. Outline/none return 0.
 * Policy can collect required cells before applying the base-color predicate,
 * avoiding duplicated fonts or incorrect inverse scaling in its admission. */
static uint8_t epd_adaptive_cell(unsigned x, unsigned y, uint8_t charge,
                                bool warning, const char id[5]) {
  const uint8_t potential = epd_adaptive_potential(x,y);
  if (!potential) return 0;
  const bool valid_id = (potential & EPD_ADAPTIVE_AREA_ID) != 0u && epd_adaptive_id_valid(id);
  uint8_t cell;
  (void)epd_adaptive_ink_lookup(x,y,charge,warning,id,valid_id,&cell);
  return cell;
}

static uint8_t epd_adaptive_intent(unsigned x, unsigned y, uint8_t charge,
                                  bool warning, const char id[5]) {
  const uint8_t potential = epd_adaptive_potential(x,y);
  if (!potential) return EPD_ADAPTIVE_NONE;
  const bool valid_id = (potential & EPD_ADAPTIVE_AREA_ID) != 0u && epd_adaptive_id_valid(id);
  uint8_t cell;
  const uint8_t ink = epd_adaptive_ink_lookup(x,y,charge,warning,id,valid_id,&cell);
  if (ink != EPD_ADAPTIVE_NONE) return ink;
  if (valid_id) {
    for (int dy = -1; dy <= 1; ++dy) {
      for (int dx = -1; dx <= 1; ++dx) {
        if (dx == 0 && dy == 0) continue;
        const unsigned nx = (unsigned)((int)x + dx);
        const unsigned ny = (unsigned)((int)y + dy);
        if (epd_adaptive_id_cell_validated(nx,ny,id) != 0u)
          return EPD_ADAPTIVE_ID_OUTLINE;
      }
    }
  }
  return EPD_ADAPTIVE_NONE;
}

#endif /* MICBAND_EPD_ADAPTIVE_GLYPHS_H */
