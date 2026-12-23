#ifndef MICBAND_EPD_ADAPTIVE_POLICY_H
#define MICBAND_EPD_ADAPTIVE_POLICY_H

#include "micband_epd_adaptive_glyphs.h"
#include <stddef.h>

/* Pure, bounded admission/contrast policy. No SPI, voltage, LUT, timer or full
 * refresh is implemented here. A caller MUST keep the native 28800-byte base
 * immutable, recompute style after replacing that base, and refuse a requested
 * area absent from admitted. Admission is a geometric readability heuristic,
 * NOT proof of optical contrast, physical KEEP, restoration or endurance.
 *
 * Drive codes: 0 KEEP, 2 dark (only original white=1), 1 pale (only original
 * black=0). All other six-colour palette entries remain KEEP. Existing desired
 * black/white pixels also remain KEEP. ID outline is one pixel, never a panel.
 * The ID core's dark drive symbol is the same 2 used for a dark W; it is NOT
 * the native-frame palette entry 2 (yellow). The opposite, pale outline is
 * independently controlled by outline_areas. No yellow shadow layer exists
 * here; a warm-looking edge can also include preserved chromatic base pixels
 * or physical endpoint/residual effects, which software cannot identify.
 * A whole-area polarity stays fixed for the lifetime of the immutable base.
 */
#define EPD_ADAPTIVE_NATIVE_BYTES 28800u
#define EPD_ADAPTIVE_MIN_INK_BW_PERCENT 40u
#define EPD_ADAPTIVE_MIN_CELL_PERCENT 90u
#define EPD_ADAPTIVE_MIN_CHANGED_PIXELS 8u
#define EPD_ADAPTIVE_ID_MIN_DISTANCE 6u
/* One glyph plus its one-pixel outline; derive scratch size from geometry. */
#define EPD_ADAPTIVE_ID_MASK_BYTES \
  (((EPD_ADAPTIVE_ID_GLYPH_WIDTH + 2u) * EPD_ADAPTIVE_ID_HEIGHT + 7u) / 8u)

typedef struct {
  uint8_t valid;
  uint8_t admitted;       /* EPD_ADAPTIVE_AREA_* bits, all states in that area. */
  uint8_t dark_areas;     /* Unset bit means pale foreground. */
  uint8_t outline_areas;  /* ID only; opposite foreground, one pixel outside. */
  uint16_t black[3], white[3], chromatic[3];
  uint8_t min_ink_bw_percent[3], min_cell_percent[3];
  uint16_t min_changed[3];
  uint16_t id_min_distance[4];
} EpdAdaptiveStyle;

static uint8_t epd_adaptive_base_color(const uint8_t *native,
                                      unsigned logical_x, unsigned logical_y) {
  const unsigned n = (239u - logical_y) * 240u + 239u - logical_x;
  return (uint8_t)((native[n / 2u] >> ((n & 1u) ? 0u : 4u)) & 15u);
}

static bool epd_adaptive_palette_valid(uint8_t color) {
  return color <= 3u || color == 5u || color == 6u;
}

static uint8_t epd_adaptive_intent_area(uint8_t intent) {
  if (intent == EPD_ADAPTIVE_CHARGE_INK) return EPD_ADAPTIVE_AREA_CHARGE;
  if (intent == EPD_ADAPTIVE_WARNING_INK) return EPD_ADAPTIVE_AREA_WARNING;
  if (intent == EPD_ADAPTIVE_ID_INK || intent == EPD_ADAPTIVE_ID_OUTLINE)
    return EPD_ADAPTIVE_AREA_ID;
  return 0u;
}

static uint8_t epd_adaptive_drive(uint8_t color, uint8_t intent,
                                 const EpdAdaptiveStyle *style) {
  const uint8_t area = epd_adaptive_intent_area(intent);
  if (!area || (style->admitted & area) == 0u || color > 1u) return 0u;
  bool dark = (style->dark_areas & area) != 0u;
  if (intent == EPD_ADAPTIVE_ID_OUTLINE) {
    if ((style->outline_areas & area) == 0u) return 0u;
    dark = !dark;
  }
  if (dark) return color == 1u ? 2u : 0u;
  return color == 0u ? 1u : 0u;
}

/* Return one NATIVE row. Invalid input/row is fail-closed KEEP. Output and
 * immutable base must not overlap. Runtime cost is bounded to 240 pixels,
 * with the geometry's constant-time potential-area filter before font lookup. */
static void epd_adaptive_row(uint8_t out[240], const uint8_t *native,
                             unsigned native_y, uint8_t charge, bool warning,
                             const char id[5], const EpdAdaptiveStyle *style) {
  if (!out) return;
  for (unsigned x = 0; x < 240u; ++x) out[x] = 0u;
  if (!native || !style || !style->valid || native_y >= 240u) return;
  const unsigned y = 239u - native_y;
  for (unsigned nx = 0; nx < 240u; ++nx) {
    const unsigned x = 239u - nx;
    if ((epd_adaptive_potential(x,y) & style->admitted) == 0u) continue;
    const uint8_t intent = epd_adaptive_intent(x,y,charge,warning,id);
    out[nx] = epd_adaptive_drive(epd_adaptive_base_color(native,x,y),intent,style);
  }
}

static unsigned epd_adaptive_popcount64(uint64_t v) {
  unsigned n = 0;
  while (v) { v &= v - 1u; ++n; }
  return n;
}

/* For a fixed base pixel, either KEEP or its single valid transition is
 * possible. One bit therefore suffices for exact differences between IDs. */
static bool epd_adaptive_inspect(const uint8_t *native, EpdAdaptiveStyle *style,
                                 unsigned index, unsigned slot,
                                 unsigned x0, unsigned y0, unsigned width,
                                 unsigned height, uint8_t charge, bool warning,
                                 const char *id, uint8_t mask[EPD_ADAPTIVE_ID_MASK_BYTES]) {
  unsigned ink = 0, bw = 0, changed = 0;
  uint64_t required = 0, supported = 0;
  if (mask) for (unsigned i = 0; i < EPD_ADAPTIVE_ID_MASK_BYTES; ++i) mask[i] = 0u;
  for (unsigned dy = 0; dy < height; ++dy) {
    for (unsigned dx = 0; dx < width; ++dx) {
      const unsigned x = x0 + dx, y = y0 + dy;
      const uint8_t intent = epd_adaptive_intent(x,y,charge,warning,id);
      const uint8_t color = epd_adaptive_base_color(native,x,y);
      const uint8_t code = epd_adaptive_drive(color,intent,style);
      if (code) ++changed;
      if (mask && code) {
        const unsigned at = dy * width + dx;
        mask[at / 8u] |= (uint8_t)(1u << (at & 7u));
      }
      const uint8_t cell = epd_adaptive_cell(x,y,charge,warning,id);
      if (!cell || (unsigned)(cell - 1u) / 35u != slot) continue;
      ++ink;
      const uint64_t bit = UINT64_C(1) << ((cell - 1u) % 35u);
      required |= bit;
      if (color <= 1u) { ++bw; supported |= bit; }
    }
  }
  const unsigned ink_percent = ink ? bw * 100u / ink : 0u;
  const unsigned cells = epd_adaptive_popcount64(required);
  const unsigned cell_percent = cells ? epd_adaptive_popcount64(supported) * 100u / cells : 0u;
  if (ink_percent < style->min_ink_bw_percent[index])
    style->min_ink_bw_percent[index] = (uint8_t)ink_percent;
  if (cell_percent < style->min_cell_percent[index])
    style->min_cell_percent[index] = (uint8_t)cell_percent;
  if (changed < style->min_changed[index]) style->min_changed[index] = (uint16_t)changed;
  return ink_percent >= EPD_ADAPTIVE_MIN_INK_BW_PERCENT &&
      cell_percent >= EPD_ADAPTIVE_MIN_CELL_PERCENT &&
      changed >= EPD_ADAPTIVE_MIN_CHANGED_PIXELS;
}

static unsigned epd_adaptive_mask_distance(const uint8_t a[EPD_ADAPTIVE_ID_MASK_BYTES],
                                           const uint8_t b[EPD_ADAPTIVE_ID_MASK_BYTES]) {
  unsigned distance = 0;
  for (unsigned i = 0; i < EPD_ADAPTIVE_ID_MASK_BYTES; ++i) {
    distance += epd_adaptive_popcount64(a[i] ^ b[i]);
  }
  return distance;
}

static EpdAdaptiveStyle epd_adaptive_style(const uint8_t *native) {
  EpdAdaptiveStyle style = {0};
  if (!native) return style;
  for (unsigned i = 0; i < EPD_ADAPTIVE_NATIVE_BYTES; ++i) {
    if (!epd_adaptive_palette_valid(native[i] >> 4) ||
        !epd_adaptive_palette_valid(native[i] & 15u)) return style;
  }
  style.valid = 1u;
  style.admitted = EPD_ADAPTIVE_AREA_CHARGE | EPD_ADAPTIVE_AREA_WARNING | EPD_ADAPTIVE_AREA_ID;
  style.outline_areas = EPD_ADAPTIVE_AREA_ID;
  for (unsigned i = 0; i < 3u; ++i) {
    style.min_ink_bw_percent[i] = style.min_cell_percent[i] = 100u;
    style.min_changed[i] = UINT16_MAX;
  }
  for (unsigned y = 0; y < 240u; ++y) for (unsigned x = 0; x < 240u; ++x) {
    const uint8_t area = epd_adaptive_potential(x,y);
    if (!area) continue;
    const unsigned index = area == EPD_ADAPTIVE_AREA_CHARGE ? 0u :
        area == EPD_ADAPTIVE_AREA_WARNING ? 1u : 2u;
    const uint8_t color = epd_adaptive_base_color(native,x,y);
    if (color == 0u) ++style.black[index];
    else if (color == 1u) ++style.white[index];
    else ++style.chromatic[index];
  }
  for (unsigned i = 0; i < 3u; ++i) {
    const unsigned bw = style.black[i] + style.white[i];
    /* ID keeps the preferred dark core + thin pale edge on mixed content.
     * Only >=85% black among usable pixels reverses it to a pale core. */
    const bool dark = i == 2u
        ? !(bw && (unsigned)style.black[i] * 100u >= bw * 85u)
        : style.white[i] >= style.black[i];
    if (dark) style.dark_areas |= (uint8_t)(1u << i);
  }
  bool charge_ok = true;
  for (uint8_t charge = 1u; charge <= 2u; ++charge) {
    const unsigned slots = charge == 1u ? 3u : 4u;
    const unsigned left = charge == 1u ? 102u : 96u;
    for (unsigned slot = 0; slot < slots; ++slot) {
      if (!epd_adaptive_inspect(native,&style,0u,slot,left+slot*12u,8u,10u,14u,
                                 charge,false,NULL,NULL)) charge_ok = false;
    }
  }
  const bool warning_ok = epd_adaptive_inspect(native,&style,1u,0u,
      EPD_ADAPTIVE_WARNING_X,EPD_ADAPTIVE_WARNING_Y,
      EPD_ADAPTIVE_WARNING_WIDTH,EPD_ADAPTIVE_WARNING_HEIGHT,0u,true,NULL,NULL);
  bool id_ok = true;
  for (unsigned slot = 0; slot < 4u; ++slot) {
    uint8_t masks[16][EPD_ADAPTIVE_ID_MASK_BYTES];
    char id[5] = "0000";
    for (unsigned value = 0; value < 16u; ++value) {
      id[slot] = "0123456789ABCDEF"[value];
      if (!epd_adaptive_inspect(native,&style,2u,slot,
          EPD_ADAPTIVE_ID_X + slot * EPD_ADAPTIVE_ID_GLYPH_STRIDE,
          EPD_ADAPTIVE_ID_Y,EPD_ADAPTIVE_ID_GLYPH_WIDTH+2u,
          EPD_ADAPTIVE_ID_HEIGHT,0u,false,id,masks[value])) id_ok = false;
    }
    unsigned minimum = UINT16_MAX;
    for (unsigned a = 0; a < 16u; ++a) for (unsigned b = a+1u; b < 16u; ++b) {
      const unsigned d = epd_adaptive_mask_distance(masks[a],masks[b]);
      if (d < minimum) minimum = d;
    }
    style.id_min_distance[slot] = (uint16_t)minimum;
    if (minimum < EPD_ADAPTIVE_ID_MIN_DISTANCE) id_ok = false;
  }
  /* Clear only AFTER all metrics, so a rejected early glyph does not suppress
   * drive samples for later glyphs and corrupt their reported coverage. */
  if (!charge_ok) style.admitted &= (uint8_t)~EPD_ADAPTIVE_AREA_CHARGE;
  if (!warning_ok) style.admitted &= (uint8_t)~EPD_ADAPTIVE_AREA_WARNING;
  if (!id_ok) style.admitted &= (uint8_t)~EPD_ADAPTIVE_AREA_ID;
  return style;
}

#define EPD_ADAPTIVE_RESERVE_MAX_PIXELS 864u /* 1.5% of 240x240, absolute cap. */
#define EPD_ADAPTIVE_RESERVE_ID_MAX_PIXELS 202u /* Scale with the 55x17 ID box. */

/* Source-independent UNION, never the currently requested text. This is much
 * smaller than the enclosing rectangle; spacing and off-stroke holes remain
 * original. ID outlines are considered only if ink coverage is already enough
 * and extra distinction/contrast is still needed. No accepted area is changed. */
static bool epd_adaptive_reserve_support(unsigned x, unsigned y,
                                          uint8_t area, bool outline) {
  if (area == EPD_ADAPTIVE_AREA_CHARGE)
    return epd_adaptive_intent(x,y,1u,false,NULL) == EPD_ADAPTIVE_CHARGE_INK ||
           epd_adaptive_intent(x,y,2u,false,NULL) == EPD_ADAPTIVE_CHARGE_INK;
  if (area == EPD_ADAPTIVE_AREA_WARNING)
    return epd_adaptive_intent(x,y,0u,true,NULL) == EPD_ADAPTIVE_WARNING_INK;
  if (area == EPD_ADAPTIVE_AREA_ID) {
    for (unsigned value = 0; value < 16u; ++value) {
      const char c = "0123456789ABCDEF"[value];
      const char id[5] = {c,c,c,c,0};
      const uint8_t intent = epd_adaptive_intent(x,y,0u,false,id);
      if (intent == EPD_ADAPTIVE_ID_INK ||
          (outline && intent == EPD_ADAPTIVE_ID_OUTLINE)) return true;
    }
  }
  return false;
}

/* Nearest black/white by luma of the driver's ideal native palette:
 * (77*R + 150*G + 29*B)/256, midpoint 128. Thus red/blue -> black,
 * yellow/green -> white. Reservation only writes native palette 0 or 1, never
 * adds yellow; existing chromatic pixels outside selected support stay intact.
 * This is not measured optical luminance. */
static uint8_t epd_adaptive_reserve_endpoint(uint8_t color) {
  return color == 2u || color == 6u ? 1u : 0u;
}

/* Explicit wallpaper-preparation opt-in ONLY, before the resulting base is
 * published/stock refreshed. Never call this on a status event or mutate the
 * live immutable base. Existing black/white pixels are never touched.
 * Three bounded staggered stages (3/8, 7/16, 1/2 of a 4x4 Bayer grid) affect only
 * currently unadmitted areas' union strokes/needed thin outline. Re-evaluate
 * actual admission between stages. A still-unadmitted area's provisional
 * changes are rolled back completely, so it receives no cosmetic-only damage.
 * ID additionally has a 304-pixel per-area cap: do not add a large permanent
 * ID support stamp just to admit saturated backgrounds. If 304 is insufficient,
 * roll back the entire ID area; this does not reduce CHG/W's existing budget.
 * Return exact modified-pixel count. Recompute epd_adaptive_style afterward.
 * This stipple can be visible, especially on uniform saturated backgrounds;
 * it is not a claim of invisible preparation or universal wallpaper support. */
static unsigned epd_adaptive_prepare_base(uint8_t *native, bool reserve) {
  static const uint8_t bayer[4][4] = {
    {0u,8u,2u,10u},{12u,4u,14u,6u},{3u,11u,1u,9u},{15u,7u,13u,5u}
  };
  static const uint8_t limits[3] = {6u,7u,8u};
  static const uint8_t rects[3][4] = {
    {EPD_ADAPTIVE_CHARGE_X,EPD_ADAPTIVE_CHARGE_Y,
     EPD_ADAPTIVE_CHARGE_WIDTH,EPD_ADAPTIVE_CHARGE_HEIGHT},
    {EPD_ADAPTIVE_WARNING_X,EPD_ADAPTIVE_WARNING_Y,
     EPD_ADAPTIVE_WARNING_WIDTH,EPD_ADAPTIVE_WARNING_HEIGHT},
    {EPD_ADAPTIVE_ID_X,EPD_ADAPTIVE_ID_Y,
     EPD_ADAPTIVE_ID_WIDTH,EPD_ADAPTIVE_ID_HEIGHT}
  };
  if (!native || !reserve) return 0u;
  EpdAdaptiveStyle style = epd_adaptive_style(native);
  if (!style.valid || style.admitted == 7u) return 0u;
  unsigned modified = 0u;
  /* Maximum packed rectangle is ID 67*21: 704 bytes, not a frame copy.
   * Together with the 16*42-byte ID scratch this stays bounded. */
  uint8_t original[(EPD_ADAPTIVE_ID_WIDTH*EPD_ADAPTIVE_ID_HEIGHT+1u)/2u];
  for (unsigned region = 0; region < 3u; ++region) {
    const uint8_t area = (uint8_t)(1u << region);
    if ((style.admitted & area) != 0u) continue;
    const unsigned x0=rects[region][0], y0=rects[region][1];
    const unsigned width=rects[region][2], height=rects[region][3];
    const unsigned before = modified;
    for (unsigned at = 0; at < width*height; ++at) {
      const uint8_t color = epd_adaptive_base_color(native,x0+at%width,y0+at/width);
      if ((at & 1u) == 0u) original[at/2u] = (uint8_t)(color << 4);
      else original[at/2u] |= color;
    }
    for (unsigned stage = 0; stage < 3u; ++stage) {
      const bool outline = style.min_ink_bw_percent[2] >= EPD_ADAPTIVE_MIN_INK_BW_PERCENT &&
          style.min_cell_percent[2] >= EPD_ADAPTIVE_MIN_CELL_PERCENT;
      for (unsigned dy = 0; dy < height; ++dy) for (unsigned dx = 0; dx < width; ++dx) {
        const unsigned x=x0+dx, y=y0+dy;
        if (modified >= EPD_ADAPTIVE_RESERVE_MAX_PIXELS ||
            (area == EPD_ADAPTIVE_AREA_ID &&
             modified - before >= EPD_ADAPTIVE_RESERVE_ID_MAX_PIXELS) ||
            bayer[y & 3u][x & 3u] >= limits[stage]) continue;
        const uint8_t color = epd_adaptive_base_color(native,x,y);
        if (color <= 1u || !epd_adaptive_reserve_support(x,y,area,outline)) continue;
        const unsigned n = (239u-y)*240u+239u-x;
        const unsigned shift = (n & 1u) ? 0u : 4u;
        const uint8_t endpoint = epd_adaptive_reserve_endpoint(color);
        native[n / 2u] = (uint8_t)((native[n / 2u] & (uint8_t)~(15u << shift)) |
                                   (endpoint << shift));
        ++modified;
      }
      style = epd_adaptive_style(native);
      if ((style.admitted & area) != 0u ||
          modified >= EPD_ADAPTIVE_RESERVE_MAX_PIXELS ||
          (area == EPD_ADAPTIVE_AREA_ID &&
           modified - before >= EPD_ADAPTIVE_RESERVE_ID_MAX_PIXELS)) break;
    }
    if ((style.admitted & area) == 0u) {
      for (unsigned at = 0; at < width*height; ++at) {
        const unsigned x=x0+at%width, y=y0+at/width;
        const uint8_t color = (uint8_t)((original[at/2u] >> ((at & 1u) ? 0u : 4u)) & 15u);
        if (epd_adaptive_base_color(native,x,y) == color) continue;
        const unsigned n=(239u-y)*240u+239u-x, shift=(n & 1u) ? 0u : 4u;
        native[n/2u]=(uint8_t)((native[n/2u] & (uint8_t)~(15u << shift)) | (color << shift));
      }
      modified = before;
      style = epd_adaptive_style(native);
    }
  }
  return modified;
}

#endif /* MICBAND_EPD_ADAPTIVE_POLICY_H */
