#ifndef MICBAND_EPD_CHARGE_OVERLAY_H
#define MICBAND_EPD_CHARGE_OVERLAY_H

#include <stdbool.h>
#include <stdint.h>

/* V2 only: apply to a newly quantized, clean 240x240 native 4bpp frame.
 * State 0 leaves the clean wallpaper untouched, 1 draws CHG, 2 draws FULL.
 * Keep the former 5x7, scale-2, logical y=8 / centred text geometry, but
 * overlay only yellow palette pixels after dithering. Never fill a text box:
 * RGB error diffusion must not modify the wallpaper around these glyphs.
 * Removing/changing text requires a fresh clean frame, not the old overlay. */
static inline bool micband_epd_charge_overlay_apply(uint8_t *frame,
                                                    uint8_t charge_state) {
  static const uint8_t letters[6][7] = {
      {0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e}, /* C */
      {0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11}, /* H */
      {0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0e}, /* G */
      {0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10}, /* F */
      {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e}, /* U */
      {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f}, /* L */
  };
  static const uint8_t charging[] = {0, 1, 2};
  static const uint8_t full[] = {3, 4, 5, 5};
  if (!frame || charge_state > 2u) return false;
  if (charge_state == 0u) return true;
  const uint8_t *text = charge_state == 1u ? charging : full;
  const unsigned length = charge_state == 1u ? 3u : 4u;
  const unsigned logical_x0 = (240u - length * 12u) / 2u;
  for (unsigned letter = 0; letter < length; ++letter) {
    for (unsigned row = 0; row < 7u; ++row) {
      for (unsigned col = 0; col < 5u; ++col) {
        if (!(letters[text[letter]][row] & (1u << (4u - col)))) continue;
        for (unsigned sy = 0; sy < 2u; ++sy) {
          for (unsigned sx = 0; sx < 2u; ++sx) {
            const unsigned x = 239u - (logical_x0 + letter * 12u + col * 2u + sx);
            const unsigned y = 239u - (8u + row * 2u + sy);
            uint8_t *pixel = &frame[y * 120u + x / 2u];
            *pixel = (x & 1u) ? (uint8_t)((*pixel & 0xf0u) | 0x02u)
                              : (uint8_t)((*pixel & 0x0fu) | 0x20u);
          }
        }
      }
    }
  }
  return true;
}

#endif
