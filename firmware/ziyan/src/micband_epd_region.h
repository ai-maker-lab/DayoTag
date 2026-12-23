#ifndef MICBAND_EPD_REGION_H
#define MICBAND_EPD_REGION_H
#include <stdbool.h>
#include <stdint.h>

typedef struct { uint16_t x, y, width, height; } MicbandEpdRegion;
#define MICBAND_EPD_PARTIAL_MAX_BYTES 8192u

/* Native frame is rotated 180 degrees. Do not join unrelated status marks
 * into one large waveform window. W always uses the original tested window. */
static inline bool micband_epd_status_region(const uint8_t *old_frame,
                                            const uint8_t *new_frame,
                                            MicbandEpdRegion *region) {
  unsigned min_x = 240u, min_y = 240u, max_x = 0u, max_y = 0u;
  bool changed = false;
  bool warning_only = true, charge_only = true, device_id_only = true;
  if (!old_frame || !new_frame || !region) return false;
  for (unsigned y = 0; y < 240u; ++y) {
    for (unsigned byte_x = 0; byte_x < 120u; ++byte_x) {
      const unsigned at = y * 120u + byte_x;
      if (old_frame[at] == new_frame[at]) continue;
      const unsigned x = byte_x * 2u;
      warning_only &= x >= 16u && x < 48u && y >= 184u && y < 216u;
      charge_only &= x >= 96u && x < 144u && y >= 216u && y < 232u;
      device_id_only &= x >= 56u && x < 184u && y >= 88u && y < 152u;
      if (!warning_only && !charge_only && !device_id_only) return false;
      if (x < min_x) min_x = x;
      if (x + 1u > max_x) max_x = x + 1u;
      if (y < min_y) min_y = y;
      if (y > max_y) max_y = y;
      changed = true;
    }
  }
  if (!changed) return false;
  if (warning_only) {
    *region = (MicbandEpdRegion){16u, 184u, 32u, 32u};
    return true;
  }
  if (charge_only) {
    *region = (MicbandEpdRegion){96u, 216u, 48u, 16u};
    return true;
  }
  region->x = (uint16_t)(min_x & ~7u);
  region->y = (uint16_t)(min_y & ~7u);
  region->width = (uint16_t)(((max_x + 8u) & ~7u) - region->x);
  region->height = (uint16_t)(((max_y + 8u) & ~7u) - region->y);
  return (uint32_t)region->width * region->height / 2u <= MICBAND_EPD_PARTIAL_MAX_BYTES;
}
#endif
