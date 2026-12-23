#pragma once
#include <stdint.h>

/* Return the Beijing day only in the short 23:55 start window. */
static inline uint32_t micband_epd_cleanup_window_day(uint64_t epoch_ms) {
  if (epoch_ms < 1767225600000ull) return 0;
  const uint64_t local = epoch_ms / 1000u + 8u * 3600u;
  const uint32_t second = (uint32_t)(local % 86400u);
  return second >= 23u * 3600u + 55u * 60u &&
         second < 23u * 3600u + 55u * 60u + 10u ? (uint32_t)(local / 86400u) : 0;
}
