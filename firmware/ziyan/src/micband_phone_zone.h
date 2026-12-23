#pragma once
#include "micband_night_config.h"

/* UTC stays on the RTC. Only wall-clock schedules use this snapshot.
 * Offsets are signed minutes east of UTC, including any daylight saving. */
typedef struct MicbandPhoneZone {
  int16_t offset_min;
  int16_t next_min;
  uint32_t transition_s;
} MicbandPhoneZone;

#define MICBAND_ZONE_UNKNOWN {INT16_MIN, 0, 0u}
#define MICBAND_ZONE_SLOT_A "/micband/.phonezone.a"
#define MICBAND_ZONE_SLOT_B "/micband/.phonezone.b"
#define MICBAND_ZONE_MAGIC 0x315a544du

typedef struct MicbandZoneRecord {
  uint32_t magic;
  uint32_t generation;
  MicbandPhoneZone zone;
  uint32_t crc32;
} MicbandZoneRecord;

static inline bool micband_offset_valid(int64_t minutes) {
  return minutes >= -720 && minutes <= 840;
}

static inline bool micband_zone_record_valid(const MicbandZoneRecord *r) {
  return r->magic == MICBAND_ZONE_MAGIC && r->generation != 0u &&
      micband_offset_valid(r->zone.offset_min) && micband_offset_valid(r->zone.next_min) &&
      r->crc32 == micband_night_config_crc32(r, offsetof(MicbandZoneRecord, crc32));
}

/* Compact control JSON. Reject duplicate, fractional, truncated and out-of-range
 * numbers instead of silently using a zero offset. */
static inline bool micband_zone_number(const char *text, const char *key, int64_t *out) {
  const char *p = strstr(text, key);
  if (!p) return false;
  p += strlen(key);
  if (strstr(p, key)) return false;
  while (*p == ' ') ++p;
  if (*p++ != ':') return false;
  while (*p == ' ') ++p;
  const bool negative = *p == '-';
  if (negative) ++p;
  if (*p < '0' || *p > '9') return false;
  int64_t value = 0;
  do {
    value = value * 10 + (*p++ - '0');
    if (value > UINT32_MAX) return false;
  } while (*p >= '0' && *p <= '9');
  while (*p == ' ') ++p;
  if (*p != ',' && *p != '}') return false;
  *out = negative ? -value : value;
  return true;
}

static inline bool micband_parse_phone_zone(const char *text, uint32_t now_s,
                                             MicbandPhoneZone *zone) {
  int64_t offset = 0, transition = 0, next = 0;
  if (!micband_zone_number(text, "\"tz_min\"", &offset) || !micband_offset_valid(offset)) return false;
  if (strstr(text, "\"tz_at\"") || strstr(text, "\"tz_next\"")) {
    if (!micband_zone_number(text, "\"tz_at\"", &transition) ||
        !micband_zone_number(text, "\"tz_next\"", &next) ||
        !micband_offset_valid(next) || transition <= now_s ||
        transition - now_s > 370LL * 86400) return false;
  }
  zone->offset_min = (int16_t)offset;
  zone->next_min = (int16_t)next;
  zone->transition_s = (uint32_t)transition;
  return true;
}

/* Resolve a wall-clock boundary to its first occurrence on a fall-back night.
 * A boundary skipped by a forward jump takes effect at the jump itself. */
static inline int64_t micband_local_to_epoch(int64_t local_s, const MicbandPhoneZone *zone) {
  const int64_t first = local_s - zone->offset_min * 60;
  if (!zone->transition_s || first < zone->transition_s) return first;
  const int64_t after = local_s - zone->next_min * 60;
  return after < zone->transition_s ? zone->transition_s : after;
}

#ifdef __cplusplus
extern "C" {
#endif
const MicbandPhoneZone *micband_sf32_phone_zone(void);
void micband_sf32_sync_phone_zone(const MicbandPhoneZone *zone);
#ifdef __cplusplus
}
#endif
