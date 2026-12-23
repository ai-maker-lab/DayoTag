#pragma once

#include "micband_phone_zone.h"

/* The intent survives a key wake and later resets until this window ends. */
#define MICBAND_NIGHT_WAKE_PATH "/micband/.nightwake"
#define MICBAND_NIGHT_WAKE_MAGIC 0x31574e4du
#define MICBAND_NIGHT_WAKE_MIN_EPOCH_S 1767225600u

typedef struct MicbandNightWakeRecord {
  uint32_t magic;
  uint32_t start_minute;
  uint32_t end_minute;
  uint32_t end_epoch_s;
  uint32_t crc32;
} MicbandNightWakeRecord;

static inline uint32_t micband_night_window_end(uint32_t now_s,
                                                uint16_t start,
                                                uint16_t end) {
  if (now_s < MICBAND_NIGHT_WAKE_MIN_EPOCH_S ||
      !micband_night_config_values_valid(true, start, end)) return 0;
  const MicbandPhoneZone *zone = micband_sf32_phone_zone();
  if (!micband_offset_valid(zone->offset_min)) return 0;
  const int offset = zone->transition_s && now_s >= zone->transition_s
      ? zone->next_min : zone->offset_min;
  const int64_t local = (int64_t)now_s + offset * 60;
  int64_t start_local = local - local % 86400 + start * 60;
  if (micband_local_to_epoch(start_local, zone) > now_s) start_local -= 86400;
  const int64_t end_local = start_local + ((end + 1440u - start) % 1440u) * 60;
  const int64_t deadline = micband_local_to_epoch(end_local, zone);
  return deadline > now_s && deadline <= UINT32_MAX ? (uint32_t)deadline : 0;
}

static inline bool micband_night_wake_build(MicbandNightWakeRecord *record,
                                           uint32_t now_s,
                                           uint16_t start,
                                           uint16_t end) {
  if (!record) return false;
  memset(record, 0, sizeof(*record));
  const uint32_t end_s = micband_night_window_end(now_s, start, end);
  if (!end_s) return false;
  record->magic = MICBAND_NIGHT_WAKE_MAGIC;
  record->start_minute = start;
  record->end_minute = end;
  record->end_epoch_s = end_s;
  record->crc32 = micband_night_config_crc32(record,
      offsetof(MicbandNightWakeRecord, crc32));
  return true;
}

static inline bool micband_night_wake_valid(const MicbandNightWakeRecord *record) {
  return record && record->magic == MICBAND_NIGHT_WAKE_MAGIC &&
      record->start_minute < 1440u && record->end_minute < 1440u &&
      record->start_minute != record->end_minute &&
      record->end_epoch_s >= MICBAND_NIGHT_WAKE_MIN_EPOCH_S &&
      /* The active schedule checks the exact UTC deadline in wake_matches. */
      record->crc32 == micband_night_config_crc32(record,
          offsetof(MicbandNightWakeRecord, crc32));
}

static inline bool micband_night_wake_matches(const MicbandNightWakeRecord *record,
                                             uint32_t now_s,
                                             uint16_t start,
                                             uint16_t end) {
  return micband_night_wake_valid(record) && record->start_minute == start &&
      record->end_minute == end &&
      micband_night_window_end(now_s, start, end) == record->end_epoch_s;
}
