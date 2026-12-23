#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MICBAND_NIGHT_CONFIG_SLOT_A "/micband/.nightcfg.a"
#define MICBAND_NIGHT_CONFIG_SLOT_B "/micband/.nightcfg.b"
#define MICBAND_NIGHT_CONFIG_LEGACY "/micband/.nightcfg"
#define MICBAND_NIGHT_CONFIG_MAGIC 0x3246434eu /* "NCF2" little-endian */

typedef struct MicbandNightConfigRecord {
  uint32_t magic;
  uint32_t generation;
  uint32_t enabled;
  uint32_t start_minute;
  uint32_t end_minute;
  uint32_t crc32;
} MicbandNightConfigRecord;

static inline uint32_t micband_night_config_crc32(const void *data,
                                                   size_t length) {
  const uint8_t *bytes = (const uint8_t *)data;
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < length; ++i) {
    crc ^= bytes[i];
    for (uint8_t bit = 0; bit < 8u; ++bit) {
      crc = (crc >> 1u) ^ (0xedb88320u & (uint32_t)-(int32_t)(crc & 1u));
    }
  }
  return crc ^ 0xffffffffu;
}

static inline uint32_t micband_night_config_record_crc(
    const MicbandNightConfigRecord *record) {
  return record
      ? micband_night_config_crc32(record,
            offsetof(MicbandNightConfigRecord, crc32))
      : 0u;
}

static inline bool micband_night_config_values_valid(bool enabled,
                                                      uint16_t start_minute,
                                                      uint16_t end_minute) {
  (void)enabled;
  return start_minute < 1440u && end_minute < 1440u &&
         start_minute != end_minute;
}

static inline void micband_night_config_build(MicbandNightConfigRecord *record,
                                               uint32_t generation,
                                               bool enabled,
                                               uint16_t start_minute,
                                               uint16_t end_minute) {
  if (!record) return;
  memset(record, 0, sizeof(*record));
  record->magic = MICBAND_NIGHT_CONFIG_MAGIC;
  record->generation = generation ? generation : 1u;
  record->enabled = enabled ? 1u : 0u;
  record->start_minute = start_minute;
  record->end_minute = end_minute;
  record->crc32 = micband_night_config_record_crc(record);
}

static inline bool micband_night_config_valid(
    const MicbandNightConfigRecord *record) {
  return record && record->magic == MICBAND_NIGHT_CONFIG_MAGIC &&
         record->generation != 0u && record->enabled <= 1u &&
         record->start_minute < 1440u && record->end_minute < 1440u &&
         record->start_minute != record->end_minute &&
         record->crc32 == micband_night_config_record_crc(record);
}

static inline bool micband_night_generation_after(uint32_t candidate,
                                                   uint32_t current) {
  return (int32_t)(candidate - current) > 0;
}

/* Returns the newest valid slot and the slot index (0=A, 1=B). */
static inline bool micband_night_config_select(
    const MicbandNightConfigRecord *slot_a,
    const MicbandNightConfigRecord *slot_b,
    MicbandNightConfigRecord *selected,
    uint8_t *selected_slot) {
  const bool a_valid = micband_night_config_valid(slot_a);
  const bool b_valid = micband_night_config_valid(slot_b);
  if (!a_valid && !b_valid) return false;
  const bool use_b = b_valid &&
      (!a_valid || micband_night_generation_after(slot_b->generation,
                                                   slot_a->generation));
  if (selected) *selected = use_b ? *slot_b : *slot_a;
  if (selected_slot) *selected_slot = use_b ? 1u : 0u;
  return true;
}
