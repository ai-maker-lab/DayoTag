#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define MICBAND_BUZZER_CONFIG_A "/micband/.buzzcfg.a"
#define MICBAND_BUZZER_CONFIG_B "/micband/.buzzcfg.b"

enum { MICBAND_BUZZER_OFF = 0, MICBAND_BUZZER_LOW = 1, MICBAND_BUZZER_ON = 2 };

static inline bool micband_buzzer_parse_level(const char *json, uint8_t *level) {
  const char *at = json ? strstr(json, "\"level\"") : NULL;
  if (!at || !level || strstr(at + 7, "\"level\"")) return false;
  at += 7;
  while (*at == ' ' || *at == '\t' || *at == '\r' || *at == '\n') ++at;
  if (*at++ != ':') return false;
  while (*at == ' ' || *at == '\t' || *at == '\r' || *at == '\n') ++at;
  if (*at < '0' || *at > '2') return false;
  const uint8_t parsed = (uint8_t)(*at++ - '0');
  while (*at == ' ' || *at == '\t' || *at == '\r' || *at == '\n') ++at;
  if (*at != ',' && *at != '}') return false;
  *level = parsed;
  return true;
}

typedef struct {
  uint32_t magic;
  uint32_t generation;
  uint32_t level;
  uint32_t crc;
} MicbandBuzzerConfig;

static inline uint32_t micband_buzzer_config_crc(const MicbandBuzzerConfig *record) {
  const uint8_t *bytes = (const uint8_t *)record;
  uint32_t crc = 0xffffffffu;
  for (size_t i = 0; i < offsetof(MicbandBuzzerConfig, crc); ++i) {
    crc ^= bytes[i];
    for (unsigned bit = 0; bit < 8; ++bit)
      crc = (crc >> 1u) ^ (0xedb88320u & (uint32_t)-(int32_t)(crc & 1u));
  }
  return crc ^ 0xffffffffu;
}

static inline bool micband_buzzer_config_valid(const MicbandBuzzerConfig *record) {
  return record && record->magic == 0x31435a42u && record->generation != 0u &&
         record->level <= MICBAND_BUZZER_ON &&
         record->crc == micband_buzzer_config_crc(record);
}

static inline void micband_buzzer_config_build(MicbandBuzzerConfig *record,
                                               uint32_t generation, uint32_t level) {
  memset(record, 0, sizeof(*record));
  record->magic = 0x31435a42u;
  record->generation = generation ? generation : 1u;
  record->level = level;
  record->crc = micband_buzzer_config_crc(record);
}

static inline int micband_buzzer_config_newest(const MicbandBuzzerConfig *a,
                                               const MicbandBuzzerConfig *b) {
  const bool av = micband_buzzer_config_valid(a), bv = micband_buzzer_config_valid(b);
  if (!av && !bv) return -1;
  return bv && (!av || (int32_t)(b->generation - a->generation) > 0) ? 1 : 0;
}

/* Product loudness targets, not PWM percentages. Quick-note cues use a softer
 * baseline without changing their timing or the persisted global preference. */
static inline uint32_t micband_buzzer_target_percent(uint32_t level, bool quick_note) {
  if (level == MICBAND_BUZZER_OFF) return 0u;
  if (level == MICBAND_BUZZER_LOW) return quick_note ? 25u : 50u;
  return level == MICBAND_BUZZER_ON ? (quick_note ? 50u : 100u) : 0u;
}

/* Board-calibration starting points at the unchanged 4 kHz carrier.
 * Note: electrical duty is not perceived loudness. Measure/listen on the
 * actual enclosed board before accepting the 50% and 25% acoustic targets. */
#define MICBAND_BUZZER_HALF_DUTY_PERMILLE 125u
#define MICBAND_BUZZER_QUARTER_DUTY_PERMILLE 31u
static inline uint32_t micband_buzzer_target_pulse_ns(uint32_t period, uint32_t target) {
  const uint32_t duty = target == 100u ? 500u :
      target == 50u ? MICBAND_BUZZER_HALF_DUTY_PERMILLE :
      target == 25u ? MICBAND_BUZZER_QUARTER_DUTY_PERMILLE : 0u;
  return (uint32_t)(((uint64_t)period * duty) / 1000u);
}
static inline uint32_t micband_buzzer_pulse_ns(uint32_t period, uint32_t level) {
  return micband_buzzer_target_pulse_ns(period, micband_buzzer_target_percent(level, false));
}
