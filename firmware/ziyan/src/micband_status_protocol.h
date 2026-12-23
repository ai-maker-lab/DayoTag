#ifndef MICBAND_STATUS_PROTOCOL_H
#define MICBAND_STATUS_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "micband_protocol_common.h"

namespace micband_status {

using micband_protocol::kPayloadMax;
using micband_protocol::kBufferSize;
using micband_protocol::formatted;
using micband_protocol::json_bool;

inline bool format_status_identity(char *out, size_t capacity,
                                   const char *fw_version, unsigned hw) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"device_status\",\"fw_version\":\"%s\",\"hw\":%u,"
      "\"battery_available\":false}",
      fw_version, hw);
  return formatted(written, capacity);
}

inline bool format_status_unavailable(char *out, size_t capacity,
                                      const char *fw_version, unsigned hw,
                                      uint32_t rec_gap_ms) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"device_status\",\"fw_version\":\"%s\",\"hw\":%u,"
      "\"battery_available\":false,\"rec_gap_ms\":%lu}",
      fw_version, hw, static_cast<unsigned long>(rec_gap_ms));
  return formatted(written, capacity);
}

inline bool format_status_battery(char *out, size_t capacity,
                                  const char *fw_version, unsigned hw,
                                  uint8_t percent, uint16_t millivolt,
                                  uint32_t runtime_hours, bool charging,
                                  uint32_t rec_gap_ms) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"device_status\",\"fw_version\":\"%s\",\"hw\":%u,"
      "\"battery_available\":true,\"battery_percent\":%u,\"battery_mv\":%u,"
      "\"runtime_hours\":%lu,\"charging\":%s,\"rec_gap_ms\":%lu}",
      fw_version, hw, static_cast<unsigned>(percent),
      static_cast<unsigned>(millivolt), static_cast<unsigned long>(runtime_hours),
      json_bool(charging), static_cast<unsigned long>(rec_gap_ms));
  return formatted(written, capacity);
}

inline bool format_features(char *out, size_t capacity, const char *caps_json) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"device_features\",\"protocol_version\":2,\"caps\":%s}",
      caps_json);
  return formatted(written, capacity);
}

inline bool format_settings(char *out, size_t capacity, bool night_enabled,
                            uint16_t start_minute, uint16_t end_minute,
                            bool vad_gate, uint32_t idea_seconds,
                            int buzzer_level = -1, bool record_mark = false) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"device_settings\",\"night_enabled\":%s,"
      "\"start_minute\":%u,\"end_minute\":%u,\"vad_gate\":%d,\"idea_s\":%lu,\"buzzer_level\":%d%s}",
      json_bool(night_enabled), static_cast<unsigned>(start_minute),
      static_cast<unsigned>(end_minute), vad_gate ? 1 : 0,
      static_cast<unsigned long>(idea_seconds), buzzer_level, record_mark ? ",\"record_mark\":true" : "");
  return formatted(written, capacity);
}

inline bool format_diag(char *out, size_t capacity, const char *charge_state,
                        uint32_t charge_cc, bool charge_ovp, uint32_t hold_s,
                        uint32_t uptime_s, bool ble_ready, bool authenticated,
                        uint32_t conn_generation) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"device_diag\",\"chg_hw\":\"%.8s\",\"chg_cc\":%lu,"
      "\"chg_ovp\":%d,\"hold_s\":%lu,\"up_s\":%lu,\"ble_ready\":%s,"
      "\"auth\":%s,\"conn_gen\":%lu}",
      charge_state ? charge_state : "?", static_cast<unsigned long>(charge_cc),
      charge_ovp ? 1 : 0, static_cast<unsigned long>(hold_s),
      static_cast<unsigned long>(uptime_s), json_bool(ble_ready),
      json_bool(authenticated), static_cast<unsigned long>(conn_generation));
  return formatted(written, capacity);
}

}  // namespace micband_status

#endif  // MICBAND_STATUS_PROTOCOL_H
