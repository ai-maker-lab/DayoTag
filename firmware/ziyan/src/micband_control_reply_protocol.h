#ifndef MICBAND_CONTROL_REPLY_PROTOCOL_H
#define MICBAND_CONTROL_REPLY_PROTOCOL_H

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "micband_protocol_common.h"

namespace micband_reply {

using micband_protocol::kPayloadMax;
using micband_protocol::kBufferSize;
using micband_protocol::formatted;
using micband_protocol::json_bool;

constexpr uint8_t kDeliveryRetryMax = 24;
constexpr uint32_t kDeliveryDeadlineMs = 3000u;
constexpr uint32_t kDeliveryRetryMs = 50u;

struct PendingDelivery {
  uint32_t generation;
  uint32_t deadline_ms;
  uint32_t next_try_ms;
  uint8_t attempts;
  bool requires_auth;
};

enum class DeliveryAction : uint8_t {
  kWait,
  kTry,
  kDrop,
};

inline PendingDelivery delivery_begin(uint32_t generation, uint32_t now_ms,
                                      bool requires_auth) {
  PendingDelivery pending = {};
  pending.generation = generation;
  pending.deadline_ms = now_ms + kDeliveryDeadlineMs;
  pending.next_try_ms = now_ms;
  pending.requires_auth = requires_auth;
  return pending;
}

inline DeliveryAction delivery_action(const PendingDelivery &pending,
                                      uint32_t now_ms, bool connected,
                                      uint32_t current_generation,
                                      bool authenticated) {
  if (pending.generation == 0u || !connected ||
      current_generation != pending.generation) {
    return DeliveryAction::kDrop;
  }
  if (pending.attempts >= kDeliveryRetryMax ||
      static_cast<int32_t>(now_ms - pending.deadline_ms) > 0) {
    return DeliveryAction::kDrop;
  }
  if (pending.requires_auth && !authenticated) return DeliveryAction::kWait;
  if (static_cast<int32_t>(now_ms - pending.next_try_ms) < 0)
    return DeliveryAction::kWait;
  return DeliveryAction::kTry;
}

inline void delivery_note_busy(PendingDelivery *pending, uint32_t now_ms) {
  if (!pending) return;
  if (pending->attempts < UINT8_MAX) pending->attempts += 1u;
  pending->next_try_ms = now_ms + kDeliveryRetryMs;
}

inline bool format_request_result(char *out, size_t capacity,
                                  const char *type, const char *request_id,
                                  const char *status) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"%s\",\"request_id\":\"%s\",\"status\":\"%s\"}",
      type ? type : "request_result", request_id ? request_id : "",
      status ? status : "invalid");
  return formatted(written, capacity);
}

// An empty name means nothing new to seal. Legacy clients still read status.
inline bool format_sync_now_result(char *out, size_t capacity, const char *request_id,
                                   const char *name, uint32_t size, uint32_t crc32) {
  const int written = snprintf(out, capacity,
      "{\"type\":\"sync_now_result\",\"request_id\":\"%s\",\"status\":\"ok\","
      "\"name\":\"%s\",\"size\":%lu,\"crc32\":%lu}", request_id, name,
      static_cast<unsigned long>(size), static_cast<unsigned long>(crc32));
  return formatted(written, capacity);
}

inline bool format_sync_now_done(char *out, size_t capacity, const char *request_id,
                                 const char *status, uint32_t files) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"sync_now_done\",\"request_id\":\"%s\",\"status\":\"%s\",\"files\":%lu}",
      request_id, status, static_cast<unsigned long>(files));
  return formatted(written, capacity);
}

inline bool format_ack_persist_failed(char *out, size_t capacity,
                                      const char *file_id, uint32_t size,
                                      uint32_t crc32, bool skipped) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"ack_persist_failed\",\"fileId\":\"%s\","
      "\"size\":%lu,\"crc32\":%lu,\"attempts\":3,\"skip\":%s}",
      file_id ? file_id : "", static_cast<unsigned long>(size),
      static_cast<unsigned long>(crc32), json_bool(skipped));
  return formatted(written, capacity);
}

inline bool format_storage_info(char *out, size_t capacity,
                                const char *request_id, uint32_t files,
                                uint32_t unsynced, uint64_t bytes) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"storage_info_result\",\"request_id\":\"%s\","
      "\"status\":\"ok\",\"files\":%lu,\"unsynced\":%lu,\"bytes\":%llu}",
      request_id ? request_id : "", static_cast<unsigned long>(files),
      static_cast<unsigned long>(unsynced),
      static_cast<unsigned long long>(bytes));
  return formatted(written, capacity);
}

inline bool format_storage_confirm_required(char *out, size_t capacity,
                                            const char *request_id,
                                            uint32_t files,
                                            uint32_t unsynced,
                                            uint64_t bytes) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"storage_clear_result\",\"request_id\":\"%s\","
      "\"status\":\"confirm_required\",\"files\":%lu,\"unsynced\":%lu,"
      "\"bytes\":%llu}",
      request_id ? request_id : "", static_cast<unsigned long>(files),
      static_cast<unsigned long>(unsynced),
      static_cast<unsigned long long>(bytes));
  return formatted(written, capacity);
}

inline bool format_storage_clear_final(char *out, size_t capacity,
                                       const char *request_id,
                                       const char *status, uint32_t deleted,
                                       uint32_t failed, bool resumed) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"storage_clear_result\",\"request_id\":\"%s\","
      "\"status\":\"%s\",\"deleted\":%lu,\"failed\":%lu,"
      "\"recording_resumed\":%s}",
      request_id ? request_id : "", status ? status : "failed",
      static_cast<unsigned long>(deleted),
      static_cast<unsigned long>(failed), json_bool(resumed));
  return formatted(written, capacity);
}

inline bool format_pair_ready(char *out, size_t capacity,
                              const char *request_id, uint32_t confirm_ms) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"pair_ready\",\"method\":\"button_confirm\","
      "\"request_id\":\"%s\",\"confirm_ms\":%lu}",
      request_id ? request_id : "", static_cast<unsigned long>(confirm_ms));
  return formatted(written, capacity);
}

inline bool format_pair_success(char *out, size_t capacity,
                                const char *method, const char *request_id,
                                const char *token) {
  const int written = method && method[0] && request_id && request_id[0]
      ? snprintf(out, capacity,
                 "{\"type\":\"pair_result\",\"status\":\"ok\","
                 "\"method\":\"%s\",\"request_id\":\"%s\",\"token\":\"%s\"}",
                 method, request_id, token ? token : "")
      : snprintf(out, capacity,
                 "{\"type\":\"pair_result\",\"status\":\"ok\","
                 "\"token\":\"%s\"}", token ? token : "");
  return formatted(written, capacity);
}

inline bool format_pair_cancelled(char *out, size_t capacity,
                                  const char *request_id) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"pair_result\",\"status\":\"cancelled\","
      "\"method\":\"button_confirm\",\"request_id\":\"%s\"}",
      request_id ? request_id : "");
  return formatted(written, capacity);
}

inline bool format_night_result(char *out, size_t capacity,
                                const char *request_id, const char *status,
                                bool enabled, uint16_t start_minute,
                                uint16_t end_minute) {
  const int written = snprintf(
      out, capacity,
      "{\"type\":\"night_shutdown_result\",\"request_id\":\"%s\","
      "\"status\":\"%s\",\"enabled\":%s,\"start_minute\":%u,"
      "\"end_minute\":%u}",
      request_id ? request_id : "", status ? status : "store_error",
      json_bool(enabled), static_cast<unsigned>(start_minute),
      static_cast<unsigned>(end_minute));
  return formatted(written, capacity);
}

}  // namespace micband_reply

#endif  // MICBAND_CONTROL_REPLY_PROTOCOL_H
