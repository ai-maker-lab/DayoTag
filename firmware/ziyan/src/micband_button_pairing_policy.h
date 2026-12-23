#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

namespace micband_policy {

constexpr uint32_t kButtonConfirmWindowMs = 30u * 1000u;
constexpr uint8_t kAckPersistMaxAttempts = 3u;

// The build supplies the version. Never infer support from a phone request.
inline bool v1_button_pairing(const char *version) {
  if (!version || strncmp(version, "1.", 2) != 0) return false;
  const char *p = version + 2;
  unsigned parts[2] = {};
  for (unsigned i = 0; i < 2; ++i) {
    if (*p < '0' || *p > '9') return false;
    do {
      const unsigned digit = static_cast<unsigned>(*p++ - '0');
      if (parts[i] > (UINT32_MAX - digit) / 10u) return false;
      parts[i] = parts[i] * 10u + digit;
    } while (*p >= '0' && *p <= '9');
    if (i == 0 && *p++ != '.') return false;
  }
  return !*p && (parts[0] > 15u || (parts[0] == 15u && parts[1] >= 46u));
}

enum class PairBeginResult {
  kStarted,
  kIdempotent,
  kBusy,
  kInvalidRequest,
};

struct ButtonPairingState {
  bool active;
  uint32_t conn_generation;
  uint32_t opened_at_ms;
  uint32_t deadline_ms;
  char request_id[37];
  bool completing;
  bool prompt_queued;
  bool ready_sent;
  bool retired;
  uint32_t retired_at_ms;
};

inline bool time_at_or_before(uint32_t value, uint32_t deadline) {
  return static_cast<int32_t>(deadline - value) >= 0;
}

inline bool canonical_uuid(const char *value) {
  if (!value || strlen(value) != 36u) return false;
  for (size_t i = 0; i < 36u; ++i) {
    if (i == 8u || i == 13u || i == 18u || i == 23u) {
      if (value[i] != '-') return false;
      continue;
    }
    const char c = value[i];
    if (!((c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') ||
          (c >= 'A' && c <= 'F'))) {
      return false;
    }
  }
  return true;
}

inline void pair_clear(ButtonPairingState *state) {
  if (state) memset(state, 0, sizeof(*state));
}

// A release still in the double-click classifier belongs to the old prompt.
// Keep no request identity after cancellation, only a short input fence.
inline void pair_retire(ButtonPairingState *state, uint32_t now_ms) {
  if (!state->active) return;
  pair_clear(state);
  state->retired = true;
  state->retired_at_ms = now_ms;
}

inline bool pair_expired(const ButtonPairingState &state, uint32_t now_ms) {
  return state.active && !time_at_or_before(now_ms, state.deadline_ms);
}

inline uint32_t pair_remaining_ms(const ButtonPairingState &state,
                                  uint32_t now_ms) {
  if (!state.active || pair_expired(state, now_ms)) return 0;
  return state.deadline_ms - now_ms;
}

inline PairBeginResult pair_begin(ButtonPairingState *state,
                                  const char *request_id,
                                  uint32_t conn_generation,
                                  uint32_t now_ms) {
  if (!state || !canonical_uuid(request_id) || conn_generation == 0u) {
    return PairBeginResult::kInvalidRequest;
  }
  if (state->completing) return PairBeginResult::kBusy;
  if (pair_expired(*state, now_ms)) pair_clear(state);
  if (state->active) {
    return state->conn_generation == conn_generation &&
                   strcmp(state->request_id, request_id) == 0
               ? PairBeginResult::kIdempotent
               : PairBeginResult::kBusy;
  }
  state->retired = false;
  state->prompt_queued = false;
  state->ready_sent = false;
  state->active = true;
  state->conn_generation = conn_generation;
  state->opened_at_ms = now_ms;
  state->deadline_ms = now_ms + kButtonConfirmWindowMs;
  memcpy(state->request_id, request_id, 37u);
  return PairBeginResult::kStarted;
}

inline bool same_button_request(const ButtonPairingState &state,
                                const ButtonPairingState &request) {
  return state.active && request.active &&
         state.conn_generation == request.conn_generation &&
         state.opened_at_ms == request.opened_at_ms &&
         strcmp(state.request_id, request.request_id) == 0;
}

inline bool pair_accept_click(const ButtonPairingState &state,
                              uint32_t conn_generation,
                              uint32_t physical_click_ms) {
  return state.active && state.conn_generation == conn_generation &&
         time_at_or_before(state.opened_at_ms, physical_click_ms) &&
         time_at_or_before(physical_click_ms, state.deadline_ms);
}

inline bool ack_persist_should_retry(uint8_t completed_attempts) {
  return completed_attempts < kAckPersistMaxAttempts;
}

inline bool file_identity_matches(const char *left_name,
                                  uint32_t left_size,
                                  uint32_t left_crc32,
                                  const char *right_name,
                                  uint32_t right_size,
                                  uint32_t right_crc32) {
  return left_name && right_name && left_size == right_size &&
         left_crc32 == right_crc32 && strcmp(left_name, right_name) == 0;
}

struct StorageCounts {
  uint32_t files;
  uint32_t unsynced;
  uint64_t bytes;
};

struct StorageSnapshot {
  StorageCounts counts;
  uint64_t identity_xor;
  uint64_t identity_sum;
  bool growing_present;
  uint32_t growing_sequence;
  uint64_t growing_bytes;
  char growing_name[64];
};

inline bool storage_clear_confirmed(bool snapshot_valid,
                                    uint32_t snapshot_generation,
                                    uint32_t request_generation,
                                    const char *snapshot_request_id,
                                    const char *request_id,
                                    const StorageSnapshot &snapshot,
                                    const StorageCounts &expected,
                                    const StorageSnapshot &current) {
  if (!snapshot_valid || snapshot_generation != request_generation ||
      !snapshot_request_id || !request_id ||
      strcmp(snapshot_request_id, request_id) != 0 ||
      snapshot.counts.files != expected.files ||
      snapshot.counts.unsynced != expected.unsynced ||
      snapshot.counts.bytes != expected.bytes ||
      current.counts.files != snapshot.counts.files ||
      current.counts.unsynced != snapshot.counts.unsynced ||
      current.identity_xor != snapshot.identity_xor ||
      current.identity_sum != snapshot.identity_sum ||
      current.growing_present != snapshot.growing_present) {
    return false;
  }
  if (!snapshot.growing_present) {
    return current.counts.bytes == snapshot.counts.bytes;
  }
  // A later segment can reuse the same hour name after reclamation.
  if (current.growing_sequence != snapshot.growing_sequence ||
      strcmp(current.growing_name, snapshot.growing_name) != 0 ||
      current.growing_bytes < snapshot.growing_bytes) {
    return false;
  }
  const uint64_t growth = current.growing_bytes - snapshot.growing_bytes;
  return current.counts.bytes >= snapshot.counts.bytes &&
         current.counts.bytes - snapshot.counts.bytes == growth;
}

struct BusinessUsabilityState {
  bool armed;
  bool warning_visible;
  bool unusable_timer_active;
  bool usable_timer_active;
  uint32_t unusable_since_ms;
  uint32_t usable_since_ms;
};

enum BusinessUsabilityAction {
  kBusinessNoAction = 0,
  kBusinessShowWarning = 1u << 0,
  kBusinessClearWarning = 1u << 1,
  kBusinessRearmed = 1u << 2,
};

inline void business_usability_reset(BusinessUsabilityState *state) {
  if (!state) return;
  memset(state, 0, sizeof(*state));
  state->armed = true;
}

inline uint32_t business_usability_tick(BusinessUsabilityState *state,
                                        bool usable,
                                        uint32_t now_ms) {
  if (!state) return kBusinessNoAction;
  uint32_t action = kBusinessNoAction;
  if (usable) {
    state->unusable_timer_active = false;
    if (!state->usable_timer_active) {
      state->usable_timer_active = true;
      state->usable_since_ms = now_ms;
    }
    const uint32_t stable_ms = now_ms - state->usable_since_ms;
    if (state->warning_visible && stable_ms >= 60u * 1000u) {
      state->warning_visible = false;
      state->armed = true;
      action |= kBusinessClearWarning | kBusinessRearmed;
    }
    return action;
  }

  state->usable_timer_active = false;
  if (!state->unusable_timer_active) {
    state->unusable_timer_active = true;
    state->unusable_since_ms = now_ms;
  }
  if (state->armed && now_ms - state->unusable_since_ms >= 120u * 1000u) {
    state->armed = false;
    state->warning_visible = true;
    action |= kBusinessShowWarning;
  }
  return action;
}

inline bool minute_in_window(uint16_t minute,
                             uint16_t start_minute,
                             uint16_t end_minute) {
  if (start_minute == end_minute || minute >= 1440u ||
      start_minute >= 1440u || end_minute >= 1440u) {
    return false;
  }
  return start_minute < end_minute
      ? minute >= start_minute && minute < end_minute
      : minute >= start_minute || minute < end_minute;
}

inline uint32_t seconds_until_window_end(uint32_t second_of_day,
                                         uint16_t end_minute) {
  const uint32_t end_second = static_cast<uint32_t>(end_minute) * 60u;
  return end_second > second_of_day
      ? end_second - second_of_day
      : 86400u - second_of_day + end_second;
}

}  // namespace micband_policy
