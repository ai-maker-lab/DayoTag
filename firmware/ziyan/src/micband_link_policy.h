#pragma once

#include <stdbool.h>
#include <stdint.h>

// Interval units are 1.25 ms. Supervision timeout units are 10 ms.
#define MICBAND_BLE_FAST_INTERVAL_UNITS 6
#define MICBAND_BLE_SUPERVISION_TIMEOUT_UNITS 500
#define MICBAND_BLE_SLOW_INTERVAL_MIN_UNITS 24
#define MICBAND_BLE_SLOW_INTERVAL_MAX_UNITS 40
#define MICBAND_BLE_SLOW_LATENCY 4
#define MICBAND_LINK_MAX_ATTEMPTS 4u
#define MICBAND_LINK_RESPONSE_MS 3000u

typedef struct {
  bool fast;
  bool in_flight;
  bool sent;
  uint8_t attempts;
  uint32_t sent_ms;
} MicbandLinkPolicy;

static inline bool micband_link_matches(bool fast, uint16_t interval, uint16_t latency) {
  if (fast) return interval == MICBAND_BLE_FAST_INTERVAL_UNITS && latency == 0;
  return interval >= MICBAND_BLE_SLOW_INTERVAL_MIN_UNITS &&
         interval <= MICBAND_BLE_SLOW_INTERVAL_MAX_UNITS &&
         latency == MICBAND_BLE_SLOW_LATENCY;
}

// An accepted request is only a confirmation of submission. The controller
// publishes the negotiated values separately, possibly in the opposite order.
static inline void micband_link_applied(MicbandLinkPolicy *s, uint16_t interval,
                                        uint16_t latency) {
  s->in_flight = false;
  if (micband_link_matches(s->fast, interval, latency)) s->attempts = 0;
}

// Reserve a request under the caller's lock. One request at a time, including
// across target changes. Refusals and missing indications share the same budget.
static inline bool micband_link_request_due(MicbandLinkPolicy *s, bool fast,
                                            uint16_t interval, uint16_t latency,
                                            uint32_t now) {
  if (fast != s->fast) {
    s->fast = fast;
    s->attempts = 0;
  }
  const uint32_t age = now - s->sent_ms;
  if (s->in_flight && age < MICBAND_LINK_RESPONSE_MS) return false;
  s->in_flight = false;
  if (micband_link_matches(fast, interval, latency)) {
    s->attempts = 0;
    return false;
  }
  if (s->attempts >= MICBAND_LINK_MAX_ATTEMPTS) return false;
  const uint32_t delay = MICBAND_LINK_RESPONSE_MS << (s->attempts ? s->attempts - 1 : 0);
  if (s->sent && age < delay) return false;
  s->in_flight = s->sent = true;
  s->sent_ms = now;
  ++s->attempts;
  return true;
}
