#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace micband_ota {
inline bool parse_u32(const char *json, const char *key, uint32_t *out) {
  char quoted[40];
  const int count = snprintf(quoted, sizeof(quoted), "\"%s\"", key);
  if (!json || !out || count <= 0 || count >= (int)sizeof(quoted)) return false;
  const char *p = strstr(json, quoted);
  if (!p || strstr(p + count, quoted)) return false;
  p += count;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
  if (*p++ != ':') return false;
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
  uint32_t value = 0;
  if (*p < '0' || *p > '9') return false;
  do {
    const uint32_t digit = (uint32_t)(*p++ - '0');
    if (value > (UINT32_MAX - digit) / 10u) return false;
    value = value * 10u + digit;
  } while (*p >= '0' && *p <= '9');
  while (*p == ' ' || *p == '\t' || *p == '\r' || *p == '\n') ++p;
  if (*p != ',' && *p != '}') return false;
  *out = value;
  return true;
}
constexpr uint32_t kIdleMs = 120000u;
constexpr uint32_t kLegacyMs = 300000u;
constexpr uint32_t kAbsoluteMs = 1800000u;
enum Phase { idle, armed, receiving, installing };
struct Peer { uint8_t address[6]; uint8_t type; bool valid; };
struct Package { uint32_t length, packets, crc; };
struct Session {
  Phase phase;
  Peer peer;
  Package package;
  bool legacy;
  uint32_t started_ms, progress_ms, completed;
};
inline void clear(Session *s) { memset(s, 0, sizeof(*s)); }
inline bool same_peer(const Peer &a, const Peer &b) {
  return a.valid && b.valid && a.type == b.type && memcmp(a.address, b.address, 6) == 0;
}
inline bool same_package(const Package &a, const Package &b) {
  return a.length == b.length && a.packets == b.packets && a.crc == b.crc;
}
inline bool valid_package(const Package &p) {
  return p.length != 0 && p.packets == 1u + (p.length - 1u) / 2048u;
}
inline bool active(Session *s, uint32_t now) {
  if (s->phase == idle) return false;
  if ((s->legacy && now - s->started_ms >= kLegacyMs) ||
      (!s->legacy && (now - s->started_ms >= kAbsoluteMs ||
                     now - s->progress_ms >= kIdleMs))) {
    clear(s); return false;
  }
  return true;
}
inline bool arm(Session *s, const Peer &peer, const Package &package,
                 bool authenticated, bool legacy, uint32_t now) {
  if (!authenticated || !peer.valid || (!legacy && !valid_package(package))) return false;
  if (active(s, now)) {
    // Re-authenticated retry of the same transfer preserves progress/deadlines.
    return (s->phase == armed || s->phase == receiving) &&
           s->legacy == legacy && same_peer(s->peer, peer) &&
           (legacy || same_package(s->package, package));
  }
  clear(s); s->phase = armed; s->peer = peer; s->package = package;
  s->legacy = legacy; s->started_ms = s->progress_ms = now;
  return true;
}
inline bool allowed(Session *s, const Peer &peer, const Package &package, uint32_t now) {
  return active(s, now) && s->phase == receiving && same_peer(s->peer, peer) &&
         same_package(s->package, package);
}
inline bool start(Session *s, const Peer &peer, const Package &package,
                   uint32_t completed, uint32_t now) {
  if (!active(s, now) || !same_peer(s->peer, peer) || !valid_package(package) ||
      completed > package.packets) return false;
  if (s->phase == receiving)
    return same_package(s->package, package) && completed == s->completed;
  if (s->phase != armed || (!s->legacy && !same_package(s->package, package))) return false;
  s->package = package; s->phase = receiving; s->completed = completed;
  s->progress_ms = now;
  return true;
}
inline bool progress(Session *s, const Peer &peer, const Package &package,
                      uint32_t completed, uint32_t now) {
  if (!allowed(s, peer, package, now) || completed != s->completed + 1u ||
      completed > package.packets) return false;
  s->completed = completed; s->progress_ms = now; return true;
}
inline bool install_allowed(Session *s, const Peer &peer, uint32_t now) {
  return active(s, now) && s->phase == receiving && same_peer(s->peer, peer) &&
         s->completed == s->package.packets;
}
inline void finish(Session *s, bool success, uint32_t now) {
  if (success && active(s, now) && s->phase == receiving &&
      s->completed == s->package.packets) {
    s->phase = installing; s->progress_ms = now;
  } else clear(s);
}
} // namespace micband_ota
