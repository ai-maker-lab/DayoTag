#ifndef MICBAND_PROTOCOL_COMMON_H
#define MICBAND_PROTOCOL_COMMON_H

#include <stddef.h>

namespace micband_protocol {

/* Status and control notifications must fit ATT MTU 185 minus 3 bytes.
 * The trailing NUL only occupies space in the local buffer. */
constexpr size_t kPayloadMax = 182;
constexpr size_t kBufferSize = kPayloadMax + 1;

inline bool formatted(int written, size_t capacity) {
  return written > 0 && static_cast<size_t>(written) < capacity &&
         static_cast<size_t>(written) <= kPayloadMax;
}

inline const char *json_bool(bool value) { return value ? "true" : "false"; }

}  // namespace micband_protocol

#endif  // MICBAND_PROTOCOL_COMMON_H
