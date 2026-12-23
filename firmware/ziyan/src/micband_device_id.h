#pragma once

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include "micband_night_config.h"

/* A visual selector only: never a MAC, authentication token or unique key. */
#define MICBAND_DEVICE_ID_DIRECTORY "/micband-config"
#define MICBAND_DEVICE_ID_SLOT_A MICBAND_DEVICE_ID_DIRECTORY "/device-id0"
#define MICBAND_DEVICE_ID_SLOT_B MICBAND_DEVICE_ID_DIRECTORY "/device-id1"
#define MICBAND_DEVICE_ID_MAX_ATTEMPTS 6u
#define MICBAND_DEVICE_ID_RETRY_MS 5000u

typedef struct {
  uint32_t magic;
  uint16_t code;
  uint16_t reserved;
  uint32_t crc32;
} MicbandDeviceIdRecord;

typedef enum {
  MICBAND_DEVICE_ID_IO_ERROR = -1,
  MICBAND_DEVICE_ID_MISSING = 0,
  MICBAND_DEVICE_ID_READ = 1,
  MICBAND_DEVICE_ID_INVALID = 2,
} MicbandDeviceIdReadResult;

typedef struct {
  void *context;
  MicbandDeviceIdReadResult (*read)(void *, unsigned, MicbandDeviceIdRecord *);
  bool (*write_synced)(void *, unsigned, const MicbandDeviceIdRecord *);
  bool (*uid_address)(void *, uint8_t[6]);
  bool (*ble_address)(void *, uint8_t[6], size_t *);
  bool (*random_bytes)(void *, uint8_t[2]);
} MicbandDeviceIdIo;

typedef struct {
  bool resolved;
  bool candidate_ready;
  uint16_t code;
  uint8_t attempts;
  uint32_t last_attempt_ms;
  uint8_t source; /* 1=original UID, 2=persisted BLE fallback, 3=random fallback */
} MicbandDeviceIdState;

static inline bool micband_device_id_record_valid(const MicbandDeviceIdRecord *r) {
  return r && r->magic == 0x3144494du && r->reserved == 0u &&
      r->crc32 == micband_night_config_crc32(r, offsetof(MicbandDeviceIdRecord, crc32));
}

static inline void micband_device_id_record_build(MicbandDeviceIdRecord *r,
                                                 uint16_t code) {
  memset(r, 0, sizeof(*r));
  r->magic = 0x3144494du; /* MID1 */
  r->code = code;
  r->crc32 = micband_night_config_crc32(r, offsetof(MicbandDeviceIdRecord, crc32));
}

static inline bool micband_device_id_address_valid(const uint8_t *address,
                                                  size_t length,
                                                  bool reject_sdk_defaults) {
  static const uint8_t zero[6] = {0};
  static const uint8_t erased[6] = {255, 255, 255, 255, 255, 255};
  static const uint8_t sdk_default[6] = {0x12, 0x34, 0x56, 0x78, 0xab, 0xcd};
  static const uint8_t sdk_alt_default[6] = {1, 0x23, 0x45, 0x67, 0x89, 0xab};
  return address && length == 6u && memcmp(address, zero, 6u) != 0 &&
      memcmp(address, erased, 6u) != 0 &&
      (!reject_sdk_defaults ||
       (memcmp(address, sdk_default, 6u) != 0 &&
        memcmp(address, sdk_alt_default, 6u) != 0));
}

static inline bool micband_device_id_retry_due(const MicbandDeviceIdState *state,
                                              uint32_t now_ms) {
  return !state->resolved && state->attempts < MICBAND_DEVICE_ID_MAX_ATTEMPTS &&
      (state->attempts == 0u ||
       (uint32_t)(now_ms - state->last_attempt_ms) >= MICBAND_DEVICE_ID_RETRY_MS);
}

static inline bool micband_device_id_save_verified(const MicbandDeviceIdIo *io,
                                                   unsigned slot,
                                                   const MicbandDeviceIdRecord *candidate) {
  if (!io->write_synced(io->context, slot, candidate)) return false;
  MicbandDeviceIdRecord readback;
  memset(&readback, 0, sizeof(readback));
  return io->read(io->context, slot, &readback) == MICBAND_DEVICE_ID_READ &&
      micband_device_id_record_valid(&readback) &&
      memcmp(candidate, &readback, sizeof(readback)) == 0;
}

/* Only call when the filesystem is mounted. Early boot may restore/read UID,
 * but cannot invent a fallback before BLE has finished loading its identity. */
static inline bool micband_device_id_resolve(MicbandDeviceIdState *state,
                                            const MicbandDeviceIdIo *io,
                                            bool ble_ready, uint32_t now_ms) {
  if (state->resolved) return true;
  if (ble_ready) {
    if (!micband_device_id_retry_due(state, now_ms)) return false;
    state->attempts++;
    state->last_attempt_ms = now_ms;
  }
  MicbandDeviceIdRecord records[2];
  memset(records, 0, sizeof(records));
  MicbandDeviceIdReadResult reads[2];
  for (unsigned i = 0; i < 2u; ++i) reads[i] = io->read(io->context, i, &records[i]);
  bool retry_existing = false;
  for (unsigned i = 0; i < 2u; ++i) {
    if (reads[i] == MICBAND_DEVICE_ID_READ && micband_device_id_record_valid(&records[i])) {
      if (!state->candidate_ready) {
        state->code = records[i].code;
        state->resolved = true;
        state->source = 2u;
        return true;
      }
      if (ble_ready && records[i].code == state->code) {
        retry_existing = true;
        /* One matching slot can recover even if the other has an I/O error.
         * Re-sync (without truncating) before accepting previously failed I/O. */
        if (micband_device_id_save_verified(io, i, &records[i])) {
          state->resolved = true;
          return true;
        }
      }
    }
  }
  if (retry_existing) return false;
  /* A failed read is not absence: never replace an identity we could not read. */
  if (reads[0] == MICBAND_DEVICE_ID_IO_ERROR || reads[1] == MICBAND_DEVICE_ID_IO_ERROR)
    return false;
  if (!state->candidate_ready) {
    uint8_t address[6] = {0};
    if (io->uid_address(io->context, address) &&
        micband_device_id_address_valid(address, sizeof(address), false)) {
      state->code = ((uint16_t)address[4] << 8) | address[5];
      state->resolved = true;
      state->source = 1u;
      return true;
    }
    if (!ble_ready) return false;
    size_t address_len = 0;
    memset(address, 0, sizeof(address));
    if (io->ble_address(io->context, address, &address_len) &&
        micband_device_id_address_valid(address, address_len, true)) {
      state->code = ((uint16_t)address[4] << 8) | address[5];
      state->source = 2u;
    } else {
      uint8_t random[2];
      if (!io->random_bytes(io->context, random)) return false;
      state->code = ((uint16_t)random[0] << 8) | random[1];
      state->source = 3u;
    }
    state->candidate_ready = true;
  }
  if (!ble_ready) return false;
  MicbandDeviceIdRecord candidate;
  micband_device_id_record_build(&candidate, state->code);
  bool verified = false;
  for (unsigned i = 0; i < 2u; ++i) {
    if (micband_device_id_save_verified(io, i, &candidate)) verified = true;
  }
  state->resolved = verified;
  return verified;
}

static inline void micband_device_id_format(const MicbandDeviceIdState *state,
                                           char *suffix, size_t suffix_size,
                                           char *name, size_t name_size,
                                           const char *base_name) {
  const char *base = base_name && base_name[0] ? base_name : "Micband";
  if (suffix && suffix_size) {
    if (state->resolved) snprintf(suffix, suffix_size, "%04X", (unsigned)state->code);
    else snprintf(suffix, suffix_size, "----");
  }
  if (name && name_size) {
    if (state->resolved) snprintf(name, name_size, "%s-%04X", base, (unsigned)state->code);
    else snprintf(name, name_size, "%s", base);
  }
}
