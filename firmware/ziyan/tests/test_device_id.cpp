// c++ -std=c++17 firmware/ziyan/tests/test_device_id.cpp -o test_device_id
#include "../src/micband_device_id.h"
#include <array>
#include <cassert>
#include <cstdio>
#include <cstring>

struct Store {
  MicbandDeviceIdRecord slots[2] = {};
  MicbandDeviceIdReadResult present[2] = {MICBAND_DEVICE_ID_MISSING,
                                        MICBAND_DEVICE_ID_MISSING};
  bool uid_ok = true, ble_ok = true, random_ok = true;
  bool write_ok[2] = {true, true}, corrupt_readback = false;
  bool synced[2] = {};
  uint8_t uid[6] = {1, 2, 3, 4, 0xb5, 0x87};
  uint8_t ble[6] = {2, 4, 6, 8, 0x9a, 0xbc};
  uint8_t random[2] = {0x12, 0x34};
  size_t ble_len = 6;
  unsigned reads = 0, writes = 0, uid_reads = 0, ble_reads = 0, random_reads = 0;
};

static MicbandDeviceIdReadResult read_slot(void *context, unsigned slot,
                                         MicbandDeviceIdRecord *record) {
  Store &s = *(Store *)context;
  ++s.reads;
  *record = s.slots[slot];
  if (s.corrupt_readback && s.writes) record->crc32 ^= 1;
  return s.present[slot];
}
static bool write_slot(void *context, unsigned slot, const MicbandDeviceIdRecord *record) {
  Store &s = *(Store *)context;
  ++s.writes;
  // Deliberately leave readable bytes on sync/close failure, as a real FS can.
  s.slots[slot] = *record;
  s.present[slot] = MICBAND_DEVICE_ID_READ;
  s.synced[slot] = s.write_ok[slot];
  return s.write_ok[slot];
}
static bool uid(void *context, uint8_t out[6]) {
  Store &s = *(Store *)context;
  ++s.uid_reads;
  memcpy(out, s.uid, 6);
  return s.uid_ok;
}
static bool ble(void *context, uint8_t out[6], size_t *length) {
  Store &s = *(Store *)context;
  ++s.ble_reads;
  memcpy(out, s.ble, 6);
  *length = s.ble_len;
  return s.ble_ok;
}
static bool random_bytes(void *context, uint8_t out[2]) {
  Store &s = *(Store *)context;
  ++s.random_reads;
  memcpy(out, s.random, 2);
  return s.random_ok;
}
static MicbandDeviceIdIo io(Store &s) {
  return {&s, read_slot, write_slot, uid, ble, random_bytes};
}
static void consistent(const MicbandDeviceIdState &state, const char *expected) {
  char suffix[8], name[32], expected_name[32];
  micband_device_id_format(&state, suffix, sizeof(suffix), name, sizeof(name), "Micband");
  snprintf(expected_name, sizeof(expected_name), "Micband-%s", expected);
  assert(strcmp(suffix, expected) == 0);
  assert(strcmp(name, expected_name) == 0);
}

int main() {
  {
    Store s; auto ops = io(s); MicbandDeviceIdState state = {};
    assert(micband_device_id_resolve(&state, &ops, false, 0));
    consistent(state, "B587");
    assert(s.writes == 0 && s.random_reads == 0 && s.ble_reads == 0);
    const unsigned reads = s.reads;
    for (int i = 0; i < 100; ++i) assert(micband_device_id_resolve(&state, &ops, true, i));
    assert(s.reads == reads); // Resolve/publish once, not once per refresh/Repair.
  }
  {
    Store s; s.uid_ok = false; auto ops = io(s); MicbandDeviceIdState state = {};
    assert(!micband_device_id_resolve(&state, &ops, false, 0));
    assert(s.writes == 0 && s.ble_reads == 0 && state.attempts == 0);
    assert(micband_device_id_resolve(&state, &ops, true, 0));
    consistent(state, "9ABC");
    assert(s.writes == 2 && s.synced[0] && s.synced[1]);
    // Reboot after UID format becomes readable must retain the saved selector.
    s.uid_ok = true; MicbandDeviceIdState reboot = {};
    assert(micband_device_id_resolve(&reboot, &ops, false, 0));
    consistent(reboot, "9ABC");
    assert(s.writes == 2);
  }
  for (unsigned broken = 0; broken < 2; ++broken) {
    Store s; auto ops = io(s); MicbandDeviceIdState state = {};
    micband_device_id_record_build(&s.slots[1 - broken], 0xbeef);
    s.present[1 - broken] = MICBAND_DEVICE_ID_READ;
    s.present[broken] = MICBAND_DEVICE_ID_IO_ERROR;
    assert(micband_device_id_resolve(&state, &ops, true, 0));
    consistent(state, "BEEF");
    assert(s.writes == 0 && s.uid_reads == 0);
  }
  {
    Store s; s.present[0] = MICBAND_DEVICE_ID_IO_ERROR;
    auto ops = io(s); MicbandDeviceIdState state = {};
    for (unsigned i = 0; i < 6; ++i)
      assert(!micband_device_id_resolve(&state, &ops, true, 5000u * i));
    const unsigned reads = s.reads;
    assert(!micband_device_id_resolve(&state, &ops, true, 100000));
    assert(s.reads == reads && s.writes == 0 && s.uid_reads == 0);
  }
  for (size_t short_length = 0; short_length < 6; ++short_length) {
    Store s; s.uid_ok = false; s.ble_len = short_length;
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(micband_device_id_resolve(&state, &ops, true, 0));
    consistent(state, "1234");
    assert(s.random_reads == 1);
  }
  const std::array<std::array<uint8_t, 6>, 4> invalid = {{
    {0, 0, 0, 0, 0, 0}, {255, 255, 255, 255, 255, 255},
    {0x12, 0x34, 0x56, 0x78, 0xab, 0xcd}, {1, 0x23, 0x45, 0x67, 0x89, 0xab}
  }};
  for (const auto &address : invalid) {
    Store s; s.uid_ok = false; memcpy(s.ble, address.data(), 6);
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(micband_device_id_resolve(&state, &ops, true, 0));
    consistent(state, "1234");
  }
  for (bool all_ff : {false, true}) {
    Store s; memset(s.uid, all_ff ? 255 : 0, 6);
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(micband_device_id_resolve(&state, &ops, true, 0));
    consistent(state, "9ABC");
  }
  {
    Store s; s.uid_ok = s.ble_ok = false; s.write_ok[0] = s.write_ok[1] = false;
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(!micband_device_id_resolve(&state, &ops, true, 0));
    assert(!state.resolved && s.random_reads == 1 && s.writes == 2);
    assert(!micband_device_id_resolve(&state, &ops, true, 4999));
    assert(s.writes == 2);
    // Readable cache left by failed fsync is not sufficient to adopt the ID.
    assert(!micband_device_id_resolve(&state, &ops, true, 5000));
    assert(s.writes == 4 && s.random_reads == 1 && !state.resolved);
    s.write_ok[1] = true;
    assert(micband_device_id_resolve(&state, &ops, true, 10000));
    consistent(state, "1234");
    assert(s.random_reads == 1 && s.synced[1]);
  }
  {
    Store s; s.uid_ok = s.ble_ok = false; s.write_ok[0] = s.write_ok[1] = false;
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(!micband_device_id_resolve(&state, &ops, true, 0));
    s.present[0] = MICBAND_DEVICE_ID_IO_ERROR; s.write_ok[1] = true;
    assert(micband_device_id_resolve(&state, &ops, true, 5000));
    consistent(state, "1234"); // Re-sync matching slot despite peer-slot error.
    assert(s.writes == 3 && s.random_reads == 1);
  }
  {
    Store s; s.uid_ok = false; s.corrupt_readback = true;
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(!micband_device_id_resolve(&state, &ops, true, UINT32_MAX - 2499u));
    assert(!micband_device_id_resolve(&state, &ops, true, 2499u));
    assert(s.writes == 2);
    s.corrupt_readback = false;
    assert(micband_device_id_resolve(&state, &ops, true, 2500u));
    consistent(state, "9ABC");
  }
  {
    Store s; s.uid_ok = s.ble_ok = s.random_ok = false;
    auto ops = io(s); MicbandDeviceIdState state = {};
    assert(!micband_device_id_resolve(&state, &ops, true, 0));
    assert(s.writes == 0);
    char suffix[8], name[32];
    micband_device_id_format(&state, suffix, sizeof(suffix), name, sizeof(name), nullptr);
    assert(strcmp(suffix, "----") == 0 && strcmp(name, "Micband") == 0);
  }
  {
    Store s; auto ops = io(s); MicbandDeviceIdState state = {};
    micband_device_id_record_build(&s.slots[0], 0x1111);
    s.slots[0].code ^= 1; s.present[0] = MICBAND_DEVICE_ID_READ;
    assert(micband_device_id_resolve(&state, &ops, true, 0));
    consistent(state, "B587");
    // All 16-bit display codes, including 0000/, are valid non-auth labels.
    for (unsigned v = 0; v <= 0xffffu; ++v) {
      MicbandDeviceIdRecord r; micband_device_id_record_build(&r, (uint16_t)v);
      assert(micband_device_id_record_valid(&r));
    }
  }
  puts("device ID policy tests passed (UID/persistence/NVDS/retry/format)");
}
