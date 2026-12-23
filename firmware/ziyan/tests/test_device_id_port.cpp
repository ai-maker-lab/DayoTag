// Actual production POSIX/NVDS/publication adapters are extracted by the runner.
#include "../src/micband_device_id.h"
#include <cassert>
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <map>
#include <string>
#include <vector>
#define O_BINARY 0
#define RT_NULL nullptr
#define RT_EOK 0
#define RT_WAITING_FOREVER -1
#define MICBAND_DISPLAY_REASON_PAIRING (1u << 1)
#define MICBAND_DISPLAY_REASON_ID (1u << 7)
#define NVDS_STACK_TAG_BD_ADDRESS 1u
#define NVDS_OK 0u
#define SIBLES_ADV_NO_ERR 0u
#define LOG_W(...) ((void)0)
#define LOG_I(...) ((void)0)

static std::map<std::string, std::vector<uint8_t>> files;
struct Handle { std::string path; size_t at; };
static std::map<int, Handle> handles;
static int next_fd = 3, fail_open, fail_read, fail_write, fail_sync, fail_close, fail_mkdir;
static bool breaker, lock_ok = true;
static unsigned lock_depth, reads, writes, syncs;
static int mock_open(const char *path, int flags, int) {
  if (fail_open) { errno = fail_open; return -1; }
  if ((flags & O_CREAT) && !files.count(path)) files[path] = {};
  if (flags & O_TRUNC) files[path].clear();
  if (!files.count(path)) { errno = -ENOENT; return -1; }
  const int fd = next_fd++; handles[fd] = {path, 0}; return fd;
}
static int mock_read(int fd, void *out, size_t len) {
  ++reads;
  if (fail_read) { errno = EIO; return -1; }
  auto &h = handles.at(fd); auto &f = files.at(h.path);
  const size_t n = std::min(len, f.size() - h.at);
  if (n) memcpy(out, f.data() + h.at, n);
  h.at += n; return (int)n;
}
static int mock_write(int fd, const void *data, size_t len) {
  ++writes;
  if (fail_write) return (int)len - 1;
  auto &f = files[handles.at(fd).path];
  f.assign((const uint8_t *)data, (const uint8_t *)data + len); return (int)len;
}
static int mock_sync(int) { ++syncs; return fail_sync ? -1 : 0; }
static int mock_close(int fd) { handles.erase(fd); errno = EINVAL; return fail_close ? -1 : 0; }
static int mock_mkdir(const char *path, int) {
  assert(std::string(path) == MICBAND_DEVICE_ID_DIRECTORY);
  errno = fail_mkdir; return fail_mkdir ? -1 : 0;
}
static bool storage_breaker_blocked() { return breaker; }
static bool storage_lock(unsigned) { if (!lock_ok) return false; ++lock_depth; return true; }
static void storage_unlock() { assert(lock_depth); --lock_depth; errno = EINVAL; }
static void storage_note_result(bool) {}
struct bd_addr_t { uint8_t addr[6]; };
static int uid_result = 0;
static int bt_mac_addr_generate_via_uid_v2(bd_addr_t *out) {
  memset(out->addr, 0x42, 6); return uid_result;
}
struct sifli_nvds_read_tag_t { uint8_t tag; uint16_t length; };
static uint8_t nvds_result; static uint16_t nvds_length = 6;
static uint8_t sifli_nvds_read_tag_value(sifli_nvds_read_tag_t *tag, uint8_t *out) {
  assert(tag->tag == NVDS_STACK_TAG_BD_ADDRESS && tag->length == 6);
  for (unsigned i = 0; i < 6; ++i) assert(out[i] == 0);
  memset(out, 0x23, nvds_length); tag->length = nvds_length; return nvds_result;
}
enum {MICBAND_ADV_IDLE, MICBAND_ADV_STARTING, MICBAND_ADV_ACTIVE,
      MICBAND_ADV_STOPPING, MICBAND_ADV_AUTO_RESTART_WAIT};
struct { char id_suffix[8], device_name[32]; bool power_on, advertising_initialized; int advertising_state; } g_ble;
struct {
  void *mutex;
  bool running, bound_connection_active, pairable_id_requested;
  char pairing_message[16];
  void *render_sem;
} g_display;
static bool bound; static unsigned frames, wakes, adv_updates, gap_names;
static unsigned display_lock_depth;
static MicbandDeviceIdIo g_device_id_io;
static int adv_result; static uint32_t now_ms;
static void *g_micband_advertising_context = (void *)1;
static int rt_mutex_take(void *, int) { if (!lock_ok) return -1; ++display_lock_depth; return RT_EOK; }
static void rt_mutex_release(void *) { assert(display_lock_depth); --display_lock_depth; }
static bool micband_sf32_auth_bound() { assert(display_lock_depth == 0); return bound; }
static void micband_display_request_locked(uint32_t reason, bool force) {
  assert(reason == MICBAND_DISPLAY_REASON_PAIRING && force); ++frames;
}
static void micband_display_request_urgent_locked(uint32_t reason) {
  assert(reason == MICBAND_DISPLAY_REASON_ID); ++frames;
}
static void rt_sem_release(void *) { ++wakes; }
static uint32_t micband_sf32_millis() { return now_ms; }
static void *rt_malloc(size_t n) { return malloc(n); }
static void rt_free(void *p) { free(p); }
struct sibles_adv_type_name_t { uint8_t name_len; uint8_t name[1]; };
struct sibles_adv_data_t { sibles_adv_type_name_t *completed_name; };
struct ble_gap_dev_name_t { uint8_t len; uint8_t name[1]; };
static std::string scan_name;
static uint8_t sibles_advertising_update_adv_and_scan_rsp_data(void *, void *adv, sibles_adv_data_t *rsp) {
  assert(!adv); ++adv_updates;
  scan_name.assign((const char *)rsp->completed_name->name, rsp->completed_name->name_len);
  return (uint8_t)adv_result;
}
static void ble_gap_set_dev_name(ble_gap_dev_name_t *name) {
  ++gap_names; assert(std::string((const char *)name->name, name->len) == scan_name);
}
#define open mock_open
#define read mock_read
#define write mock_write
#define fsync mock_sync
#define close mock_close
#define mkdir mock_mkdir
#include "device_id_port_under_test.inc"
#undef open
#undef read
#undef write
#undef fsync
#undef close
#undef mkdir

static void publish_reset() {
  g_device_id = {}; g_device_id.resolved = true; g_device_id.code = 0xbeef;
  g_device_id_ready = true; g_device_id_published = g_device_id_name_pending = false;
  g_device_id_name_attempts = 0; g_device_id_name_last_ms = 0;
  g_ble = {}; g_ble.power_on = g_ble.advertising_initialized = true;
  g_ble.advertising_state = MICBAND_ADV_ACTIVE;
  g_display = {}; g_display.running = true;
  g_display.pairable_id_requested = true;
  g_display.mutex = g_display.render_sem = (void *)1;
  bound = false; frames = wakes = adv_updates = gap_names = 0; now_ms = 0; adv_result = 0;
}
int main() {
  MicbandDeviceIdRecord record, got;
  micband_device_id_record_build(&record, 0xbeef);
  assert(micband_device_id_read(nullptr, 0, &got) == MICBAND_DEVICE_ID_MISSING);
  for (int error : {ENOENT, -ENOENT, EIO, -EIO}) {
    fail_open = error;
    assert(micband_device_id_read(nullptr, 0, &got) ==
           (abs(error) == ENOENT ? MICBAND_DEVICE_ID_MISSING : MICBAND_DEVICE_ID_IO_ERROR));
  }
  fail_open = 0;
  for (unsigned fault = 0; fault < 5; ++fault) {
    files.clear();
    fail_open = fault == 0 ? EIO : 0; fail_write = fault == 1;
    fail_sync = fault == 2; fail_close = fault == 3; fail_mkdir = fault == 4 ? EIO : 0;
    assert(!micband_device_id_write_synced(nullptr, 0, &record));
    assert(handles.empty() && lock_depth == 0);
  }
  fail_open = fail_write = fail_sync = fail_close = fail_mkdir = 0;
  files.clear();
  for (int existing : {0, EEXIST, -EEXIST}) {
    fail_mkdir = existing;
    assert(micband_device_id_write_synced(nullptr, 0, &record));
    assert(micband_device_id_read(nullptr, 0, &got) == MICBAND_DEVICE_ID_READ);
    assert(memcmp(&record, &got, sizeof(record)) == 0);
  }
  const unsigned saved_writes = writes;
  fail_sync = 1;
  assert(!micband_device_id_write_synced(nullptr, 0, &record));
  fail_sync = 0;
  assert(micband_device_id_write_synced(nullptr, 0, &record));
  assert(writes == saved_writes); // Re-sync, never truncate the valid candidate.
  for (unsigned fault = 0; fault < 4; ++fault) {
    fail_read = fault == 0; fail_close = fault == 1;
    auto &bytes = files[MICBAND_DEVICE_ID_SLOT_A];
    bytes.assign((const uint8_t *)&record, (const uint8_t *)&record + sizeof(record));
    if (fault == 2) bytes.pop_back();
    if (fault == 3) bytes.push_back(0);
    assert(micband_device_id_read(nullptr, 0, &got) ==
           (fault < 2 ? MICBAND_DEVICE_ID_IO_ERROR : MICBAND_DEVICE_ID_INVALID));
    assert(handles.empty() && lock_depth == 0);
  }
  fail_read = fail_close = 0;
  for (size_t length = 0; length <= 6; ++length) {
    uint8_t address[6]; memset(address, 0xff, 6); size_t actual = 999;
    nvds_length = (uint16_t)length;
    assert(micband_device_id_ble(nullptr, address, &actual));
    assert(actual == length);
    assert(micband_device_id_address_valid(address, actual, true) == (length == 6));
  }
  publish_reset(); micband_device_id_publish_tick();
  assert(frames == 1 && wakes == 1 && adv_updates == 1 && gap_names == 1);
  assert(scan_name == "Micband-BEEF" && !strcmp(g_ble.id_suffix, "BEEF"));
  for (unsigned i = 0; i < 100; ++i) micband_device_id_publish_tick();
  assert(frames == 1 && adv_updates == 1); // No periodic repaint or BLE restart.
  for (unsigned condition = 0; condition < 5; ++condition) {
    publish_reset();
    if (condition == 0) bound = true;
    if (condition == 1) g_display.bound_connection_active = true;
    if (condition == 2) strcpy(g_display.pairing_message, "123456");
    if (condition == 3) g_display.running = false;
    if (condition == 4) g_display.pairable_id_requested = false;
    micband_device_id_publish_tick();
#ifdef MICBAND_HW_V2
    // V2 shows the ID only on request, including when already paired.
    const bool expected_repaint = condition < 2;
#else
    const bool expected_repaint = condition == 4;
#endif
    assert(frames == (expected_repaint ? 1u : 0u));
    assert(wakes == frames && adv_updates == 1);
  }
  for (int transient : {MICBAND_ADV_STARTING, MICBAND_ADV_STOPPING, MICBAND_ADV_AUTO_RESTART_WAIT}) {
    publish_reset(); g_ble.advertising_state = transient;
    micband_device_id_publish_tick(); assert(frames == 1 && adv_updates == 0);
    g_ble.advertising_state = MICBAND_ADV_ACTIVE;
    micband_device_id_publish_tick(); assert(frames == 1 && adv_updates == 1);
  }
  publish_reset(); adv_result = 1;
  for (unsigned n = 0; n < 6; ++n) {
    now_ms = n * 5000u; micband_device_id_publish_tick();
    micband_device_id_publish_tick(); assert(adv_updates == n + 1u);
  }
  now_ms += 5000; micband_device_id_publish_tick(); assert(adv_updates == 6 && frames == 1);
  // display_start failed to resolve, then ble_start succeeds: repaint exactly
  // once rather than silently marking the identity published behind the UI.
  publish_reset(); files.clear(); g_device_id = {}; g_device_id_ready = false;
  g_device_id_storage_ready = true; g_display.running = false; uid_result = -2;
  g_device_id_io = {nullptr, micband_device_id_read, micband_device_id_write_synced,
                    micband_device_id_uid, micband_device_id_ble, nullptr};
  micband_device_id_prepare_early();
  assert(!strcmp(g_ble.id_suffix, "----") && !g_device_id_published);
  g_display.running = true; uid_result = 0;
  micband_device_id_prepare_early();
  assert(!strcmp(g_ble.id_suffix, "4242") && frames == 1 && wakes == 1);
  micband_device_id_prepare_early(); assert(frames == 1 && adv_updates == 1);
  puts("device ID actual port adapter tests passed (POSIX/NVDS/one-shot display/scan update)");
}
