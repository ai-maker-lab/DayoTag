#include "../src/micband_night_wake.h"
static MicbandPhoneZone test_zone = {480, 0, 0};
const MicbandPhoneZone *micband_sf32_phone_zone(void) { return &test_zone; }
#include "../src/micband_night_config.h"
#include "../src/micband_button_pairing_policy.h"
#include "../src/micband_control_reply_protocol.h"
#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <string>
#include <sys/stat.h>
#include <vector>

struct MicbandSf32File { std::string path; size_t position; bool open, writing; };
static std::map<std::string, std::vector<uint8_t>> files;
static std::string fail_operation, fail_path;
static int error_value = EIO, failures_remaining = -1;
static unsigned reads, writes, syncs, open_files, irq_depth, shutdowns, drills, overrides;
static bool breaker, lock_ok = true;
static std::string last_reply;
using rt_base_t = unsigned;
static rt_base_t rt_hw_interrupt_disable() { const unsigned old = irq_depth; ++irq_depth; return old; }
static void rt_hw_interrupt_enable(rt_base_t previous) { assert(irq_depth); irq_depth = previous; }
static bool failure(const char *operation, const std::string &path) {
  if (fail_operation != operation || (!fail_path.empty() && fail_path != path) || failures_remaining == 0) return false;
  if (failures_remaining > 0) --failures_remaining;
  return true;
}
static bool storage_breaker_blocked() { return breaker; }
static bool storage_lock(unsigned) { assert(!irq_depth); return lock_ok; }
static void storage_unlock() { errno = EINVAL; }
static int mock_stat(const char *path, struct stat *info) {
  assert(!irq_depth);
  if (failure("stat", path)) { errno = error_value; return -1; }
  if (!files.count(path)) { errno = ENOENT; return -1; }
  memset(info, 0, sizeof(*info)); info->st_size = files.at(path).size(); return 0;
}
static bool open_file(const char *path, MicbandSf32File *file, bool writing) {
  assert(!irq_depth);
  if (failure(writing ? "open-write" : "open-read", path)) return false;
  if (!writing && !files.count(path)) return false;
  if (writing) files[path].clear();
  *file = {path, 0, true, writing}; ++open_files; return true;
}
static bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *file) { return open_file(path, file, false); }
static bool micband_sf32_storage_open_write(const char *path, MicbandSf32File *file) { return open_file(path, file, true); }
static int32_t micband_sf32_storage_read(MicbandSf32File *file, void *out, uint32_t capacity) {
  assert(!irq_depth && file->open); ++reads;
  if (failure("read", file->path)) return -1;
  const auto &data = files.at(file->path);
  size_t n = std::min((size_t)capacity, data.size() - file->position);
  if (failure("short-read", file->path) && n) --n;
  if (n) memcpy(out, data.data() + file->position, n);
  file->position += n; return (int32_t)n;
}
static bool micband_sf32_storage_write(MicbandSf32File *file, const void *data, uint32_t length) {
  assert(!irq_depth && file->open); ++writes;
  if (failure("write", file->path)) return false;
  files[file->path].assign((const uint8_t *)data, (const uint8_t *)data + length); return true;
}
static bool micband_sf32_storage_sync(MicbandSf32File *file) {
  assert(!irq_depth && file->open); ++syncs; return !failure("sync", file->path);
}
static bool micband_sf32_storage_close(MicbandSf32File *file) {
  assert(!irq_depth && file->open && open_files); file->open = false; --open_files;
  return !failure(file->writing ? "close-write" : "close-read", file->path);
}
static void rt_kprintf(const char *, ...) { assert(!irq_depth); }
static void deliver_worker_json(const char *json, uint32_t) { assert(!irq_depth); last_reply = json; }

struct PendingNightOperation { volatile bool pending, in_progress; uint32_t conn_generation;
  bool reply_requested, enabled; uint16_t start_minute, end_minute; char request_id[37]; };
static PendingNightOperation g_night_operation = {};
#ifdef MICBAND_HW_V2
static struct { bool pending, in_progress; } g_buzzer_operation = {};
#endif
static bool g_night_shutdown_enabled = true;
static uint16_t g_night_start_minute = 1380, g_night_end_minute = 420;
static uint32_t g_night_drill_at_ms, g_pair_deadline_ms, uptime = 1000;
static uint64_t epoch_ms = 1791819000000ull; // UTC+8.
static bool vbus, real_ack_busy, manual_override;
static bool host_ota_active;
static int micband_ota_session_active() { return host_ota_active ? 1 : 0; }
static struct { bool active; } g_transfer_state, g_button_pairing;
static struct { bool open; } g_idea;
static bool g_transfer_requested, g_storage_operation_in_progress;
struct MicbandSf32BleStatus { bool connected; };
static uint32_t micband_sf32_millis() { return uptime; }
static uint64_t micband_sf32_clock_epoch_ms() { return epoch_ms; }
static bool micband_sf32_power_night_override(uint64_t, uint16_t, uint16_t) { ++overrides; return manual_override; }
static bool micband_sf32_power_vbus_present() { return vbus; }
static bool auth_transfer_allowed() { return true; }
static bool pending_ack_busy() { return real_ack_busy; }
static void micband_sf32_ble_get_status(MicbandSf32BleStatus *out) { out->connected = true; }
static void wallpaper_cancel_sleep() { assert(!irq_depth); }
static void night_initiate_shutdown(uint32_t, const char *why) {
  assert(!irq_depth);
  if (!strcmp(why, "drill")) ++drills;
  else { assert(!strcmp(why, "scheduled")); ++shutdowns; }
}
#define stat(path, info) mock_stat(path, info)
#include "night_config_restore_under_test.inc"
#undef stat

static void reset() {
  assert(!open_files && !irq_depth); files.clear(); fail_operation.clear(); fail_path.clear();
  failures_remaining = -1;
  reads = writes = syncs = shutdowns = drills = overrides = 0; breaker = false; lock_ok = true;
  g_night_config_ready = false; g_night_shutdown_enabled = true;
  g_night_start_minute = 1380; g_night_end_minute = 420; g_night_operation = {};
  g_night_drill_at_ms = g_pair_deadline_ms = 0; vbus = real_ack_busy = manual_override = false;
  g_transfer_state = {}; g_button_pairing = {}; g_idea = {}; g_transfer_requested = false;
  g_storage_operation_in_progress = false; host_ota_active = false; last_reply.clear();
#ifdef MICBAND_HW_V2
  g_buzzer_operation = {};
#endif
}
static void text_file(const char *path, const std::string &text) { files[path].assign(text.begin(), text.end()); }
static void slot(const char *path, uint32_t generation, bool enabled, uint16_t start, uint16_t end) {
  MicbandNightConfigRecord record; micband_night_config_build(&record, generation, enabled, start, end);
  files[path].assign((const uint8_t *)&record, (const uint8_t *)&record + sizeof(record));
}
static void tick() { uptime += 1000u; night_shutdown_tick(); }
static void valid_slots() {
  for (unsigned scenario = 0; scenario < 5; ++scenario) {
    reset(); slot(MICBAND_NIGHT_CONFIG_SLOT_A, 1, true, 900, 970);
    if (scenario == 1) slot(MICBAND_NIGHT_CONFIG_SLOT_B, 2, false, 1320, 500);
    if (scenario == 2) { files[MICBAND_NIGHT_CONFIG_SLOT_A][0] ^= 1; slot(MICBAND_NIGHT_CONFIG_SLOT_B, 2, false, 1320, 500); }
    if (scenario == 3) { files[MICBAND_NIGHT_CONFIG_SLOT_A].pop_back();
      slot(MICBAND_NIGHT_CONFIG_SLOT_B, 2, false, 1320, 500); }
    if (scenario == 4) { slot(MICBAND_NIGHT_CONFIG_SLOT_A, UINT32_MAX, true, 900, 970);
      slot(MICBAND_NIGHT_CONFIG_SLOT_B, 1, false, 1320, 500); }
    restore_night_config(); assert(g_night_config_ready && !writes && !open_files);
    assert(g_night_shutdown_enabled == (scenario == 0));
    assert(g_night_start_minute == (scenario == 0 ? 900 : 1320));
    assert(g_night_end_minute == (scenario == 0 ? 970 : 500));
  }
}
static void modern_slot_io() {
  for (const char *path : {MICBAND_NIGHT_CONFIG_SLOT_A, MICBAND_NIGHT_CONFIG_SLOT_B}) {
    for (const char *operation : {"open-read", "read", "close-read"}) {
      reset(); slot(MICBAND_NIGHT_CONFIG_SLOT_A, 1, true, 900, 970);
      slot(MICBAND_NIGHT_CONFIG_SLOT_B, 2, false, 1320, 500);
      fail_operation = operation; fail_path = path; restore_night_config();
      assert(!g_night_config_ready && !writes && !open_files); tick(); assert(!shutdowns);
      fail_operation.clear(); restore_night_config();
      assert(g_night_config_ready && !g_night_shutdown_enabled && g_night_start_minute == 1320);
    }
  }
}
static void first_use() {
  reset(); restore_night_config();
  assert(g_night_config_ready && g_night_shutdown_enabled && g_night_start_minute == 1380 && g_night_end_minute == 420);
  assert(!writes && !syncs); tick(); assert(shutdowns == 1);
}
static void damaged_modern() {
  for (unsigned scenario = 0; scenario < 6; ++scenario) {
    reset(); text_file(kNightConfigPath, "1\n"); slot(MICBAND_NIGHT_CONFIG_SLOT_A, 1, false, 900, 970);
    if (scenario == 0) files[MICBAND_NIGHT_CONFIG_SLOT_A][0] ^= 1;
    if (scenario == 1) files[MICBAND_NIGHT_CONFIG_SLOT_A].pop_back();
    if (scenario == 2) files[MICBAND_NIGHT_CONFIG_SLOT_A].clear();
    if (scenario == 3) { fail_operation = "open-read"; fail_path = MICBAND_NIGHT_CONFIG_SLOT_A; }
    if (scenario == 4) { fail_operation = "close-read"; fail_path = MICBAND_NIGHT_CONFIG_SLOT_A; }
    if (scenario == 5) { files[MICBAND_NIGHT_CONFIG_SLOT_A][0] ^= 1;
      slot(MICBAND_NIGHT_CONFIG_SLOT_B, 2, false, 900, 970); files[MICBAND_NIGHT_CONFIG_SLOT_B][0] ^= 1; }
    const auto before = files; g_night_config_ready = true; restore_night_config();
    assert(!g_night_config_ready && !writes && files == before); tick(); assert(!shutdowns);
  }
}
static void legacy_valid() {
  const std::vector<std::string> legacy = {"0", "1", "0\n", "1\r\n\t ", "enabled=0\n",
    "enabled=1\nstart_minute=900\nend_minute=970\n", "enabled=0\r\nstart_minute=1320\r\nend_minute=480\r\n"};
  for (const auto &text : legacy) {
    reset(); text_file(kNightConfigPath, text); const auto before = files.at(kNightConfigPath);
    restore_night_config(); assert(g_night_config_ready && !open_files);
    const bool enabled = text[0] == '1' || text.find("enabled=1") != std::string::npos;
    assert(g_night_shutdown_enabled == enabled);
    assert(files.at(kNightConfigPath) == before && writes == 1 && syncs == 1);
    if (text.find("900") != std::string::npos) assert(g_night_start_minute == 900 && g_night_end_minute == 970);
    if (text.find("1320") != std::string::npos) assert(g_night_start_minute == 1320 && g_night_end_minute == 480);
    MicbandNightConfigRecord migrated; assert(read_night_config_record(MICBAND_NIGHT_CONFIG_SLOT_A, &migrated));
  }
  reset(); text_file(kNightConfigPath, "0\n"); fail_operation = "sync"; fail_path = MICBAND_NIGHT_CONFIG_SLOT_A;
  restore_night_config(); assert(g_night_config_ready && !g_night_shutdown_enabled);
  assert(files.count(kNightConfigPath)); // Valid legacy remains authoritative if additive migration fails.
}
static void legacy_invalid() {
  const std::vector<std::string> invalid = {"", "2", "garbage", "1oops", "enabled=2\n",
    "enabled=\n", "enabled=10\n", "enabled=1\nstart_minute=abc\nend_minute=480\n",
    "enabled=1\nstart_minute=480\nend_minute=480\n", "enabled=1\nstart_minute=1440\nend_minute=480\n",
    "enabled=1\nstart_minute=-1\nend_minute=480\n", "enabled=1\nstart_minute=900x\nend_minute=970\n",
    std::string(128, '1'), "enabled=1\nstart_minute=900 garbage\nend_minute=970\n",
    "enabled=0\nenabled=1\nstart_minute=900\nend_minute=970\n",
    std::string("1\0garbage", 9)};
  bool all_rejected = true;
  for (const auto &text : invalid) {
    reset(); text_file(kNightConfigPath, text); restore_night_config();
    if (g_night_config_ready || writes) {
      fprintf(stderr, "invalid legacy accepted: %s (bytes=%zu)\n", text.c_str(), text.size());
      all_rejected = false;
    } else { tick(); assert(!shutdowns); }
    assert(!open_files);
  }
  assert(all_rejected);
}
static void legacy_io() {
  for (const char *operation : {"stat", "open-read", "read", "close-read"}) {
    reset(); text_file(kNightConfigPath, "1\n"); fail_operation = operation; fail_path = kNightConfigPath;
    restore_night_config(); assert(!g_night_config_ready && !writes && !open_files); tick(); assert(!shutdowns);
  }
}
static void status_errors() {
  for (const char *path : {MICBAND_NIGHT_CONFIG_SLOT_A, MICBAND_NIGHT_CONFIG_SLOT_B, MICBAND_NIGHT_CONFIG_LEGACY}) {
    for (int error : {EIO, -EIO}) {
      reset(); fail_operation = "stat"; fail_path = path; error_value = error;
      restore_night_config(); assert(!g_night_config_ready && !writes); tick(); assert(!shutdowns);
    }
  }
  for (int missing : {ENOENT, -ENOENT}) {
    reset(); fail_operation = "stat"; error_value = missing;
    restore_night_config(); assert(g_night_config_ready && !writes);
  }
  reset(); breaker = true; restore_night_config(); assert(!g_night_config_ready);
  reset(); lock_ok = false; restore_night_config(); assert(!g_night_config_ready);
}
static void queue_operation() {
  g_night_operation.pending = true; g_night_operation.in_progress = false;
  g_night_operation.enabled = false; g_night_operation.start_minute = 900; g_night_operation.end_minute = 970;
  g_night_operation.reply_requested = true; g_night_operation.conn_generation = 3;
  strcpy(g_night_operation.request_id, "12345678-1234-1234-1234-123456789012");
}
static void worker_publish() {
  reset(); queue_operation(); night_operation_worker_tick();
  assert(g_night_config_ready && !g_night_shutdown_enabled && g_night_start_minute == 900 && g_night_end_minute == 970);
  assert(!g_night_operation.pending && !g_night_operation.in_progress && !open_files && !irq_depth);
  assert(last_reply.find("\"status\":\"ok\"") != std::string::npos);
  for (bool previously_ready : {false, true}) {
    for (const char *operation : {"open-write", "write", "sync", "close-write"}) {
      reset(); g_night_config_ready = previously_ready; queue_operation();
      fail_operation = operation; fail_path = MICBAND_NIGHT_CONFIG_SLOT_A; night_operation_worker_tick();
      assert(g_night_config_ready == previously_ready && g_night_shutdown_enabled);
      assert(g_night_start_minute == 1380 && g_night_end_minute == 420);
      assert(last_reply.find("store_error") != std::string::npos && !open_files && !irq_depth);
    }
  }
  // Transient read failures must not reset the generation to 1 while a newer
  // peer survives, otherwise an acknowledged save reverts after reboot.
  reset(); slot(MICBAND_NIGHT_CONFIG_SLOT_A, 41, true, 1380, 420);
  slot(MICBAND_NIGHT_CONFIG_SLOT_B, 42, true, 1380, 420); const auto before = files;
  fail_operation = "open-read"; failures_remaining = 2; queue_operation(); night_operation_worker_tick();
  assert(!g_night_config_ready && files == before && writes == 0);
  assert(last_reply.find("store_error") != std::string::npos);
}
static void tick_readiness() {
  reset(); for (unsigned i = 0; i < 30; ++i) tick(); assert(!shutdowns && !overrides);
  g_night_drill_at_ms = uptime + 1000; tick(); assert(drills == 1 && !shutdowns);
  g_night_config_ready = true; tick(); assert(shutdowns == 1);
  host_ota_active = true; tick(); assert(shutdowns == 1);
  host_ota_active = false; tick(); assert(shutdowns == 2);
#ifdef MICBAND_HW_V2
  g_buzzer_operation.pending = true; tick(); assert(shutdowns == 2);
  g_buzzer_operation.pending = false; g_buzzer_operation.in_progress = true; tick(); assert(shutdowns == 2);
  g_buzzer_operation.in_progress = false;
#endif
  g_night_config_ready = false; tick(); assert(shutdowns == 2);
  g_night_config_ready = true; g_night_shutdown_enabled = false; tick(); assert(shutdowns == 2);
}
int main(int argc, char **argv) {
  assert(argc == 2); const std::string name = argv[1];
  if (name == "valid-slots") valid_slots();
  else if (name == "modern-slot-io") modern_slot_io();
  else if (name == "first-use") first_use();
  else if (name == "damaged-modern") damaged_modern();
  else if (name == "legacy-valid") legacy_valid();
  else if (name == "legacy-invalid") legacy_invalid();
  else if (name == "legacy-io") legacy_io();
  else if (name == "status-errors") status_errors();
  else if (name == "worker-publish") worker_publish();
  else if (name == "tick-readiness") tick_readiness();
  else assert(!"unknown test");
  assert(!open_files && !irq_depth);
  printf("NIGHT_CONFIG_EXECUTION_PASS %s board=%s\n", name.c_str(),
#ifdef MICBAND_HW_V2
         "V2"
#else
         "V1"
#endif
  );
}
