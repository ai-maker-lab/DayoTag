#include "../src/micband_buzzer_config.h"
#include "../src/micband_status_protocol.h"
#include "../src/micband_control_reply_protocol.h"
#include <algorithm>
#include <cassert>
#include <cstdio>
#include <map>
#include <string>
#include <vector>

struct MicbandSf32File { std::string path; size_t offset; bool open; };
static std::map<std::string, std::vector<uint8_t>> files;
static std::string failed, failure_path, reply;
static unsigned irq, opened, writes;
static uint8_t active_level;
static bool apply_ok = true;
static bool g_buzzer_config_ready;
using rt_base_t = unsigned;
static unsigned rt_hw_interrupt_disable() { const unsigned before = irq; ++irq; return before; }
static void rt_hw_interrupt_enable(unsigned previous) { assert(irq); irq = previous; }
static bool fail(const char *operation, const std::string &path) {
  assert(!irq);
  return failed == operation && (failure_path.empty() || path == failure_path);
}
static int micband_sf32_storage_path_status(const char *path) {
  if (fail("stat", path)) return -1;
  return files.count(path) ? 1 : 0;
}
static bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *f) {
  if (fail("open-read", path) || !files.count(path)) return false;
  *f = {path, 0, true}; ++opened; return true;
}
static bool micband_sf32_storage_open_write(const char *path, MicbandSf32File *f) {
  if (fail("open-write", path)) return false;
  files[path].clear(); *f = {path, 0, true}; ++opened; return true;
}
static int32_t micband_sf32_storage_read(MicbandSf32File *f, void *out, size_t size) {
  assert(f->open);
  if (fail("read", f->path)) return -1;
  const auto &data = files[f->path];
  const size_t count = std::min(size, data.size() - f->offset);
  if (count) memcpy(out, data.data() + f->offset, count);
  f->offset += count; return (int32_t)count;
}
static bool micband_sf32_storage_write(MicbandSf32File *f, const void *data, size_t size) {
  assert(f->open); ++writes;
  if (fail("write", f->path)) return false;
  files[f->path].assign((const uint8_t *)data, (const uint8_t *)data + size); return true;
}
static bool micband_sf32_storage_sync(MicbandSf32File *f) { return !fail("sync", f->path); }
static bool micband_sf32_storage_close(MicbandSf32File *f) {
  assert(f->open && opened); f->open = false; --opened; return !fail("close", f->path);
}
static bool micband_sf32_buzzer_set_level(uint8_t level) {
  assert(!irq); if (!apply_ok) return false; active_level = level; return true;
}
static bool micband_sf32_buzzer_init() { return true; }
static uint8_t micband_sf32_buzzer_level() { return active_level; }
static void deliver_worker_json(const char *json, uint32_t generation) {
  assert(!irq && generation == 7); reply = json;
}
#include "buzzer_config_under_test.inc"

static void reset() {
  assert(!opened && !irq); files.clear(); failed.clear(); failure_path.clear(); reply.clear();
  active_level = 0; g_buzzer_config_ready = false; apply_ok = true; writes = 0;
  g_buzzer_operation = {};
}
static void slot(const char *path, uint32_t generation, uint8_t level) {
  MicbandBuzzerConfig record; micband_buzzer_config_build(&record, generation, level);
  files[path].assign((uint8_t *)&record, (uint8_t *)&record + sizeof(record));
}
static void request(uint8_t level) {
  g_buzzer_operation.pending = true;
  g_buzzer_operation.conn_generation = 7;
  g_buzzer_operation.level = level;
  strcpy(g_buzzer_operation.request_id, "12345678-1234-1234-1234-123456789012");
  buzzer_operation_worker_tick();
  assert(!g_buzzer_operation.pending && !g_buzzer_operation.in_progress && !irq && !opened);
}
int main() {
  uint8_t level = 9;
  for (const char *text : {"{\"level\":0}", "{\"level\": 1,\"x\":2}", "{\"level\":\n2 }"})
    assert(micband_buzzer_parse_level(text, &level));
  for (const char *text : {"{\"level\":-1}", "{\"level\":3}", "{\"level\":1.5}", "{\"level\":18446744073709551616}",
                           "{\"level\":\"1\"}", "{\"level\":1,\"level\":0}", "{\"level\":}", "{}"})
    assert(!micband_buzzer_parse_level(text, &level));
  assert(micband_buzzer_pulse_ns(250000, 0) == 0);
  assert(micband_buzzer_pulse_ns(250000, 1) == 31250);
  assert(micband_buzzer_pulse_ns(250000, 2) == 125000);
  assert(micband_buzzer_pulse_ns(250000, 3) == 0);
  assert(micband_buzzer_target_percent(2, true) == 50);
  assert(micband_buzzer_target_percent(1, true) == 25);
  assert(micband_buzzer_target_percent(0, true) == 0);
  assert(micband_buzzer_target_pulse_ns(250000, 25) <
         micband_buzzer_target_pulse_ns(250000, 50));
  reset(); restore_buzzer_config(); assert(g_buzzer_config_ready && active_level == 2 && !writes);
  for (uint8_t selected = 0; selected < 3; ++selected) {
    reset(); slot(MICBAND_BUZZER_CONFIG_A, 1, selected); restore_buzzer_config();
    assert(g_buzzer_config_ready && active_level == selected && !writes);
    request((selected + 1) % 3); assert(reply.find("\"status\":\"ok\"") != std::string::npos);
    active_level = 0; g_buzzer_config_ready = false; restore_buzzer_config();
    assert(g_buzzer_config_ready && active_level == (selected + 1) % 3);
  }
  reset(); slot(MICBAND_BUZZER_CONFIG_A, UINT32_MAX, 2); slot(MICBAND_BUZZER_CONFIG_B, 1, 0);
  restore_buzzer_config(); assert(g_buzzer_config_ready && active_level == 0);
  for (const char *operation : {"open-read", "read", "close"}) {
    reset(); slot(MICBAND_BUZZER_CONFIG_A, 2, 0); slot(MICBAND_BUZZER_CONFIG_B, 1, 2);
    failed = operation; failure_path = MICBAND_BUZZER_CONFIG_A; restore_buzzer_config();
    assert(!g_buzzer_config_ready && active_level == 0 && !writes && !opened);
  }
  for (unsigned corrupt = 0; corrupt < 3; ++corrupt) {
    reset(); slot(MICBAND_BUZZER_CONFIG_A, 1, 0);
    if (corrupt == 0) files[MICBAND_BUZZER_CONFIG_A][0] ^= 1;
    if (corrupt == 1) files[MICBAND_BUZZER_CONFIG_A].pop_back();
    if (corrupt == 2) files[MICBAND_BUZZER_CONFIG_A].push_back(0);
    restore_buzzer_config(); assert(!g_buzzer_config_ready && active_level == 0 && !writes);
  }
  for (const char *operation : {"open-write", "write", "sync", "close"}) {
    reset(); slot(MICBAND_BUZZER_CONFIG_A, 1, 0); restore_buzzer_config();
    failed = operation; failure_path = MICBAND_BUZZER_CONFIG_B; request(1);
    assert(reply.find("store_error") != std::string::npos && active_level == 0);
    MicbandBuzzerConfig old; bool io;
    assert(read_buzzer_config(MICBAND_BUZZER_CONFIG_A, &old, &io) && old.level == 0);
  }
  reset(); slot(MICBAND_BUZZER_CONFIG_A, 1, 2); restore_buzzer_config(); apply_ok = false; request(1);
  assert(reply.find("apply_error") != std::string::npos && !g_buzzer_config_ready);
  puts("BUZZER_CONFIG_HOST_PASS (persistence/protocol/duty; acoustic acceptance pending)");
}
