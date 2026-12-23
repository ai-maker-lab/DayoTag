#include "../src/micband_night_wake.h"
#include <algorithm>
#include <cassert>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <fcntl.h>
#include <map>
#include <string>
#include <vector>

#define O_BINARY 0
#define RT_NULL nullptr
#define RT_EOK 0
#define RT_DEVICE_CTRL_RTC_GET_TIME 1
using rt_device_t = void *;
using rt_uint32_t = uint32_t;

static std::map<std::string, std::vector<uint8_t>> files, durable;
struct Handle { std::string path; size_t at; bool writing; };
static std::map<int, Handle> handles;
static int next_fd = 3;
static std::string fail_operation, fail_path;
static int fail_errno = EIO, fail_on = 1, operation_hits;
static unsigned reads, writes, syncs, closes, unlinks, logs, rtc_reads;
static bool fault(const char *operation, const std::string &path) {
  return fail_operation == operation && (fail_path.empty() || path == fail_path) &&
      (++operation_hits == fail_on || fail_on == 0);
}
static int mock_open(const char *path, int flags, int) {
  const bool writing = (flags & O_ACCMODE) != O_RDONLY;
  if (fault(writing ? "open-write" : "open-read", path)) { errno = fail_errno; return -1; }
  if ((flags & O_CREAT) && !files.count(path)) files[path] = {};
  if (!files.count(path)) { errno = ENOENT; return -1; }
  if (flags & O_TRUNC) files[path].clear();
  const int fd = next_fd++; handles[fd] = {path, 0, writing}; return fd;
}
static int mock_read(int fd, void *out, size_t length) {
  ++reads;
  auto &handle = handles.at(fd);
  if (fault("read", handle.path)) { errno = fail_errno; return -1; }
  auto &data = files.at(handle.path);
  size_t n = std::min(length, data.size() - handle.at);
  if (fault("short-read", handle.path) && n) --n;
  if (n) memcpy(out, data.data() + handle.at, n);
  if (fault("corrupt-read", handle.path) && n) ((uint8_t *)out)[0] ^= 1;
  handle.at += n; return (int)n;
}
static int mock_write(int fd, const void *data, size_t length) {
  ++writes;
  auto &handle = handles.at(fd);
  if (fault("write", handle.path)) { errno = fail_errno; return -1; }
  const size_t n = length - (fault("short-write", handle.path) && length ? 1 : 0);
  auto &bytes = files.at(handle.path);
  bytes.assign((const uint8_t *)data, (const uint8_t *)data + n); return (int)n;
}
static int mock_fsync(int fd) {
  ++syncs; const std::string path = handles.at(fd).path;
  if (fault("sync", path)) { errno = fail_errno; return -1; }
  durable[path] = files.at(path); return 0;
}
static int mock_close(int fd) {
  ++closes; const Handle handle = handles.at(fd); handles.erase(fd);
  if (fault(handle.writing ? "close-write" : "close-read", handle.path)) {
    errno = fail_errno; return -1;
  }
  return 0;
}
static int mock_unlink(const char *path) {
  ++unlinks; files.erase(path); durable.erase(path); return 0;
}
static bool mount_ok = true, rtc_exists = true;
static int rtc_status;
static uint64_t app_epoch, rtc_epoch;
static uint32_t uptime_ms = 10000u, rtc_read_elapsed_ms;
static bool micband_sf32_storage_mount(const char *path) {
  assert(!strcmp(path, "/micband")); return mount_ok;
}
static uint64_t micband_sf32_clock_epoch_ms() { return app_epoch; }
static uint32_t micband_sf32_millis() { return uptime_ms; }
static rt_device_t rt_device_find(const char *name) {
  assert(!strcmp(name, "rtc")); return rtc_exists ? (void *)1 : nullptr;
}
static int rt_device_control(rt_device_t device, int operation, void *value) {
  assert(device && operation == RT_DEVICE_CTRL_RTC_GET_TIME);
  ++rtc_reads; uptime_ms += rtc_read_elapsed_ms;
  if (rtc_status != RT_EOK) return rtc_status;
  *(rt_uint32_t *)value = (uint32_t)(rtc_epoch / 1000u); return RT_EOK;
}
static void rt_kprintf(const char *, ...) { ++logs; }
static int SystemPowerOnModeGet() { return 7; }

// Register write-fault injection keeps the actual production readback branches.
struct Register {
  uint32_t value = 0, refuse_set_mask = 0;
  bool ignore_assignment = false;
  unsigned assignments = 0;
  operator uint32_t() const { return value; }
  Register &operator=(uint32_t v) {
    ++assignments; if (!ignore_assignment) value = v & ~refuse_set_mask; return *this;
  }
  Register &operator&=(uint32_t v) { return *this = value & v; }
  Register &operator|=(uint32_t v) { return *this = value | v; }
};
struct Rtc { Register CR, ISR, WUTR, PSCLR; } rtc_registers;
struct Pmuc { uint32_t WSR, WER; } pmuc;
static Rtc *hwp_rtc = &rtc_registers;
static Pmuc *hwp_pmuc = &pmuc;
// SF32LB52x SDK drivers/cmsis/sf32lb52x/rtc.h bit definitions.
#define RTC_CR_WUCKSEL_Msk (1u << 1)
#define RTC_CR_WUTE (1u << 9)
#define RTC_CR_WUTIE (1u << 12)
#define RTC_ISR_WUTWF (1u << 2)
#define RTC_ISR_WUTF (1u << 3)
#define RTC_WUTR_WUT 0x3ffffu

#define open mock_open
#define read mock_read
#define write mock_write
#define fsync mock_fsync
#define close mock_close
#define unlink mock_unlink
#include "night_wake_port_under_test.inc"
#undef open
#undef read
#undef write
#undef fsync
#undef close
#undef unlink

static constexpr uint32_t day = 1791734400u; // at UTC+8.
static uint64_t at(unsigned hour, unsigned minute = 0, unsigned second = 0, unsigned days = 0) {
  return ((uint64_t)day + days * 86400u + hour * 3600u + minute * 60u + second) * 1000u;
}
static void set_time(uint64_t ms) { app_epoch = rtc_epoch = ms; }
static void fail(const std::string &operation, const std::string &path = MICBAND_NIGHT_WAKE_PATH,
                 int error = EIO, int nth = 1) {
  fail_operation = operation; fail_path = path; fail_errno = error; fail_on = nth; operation_hits = 0;
}
static void reset() {
  g_phone_zone = {480, 0, 0}; g_zone_generation = 0; g_zone_dirty = false;
  assert(handles.empty()); files.clear(); durable.clear(); next_fd = 3;
  fail_operation.clear(); fail_path.clear(); operation_hits = 0;
  reads = writes = syncs = closes = unlinks = logs = rtc_reads = 0;
  mount_ok = rtc_exists = true; rtc_status = 0; rtc_read_elapsed_ms = 0; uptime_ms = 10000;
  rtc_registers = {}; pmuc = {}; g_night_wake_record = {};
  g_night_pending_deadline_ms = 0; g_night_resume_uncertain = false; set_time(at(23, 1));
}
template <typename T> static void put(const char *path, const T &record) {
  files[path].assign((const uint8_t *)&record, (const uint8_t *)&record + sizeof(record));
  durable[path] = files[path];
}
static void configuration(bool enabled, uint16_t start, uint16_t end) {
  MicbandNightConfigRecord config;
  micband_night_config_build(&config, 1, enabled, start, end);
  put(MICBAND_NIGHT_CONFIG_SLOT_A, config);
}
static void reboot() {
  assert(handles.empty()); files = durable;
  g_night_wake_record = {}; g_night_pending_deadline_ms = 0; g_night_resume_uncertain = false;
  micband_sf32_power_night_gate();
}
static void phone_zone_persistence() {
  reset();
  const MicbandPhoneZone india = {330, 0, 0};
  const MicbandPhoneZone west = {-210, -150, day + 43200};
  micband_sf32_sync_phone_zone(&india);
  assert(writes == 1 && syncs == 1 && !g_zone_dirty);
  micband_sf32_sync_phone_zone(&india);
  assert(writes == 1);
  fail("short-write", MICBAND_ZONE_SLOT_B);
  micband_sf32_sync_phone_zone(&west);
  assert(g_zone_dirty && micband_sf32_phone_zone()->offset_min == -210);
  g_phone_zone = MICBAND_ZONE_UNKNOWN;
  reboot();
  assert(micband_sf32_phone_zone()->offset_min == 330);
  micband_sf32_sync_phone_zone(&west);
  assert(!g_zone_dirty);
  g_phone_zone = MICBAND_ZONE_UNKNOWN;
  reboot();
  assert(micband_sf32_phone_zone()->offset_min == -210);
  assert(micband_sf32_phone_zone()->transition_s == day + 43200);
  assert(micband_sf32_phone_zone()->next_min == -150);
  durable.at(MICBAND_ZONE_SLOT_B)[4] ^= 1;
  reboot();
  assert(micband_sf32_phone_zone()->offset_min == 330);
  const uint64_t start = ((uint64_t)day + (8 * 60 + 23 * 60 - 330) * 60) * 1000;
  set_time(start);
  assert(micband_sf32_power_night_begin(1380, 420));
  assert(g_night_pending_deadline_ms == start + 8u * 3600000u);
  set_time(start + 60000u);
  g_phone_zone = MICBAND_ZONE_UNKNOWN;
  reboot();
  assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
}

static void persistent_manual_wake() {
  reset(); configuration(true, 1380, 420);
  assert(micband_sf32_power_night_begin(1380, 420));
  assert(syncs == 1 && handles.empty());
  const auto saved = durable.at(MICBAND_NIGHT_WAKE_PATH);
  assert(g_night_pending_deadline_ms == at(7, 0, 0, 1));
  for (unsigned i = 0; i < 4; ++i) {
    set_time(at(23, 3 + i)); reboot();
    assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
    assert(g_night_pending_deadline_ms == 0 && unlinks == 0);
    assert(durable.at(MICBAND_NIGHT_WAKE_PATH) == saved && writes == 1);
  }
  set_time(at(6, 59, 59, 1)); reboot();
  assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
}
static void expiry_date_config() {
  for (unsigned scenario = 0; scenario < 4; ++scenario) {
    reset(); configuration(true, 1380, 420); assert(micband_sf32_power_night_begin(1380, 420));
    if (scenario == 0) set_time(at(7, 0, 0, 1));
    if (scenario == 1) set_time(at(23, 1, 0, 1));
    if (scenario == 2) configuration(true, 1320, 420);
    if (scenario == 3) configuration(true, 1380, 480);
    reboot();
    const uint16_t start = scenario == 2 ? 1320 : 1380, end = scenario == 3 ? 480 : 420;
    assert(!micband_sf32_power_night_override(app_epoch, start, end));
    assert(g_night_pending_deadline_ms == 0);
  }
}
static void uncertain_resume() {
  for (unsigned scenario = 0; scenario < 7; ++scenario) {
    reset();
    MicbandNightWakeRecord record; assert(micband_night_wake_build(&record, (uint32_t)(app_epoch / 1000), 1380, 420));
    put(MICBAND_NIGHT_WAKE_PATH, record);
    if (scenario == 0) mount_ok = false;
    if (scenario == 1) fail("open-read", MICBAND_NIGHT_WAKE_PATH, EIO);
    if (scenario == 2) fail("open-read", MICBAND_NIGHT_WAKE_PATH, -EIO);
    if (scenario == 3) fail("read");
    if (scenario == 4) fail("short-read");
    if (scenario == 5) fail("close-read");
    if (scenario == 6) fail("corrupt-read");
    reboot(); assert(g_night_resume_uncertain && handles.empty());
    assert(!micband_sf32_power_night_override(0, 1380, 420));
    assert(g_night_resume_uncertain);
    assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
    assert(!g_night_resume_uncertain);
    assert(!micband_sf32_power_night_override(at(23, 1, 0, 1), 1380, 420));
  }
  for (int missing : {ENOENT, -ENOENT}) {
    reset(); fail("open-read", MICBAND_NIGHT_WAKE_PATH, missing); reboot();
    assert(!g_night_resume_uncertain && !micband_sf32_power_night_override(app_epoch, 1380, 420));
  }
  reset(); mount_ok = false; set_time(at(15)); reboot();
  assert(!micband_sf32_power_night_override(app_epoch, 1380, 420));
  assert(!g_night_resume_uncertain);
  assert(!micband_sf32_power_night_override(at(23, 1), 1380, 420));
}
static void early_config_io() {
  reset(); set_time(at(15, 30)); configuration(true, 900, 970);
  assert(micband_sf32_power_night_begin(900, 970));
  fail("open-read", MICBAND_NIGHT_CONFIG_SLOT_A, EIO);
  reboot(); fail_operation.clear();
  assert(files.count(MICBAND_NIGHT_WAKE_PATH));
  assert(micband_sf32_power_night_override(app_epoch, 900, 970));
}
static void intent_io_failures() {
  for (const char *operation : {"open-write", "write", "short-write", "sync", "close-write",
                                "open-read", "read", "short-read", "corrupt-read", "close-read"}) {
    reset(); fail(operation);
    assert(!micband_sf32_power_night_begin(1380, 420));
    assert(!g_night_pending_deadline_ms && handles.empty());
    assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
    const unsigned attempts = writes;
    for (unsigned i = 0; i < 120; ++i) assert(micband_sf32_power_night_override(app_epoch + i * 1000u, 1380, 420));
    assert(writes == attempts); // The tick will not retry failed I/O every second.
  }
  reset(); mount_ok = false;
  assert(!micband_sf32_power_night_begin(1380, 420));
  assert(micband_sf32_power_night_override(app_epoch, 1380, 420) && writes == 0);
}
static void rtc_checks() {
  for (int64_t difference : {-5001, -5000, -1000, 0, 1000, 5000, 5001}) {
    reset();
    // RTC is integer seconds; move app milliseconds to test exact 5001 boundary.
    app_epoch = rtc_epoch + difference;
    uint64_t result = 9;
    assert(micband_night_rtc_checked(&result) == (std::abs(difference) <= 5000));
    if (std::abs(difference) <= 5000) assert(result == rtc_epoch);
  }
  for (unsigned scenario = 0; scenario < 5; ++scenario) {
    reset();
    if (scenario == 0) rtc_exists = false;
    if (scenario == 1) rtc_status = -1;
    if (scenario == 2) rtc_epoch = MICBAND_MIN_VALID_EPOCH_MS - 1000u;
    if (scenario == 3) rtc_epoch = MICBAND_MAX_VALID_EPOCH_MS + 1000u;
    if (scenario == 4) app_epoch = MICBAND_NIGHT_CLOCK_SANITY_MS - 1u;
    uint64_t result = 99;
    assert(!micband_night_rtc_checked(&result));
    assert(!micband_sf32_power_night_begin(1380, 420));
    assert(g_night_pending_deadline_ms == 0 && writes == 0);
    if (scenario != 4) assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
  }
}
static void rtc_window_boundary() {
  reset(); app_epoch = at(23, 0, 2); rtc_epoch = at(22, 59, 59);
  assert(!micband_sf32_power_night_begin(1380, 420));
  assert(!g_night_pending_deadline_ms && writes == 0);
  assert(micband_sf32_power_night_override(app_epoch, 1380, 420));
  assert(!micband_sf32_power_night_override(at(23, 0, 2, 1), 1380, 420));
}
static void prepare_after_display() {
  reset(); assert(micband_sf32_power_night_begin(1380, 420));
  const uint64_t deadline = g_night_pending_deadline_ms;
  set_time(app_epoch + 37000u); uptime_ms = 48000; rtc_read_elapsed_ms = 17;
  uint32_t remaining = 0, prepared = 0; bool night = false;
  assert(micband_sf32_power_rewake_prepare(28800000u, &remaining, &prepared, &night));
  assert(night && remaining == deadline - rtc_epoch && remaining > MICBAND_REWAKE_MAX_MS);
  assert(prepared == 48017 && handles.empty());
  const unsigned saved_reads = reads;
  rtc_status = -1; assert(!micband_sf32_power_rewake_prepare(1000, &remaining, &prepared, &night));
  rtc_status = 0; set_time(deadline); assert(!micband_sf32_power_rewake_prepare(1000, &remaining, &prepared, &night));
  set_time(deadline - 86400000u - 1000u); assert(!micband_sf32_power_rewake_prepare(1000, &remaining, &prepared, &night));
  set_time(deadline - 1000u); assert(micband_sf32_power_rewake_prepare(1000, &remaining, &prepared, &night));
  assert(remaining == 1000u && reads == saved_reads);
}
static void ordinary_prepare() {
  reset(); rtc_exists = false; mount_ok = false;
  uint32_t remaining, prepared; bool night = true;
  for (uint32_t requested : {0u, 1u, 120000u, 1000000u, 1000001u, UINT32_MAX}) {
    assert(micband_sf32_power_rewake_prepare(requested, &remaining, &prepared, &night));
    assert(!night && remaining == std::min(requested, MICBAND_REWAKE_MAX_MS) && prepared == uptime_ms);
  }
  assert(!micband_sf32_power_rewake_prepare(1, nullptr, &prepared, &night));
  assert(!micband_sf32_power_rewake_prepare(1, &remaining, nullptr, &night));
  assert(!micband_sf32_power_rewake_prepare(1, &remaining, &prepared, nullptr));
  assert(rtc_reads == 0 && reads == 0 && writes == 0);
}
static void init_registers() {
  rtc_registers = {};
  rtc_registers.CR.value = 0x80000000u | RTC_CR_WUCKSEL_Msk | RTC_CR_WUTE | RTC_CR_WUTIE;
  rtc_registers.ISR.value = RTC_ISR_WUTWF | RTC_ISR_WUTF | 0x4000u;
  rtc_registers.WUTR.value = 111u; rtc_registers.PSCLR.value = 0xabcd1234u;
}
static void seconds_registers() {
  reset();
  for (uint32_t seconds : {1u, 2u, 60u, 1000u, 3600u, 28800u, 86399u, 86400u}) {
    init_registers(); const unsigned saved_logs = logs;
    assert(micband_sf32_rtc_wut_arm_seconds_raw(seconds));
    assert(rtc_registers.WUTR.value == seconds);
    assert(rtc_registers.CR.value == (0x80000000u | RTC_CR_WUTE | RTC_CR_WUTIE));
    assert(rtc_registers.ISR.value == (RTC_ISR_WUTWF | 0x4000u));
    assert(rtc_registers.PSCLR.value == 0xabcd1234u && !rtc_registers.PSCLR.assignments);
    assert(logs == saved_logs && !reads && !writes && !rtc_reads);
  }
  for (uint32_t seconds : {0u, 86401u, RTC_WUTR_WUT, UINT32_MAX}) {
    init_registers(); assert(!micband_sf32_rtc_wut_arm_seconds_raw(seconds));
    assert(!rtc_registers.CR.assignments && !rtc_registers.WUTR.assignments);
  }
}
static void seconds_register_failures() {
  reset(); init_registers(); rtc_registers.ISR.value = 0;
  assert(!micband_sf32_rtc_wut_arm_seconds_raw(120));
  assert(!(rtc_registers.CR.value & (RTC_CR_WUTE | RTC_CR_WUTIE)) && !rtc_registers.WUTR.assignments);
  init_registers(); rtc_registers.WUTR.ignore_assignment = true;
  assert(!micband_sf32_rtc_wut_arm_seconds_raw(120));
  init_registers(); rtc_registers.CR.refuse_set_mask = RTC_CR_WUTE;
  assert(!micband_sf32_rtc_wut_arm_seconds_raw(120));
  init_registers(); rtc_registers.CR.refuse_set_mask = RTC_CR_WUTIE;
  assert(!micband_sf32_rtc_wut_arm_seconds_raw(120));
  assert(!logs && !rtc_registers.PSCLR.assignments && !reads && !writes);
}
static void ordinary_registers() {
  reset();
  for (uint32_t ms : {0u, 1u, 1000u, 120000u, 1000000u}) {
    init_registers(); assert(micband_sf32_rtc_wut_arm_raw(ms, true));
    assert(rtc_registers.WUTR.value == std::max(1u, (uint32_t)((uint64_t)ms * 256u / 1000u)));
    assert((rtc_registers.CR.value & RTC_CR_WUCKSEL_Msk) && !logs && !rtc_registers.PSCLR.assignments);
  }
  init_registers(); rtc_registers.ISR.value = 0;
  assert(!micband_sf32_rtc_wut_arm_raw(1000, true) && !logs);
}
static void window_boundaries() {
  reset(); MicbandNightWakeRecord record;
  for (uint16_t start : {0u, 1u, 900u, 1380u, 1439u}) {
    for (uint16_t end : {0u, 1u, 420u, 970u, 1439u}) {
      if (start == end) continue;
      for (unsigned minute = 0; minute < 1440; ++minute) {
        for (unsigned second : {0u, 59u}) {
          const uint32_t now = day + minute * 60u + second;
          const bool inside = start < end ? minute >= start && minute < end : minute >= start || minute < end;
          assert(micband_night_wake_build(&record, now, start, end) == inside);
          assert(micband_night_wake_matches(&record, now, start, end) == inside);
          if (inside) {
            assert(record.end_epoch_s > now && record.end_epoch_s - now <= 86400u);
            assert(!micband_night_wake_matches(&record, record.end_epoch_s, start, end));
            assert(!micband_night_wake_matches(&record, now + 86400u, start, end));
          }
        }
      }
    }
  }
  assert(!micband_night_wake_build(&record, MICBAND_NIGHT_WAKE_MIN_EPOCH_S - 1u, 1380, 420));
  assert(!micband_night_wake_build(&record, UINT32_MAX, 0, 1439));
}
int main(int argc, char **argv) {
  assert(argc == 2); const std::string name = argv[1];
  if (name == "phone-zone") phone_zone_persistence();
  else if (name == "persistent-manual-wake") persistent_manual_wake();
  else if (name == "expiry-date-config") expiry_date_config();
  else if (name == "uncertain-resume") uncertain_resume();
  else if (name == "early-config-io") early_config_io();
  else if (name == "intent-io-failures") intent_io_failures();
  else if (name == "rtc-checks") rtc_checks();
  else if (name == "rtc-window-boundary") rtc_window_boundary();
  else if (name == "prepare-after-display") prepare_after_display();
  else if (name == "ordinary-prepare") ordinary_prepare();
  else if (name == "seconds-registers") seconds_registers();
  else if (name == "seconds-register-failures") seconds_register_failures();
  else if (name == "ordinary-registers") ordinary_registers();
  else if (name == "window-boundaries") window_boundaries();
  else assert(!"unknown test");
  assert(handles.empty());
  printf("NIGHT_WAKE_EXECUTION_PASS %s board=%s\n", name.c_str(),
#ifdef MICBAND_HW_V2
         "V2"
#else
         "V1"
#endif
  );
}
