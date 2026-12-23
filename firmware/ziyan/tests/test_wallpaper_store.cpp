// Compile the actual production include; only RTOS, display and storage APIs are doubles.
// Run through firmware/ziyan/tests/run_wallpaper_store_host.sh.
#include "../src/micband_sf32_platform.h"
#include "../src/micband_recorder_core.h"
#include <algorithm>
#include <cerrno>
#include <cstdarg>
#include <cstdio>
#include <cstring>
#include <functional>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

#define CHECK(condition) do { if (!(condition)) throw std::runtime_error( \
  std::string(__FILE__) + ":" + std::to_string(__LINE__) + ": " #condition); } while (0)
using rt_thread_t = void *;
static int critical_depth;
struct CriticalSectionScope {
  CriticalSectionScope() { ++critical_depth; }
  ~CriticalSectionScope() { --critical_depth; }
};
static constexpr uint32_t kWallpaperStaticImageBytes = 240u * 240u * 2u;
alignas(32) static uint8_t buffers[2][kWallpaperStaticImageBytes];
static uint8_t *g_wallpaper_buffers[2] = {buffers[0], buffers[1]};
static uint8_t g_wallpaper_active_buffer;
static bool g_wallpaper_buffer_ready, g_storage_ready = true;
static micband::Crc32 g_crc32;
static uint32_t connection_generation = 11;
static MicbandSf32WallpaperStatus displayed = {};
static std::vector<std::string> replies;
struct ScopedReply { std::string json; uint32_t generation; bool requires_auth; };
static std::vector<ScopedReply> scoped_replies;
static unsigned applies, reads, writes, syncs, closes, open_handles;
static unsigned path_queries, read_opens, read_closes, prepare_calls, display_starts;
static std::vector<size_t> write_sizes;
static std::vector<unsigned> delays;
static std::function<void()> yield_hook;
static std::function<void(unsigned)> delay_hook;
static bool worker_context;
static bool display_start_ok = true;
struct Faults {
  bool open_write = false, sync = false, close_write = false;
  bool readback_open = false, readback_short = false, readback_corrupt = false, readback_close = false;
  bool remove = false;
  unsigned path_io_at = 0, open_read_at = 0, negative_read_at = 0, close_read_at = 0;
  int fail_write_at = 0;
} faults;
struct Handle { std::string path; size_t offset = 0; bool writing = false; };
static std::map<std::string, std::vector<uint8_t>> disk;
static uint32_t now_ms;
extern "C" uint32_t micband_sf32_millis() { return now_ms; }
static std::vector<std::string> controls;
static std::function<void()> sync_hook, reply_hook;

#ifdef MICBAND_WALLPAPER_CONTROL_HOST
// Compile the production classifier, including capture-before-unlock. Only the
// external stat/errno/RTOS boundaries are simulated; default to RT-Thread's sign.
static int wallpaper_sdk_errno, path_errno_sign = -1, path_error_override;
static bool path_breaker, path_lock_ok = true, path_locked;
struct wallpaper_sdk_stat { int64_t st_size; };
static bool storage_breaker_blocked() { return path_breaker; }
static bool storage_lock(int operation) {
  CHECK(critical_depth == 0); CHECK(operation == 11); CHECK(!path_locked);
  path_locked = path_lock_ok;
  return path_locked;
}
static void storage_unlock() { CHECK(path_locked); path_locked = false; wallpaper_sdk_errno = 9999; }
static int wallpaper_sdk_stat(const char *path, struct wallpaper_sdk_stat *info) {
  CHECK(critical_depth == 0); CHECK(path_locked); ++path_queries;
  if (path_error_override || faults.path_io_at == path_queries) {
    wallpaper_sdk_errno = path_error_override ? path_error_override : path_errno_sign * EIO; return -1;
  }
  if (disk.count(path)) { info->st_size = disk.at(path).size(); return 0; }
  wallpaper_sdk_errno = path_errno_sign * ENOENT; return -1;
}
#undef errno
#define errno wallpaper_sdk_errno
#define stat wallpaper_sdk_stat
extern "C" {
#include "wallpaper_path_status_under_test.inc"
}
#undef stat
#undef errno
#else
extern "C" int micband_sf32_storage_path_status(const char *path) {
  CHECK(critical_depth == 0); ++path_queries;
  if (faults.path_io_at == path_queries) return -1;
  return disk.count(path) ? 1 : 0;
}
#endif

extern "C" bool micband_sf32_storage_open_write(const char *path, MicbandSf32File *file) {
  CHECK(critical_depth == 0);
  if (faults.open_write) { faults.open_write = false; return false; }
  disk[path].clear(); file->impl = new Handle{path, 0, true}; ++open_handles; return true;
}
extern "C" bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *file) {
  CHECK(critical_depth == 0); ++read_opens;
  if (faults.open_read_at == read_opens) return false;
  if (worker_context && faults.readback_open) { faults.readback_open = false; return false; }
  if (!disk.count(path)) return false;
  file->impl = new Handle{path, 0, false}; ++open_handles; return true;
}
extern "C" bool micband_sf32_storage_write(MicbandSf32File *file, const void *data, size_t length) {
  CHECK(critical_depth == 0); CHECK(file && file->impl); CHECK(data || !length);
  ++writes; write_sizes.push_back(length); Handle &handle = *static_cast<Handle *>(file->impl);
  auto &bytes = disk[handle.path];
  const bool fail = faults.fail_write_at && writes == unsigned(faults.fail_write_at);
  const size_t count = fail ? length / 2 : length;
  bytes.resize(handle.offset + count); if (count) std::memcpy(bytes.data() + handle.offset, data, count);
  handle.offset += count; return !fail;
}
extern "C" int32_t micband_sf32_storage_read(MicbandSf32File *file, void *data, size_t length) {
  CHECK(critical_depth == 0); CHECK(file && file->impl); CHECK(data || !length);
  ++reads;
  if (faults.negative_read_at == reads) return -1;
  Handle &handle = *static_cast<Handle *>(file->impl); const auto &bytes = disk[handle.path];
  size_t count = std::min(length, bytes.size() - std::min(handle.offset, bytes.size()));
  if (worker_context && faults.readback_short) { faults.readback_short = false; if (count) --count; }
  if (count) std::memcpy(data, bytes.data() + handle.offset, count);
  if (worker_context && faults.readback_corrupt && count) { faults.readback_corrupt = false; static_cast<uint8_t *>(data)[0] ^= 0x80; }
  handle.offset += count; return int32_t(count);
}
extern "C" bool micband_sf32_storage_sync(MicbandSf32File *) {
  CHECK(critical_depth == 0); ++syncs;
  if (sync_hook) sync_hook();
  if (faults.sync) { faults.sync = false; return false; } return true;
}
extern "C" bool micband_sf32_storage_close(MicbandSf32File *file) {
  CHECK(critical_depth == 0); CHECK(file && file->impl); ++closes;
  Handle *handle = static_cast<Handle *>(file->impl); bool ok = true;
  if (!handle->writing && faults.close_read_at == ++read_closes) ok = false;
  if (handle->writing && faults.close_write) { faults.close_write = false; ok = false; }
  if (!handle->writing && worker_context && faults.readback_close) { faults.readback_close = false; ok = false; }
  delete handle; file->impl = nullptr; --open_handles; return ok;
}
extern "C" bool micband_sf32_storage_remove(const char *path) {
  CHECK(critical_depth == 0);
  if (faults.remove) { faults.remove = false; return false; }
  return disk.erase(path) != 0;
}
extern "C" void micband_sf32_display_set_wallpaper(const MicbandSf32WallpaperStatus *status) {
  CHECK(critical_depth == 0); displayed = *status; ++applies;
}
extern "C" bool micband_sf32_display_start(void) {
  CHECK(critical_depth == 0); ++display_starts; return display_start_ok;
}
extern "C" void micband_sf32_ble_get_status(MicbandSf32BleStatus *status) {
  *status = {}; status->connected = connection_generation != 0; status->conn_generation = connection_generation;
}
// Capture the external scoped transport handoff without reimplementing its policy.
// This fixture does NOT claim to execute the app's generic notify/retry queue.
static bool send_or_queue_control_reply(const char *json, uint32_t generation, bool requires_auth) {
  CHECK(critical_depth == 0); CHECK(json);
  if (std::strstr(json, "\"persist\":true")) {
    CHECK(requires_auth);
    if (generation == connection_generation) controls.emplace_back(json);
    return generation == connection_generation;
  }
  if (reply_hook) reply_hook();
  scoped_replies.push_back({json, generation, requires_auth});
  const std::string value(json);
  if (value.find("\"status\":\"done\"") != std::string::npos) replies.emplace_back("done:");
  if (value.find("\"status\":\"error\"") != std::string::npos) replies.emplace_back("error:storage");
  return true;
}
static void rt_thread_mdelay(unsigned ms) {
  CHECK(critical_depth == 0); delays.push_back(ms);
  if (yield_hook) yield_hook();
  if (delay_hook) delay_hook(ms);
}
static void rt_kprintf(const char *, ...) { CHECK(critical_depth == 0); }

#include "../src/micband_wallpaper_store.inc"

// Only the external auth/mount preparation boundary is a double. The actual
// restore + retry loop, including its decision to call display_start, execute.
bool prepare_boot_display_auth_state(void) {
  CHECK(critical_depth == 0); ++prepare_calls;
  restore_boot_wallpaper(); return g_boot_wallpaper_prepared;
}
struct StopWorker {};
static void run_worker() {
  try { wallpaper_save_worker(nullptr); } catch (const StopWorker &) {}
  CHECK(open_handles == 0); CHECK(critical_depth == 0);
}

static void reboot_ram() {
  CHECK(open_handles == 0); CHECK(critical_depth == 0);
  g_wallpaper_disk_slot = -1; g_wallpaper_disk_sequence = 0; g_boot_wallpaper_prepared = false;
  g_boot_display_started = false; display_start_ok = true;
  g_wallpaper_worker_ready = false; g_wallpaper_sleep = WallpaperSleep::Open;
  g_wallpaper_rx_expired = false; g_wallpaper_transfer = {}; now_ms = 0;
  controls.clear(); sync_hook = {}; reply_hook = {};
  g_wallpaper_save = {}; g_wallpaper_save_thread = reinterpret_cast<void *>(uintptr_t(1));
  g_wallpaper_active_buffer = 0; g_wallpaper_buffer_ready = false; g_storage_ready = true;
#ifdef MICBAND_WALLPAPER_CONTROL_HOST
  wallpaper_sdk_errno = 0; path_errno_sign = -1; path_error_override = 0;
  path_breaker = false; path_lock_ok = true;
#endif
  displayed = {}; std::memset(buffers, 0, sizeof(buffers)); applies = 0; replies.clear(); scoped_replies.clear();
  yield_hook = {}; delay_hook = {}; faults = {}; worker_context = false; writes = reads = syncs = closes = 0; write_sizes.clear(); delays.clear();
  path_queries = read_opens = read_closes = prepare_calls = display_starts = 0;
}
static void reset() { disk.clear(); reboot_ram(); connection_generation = 11; g_crc32.init(); }
static MicbandSf32WallpaperStatus image(unsigned index, uint8_t seed, unsigned dimension = 64) {
  CHECK(index < 2); CHECK(dimension * dimension * 2 <= kWallpaperStaticImageBytes);
  MicbandSf32WallpaperStatus status = {}; status.active = true;
  std::snprintf(status.category, sizeof(status.category), "image");
  std::snprintf(status.title, sizeof(status.title), "image-%u", seed);
  std::snprintf(status.mark, sizeof(status.mark), "IMG"); std::snprintf(status.subtitle, sizeof(status.subtitle), "fixture image");
  status.image_width = status.image_height = uint16_t(dimension); status.image_bytes = dimension * dimension * 2;
  for (unsigned i = 0; i < status.image_bytes; ++i) buffers[index][i] = uint8_t(seed + i * 13);
  status.image_pixels = reinterpret_cast<const uint16_t *>(buffers[index]); status.image_crc32 = g_crc32.update(0, buffers[index], status.image_bytes);
  status.epoch_ms = 0xfedcba9876543210ull + seed; return status;
}
static MicbandSf32WallpaperStatus text(const char *title) {
  MicbandSf32WallpaperStatus status = {}; status.active = true;
  std::snprintf(status.category, sizeof(status.category), "today"); std::snprintf(status.title, sizeof(status.title), "%s", title);
  std::snprintf(status.mark, sizeof(status.mark), "TXT"); std::snprintf(status.subtitle, sizeof(status.subtitle), "fixture metadata"); status.epoch_ms = 123;
  return status;
}
static std::vector<uint8_t> shown_pixels() {
  const uint8_t *pixels = reinterpret_cast<const uint8_t *>(displayed.image_pixels);
  return displayed.image_bytes ? std::vector<uint8_t>(pixels, pixels + displayed.image_bytes) : std::vector<uint8_t>();
}
static void work() { worker_context = true; wallpaper_save_worker_tick(); worker_context = false; CHECK(open_handles == 0); CHECK(critical_depth == 0); }
static void save(const MicbandSf32WallpaperStatus &status, unsigned index) {
  CHECK(queue_wallpaper_save(status, uint8_t(index))); CHECK(g_wallpaper_save.busy); work(); CHECK(!g_wallpaper_save.busy);
}
static void start_consumer() {
  delay_hook = [](unsigned ms) { CHECK(ms == 20); throw StopWorker{}; };
  run_worker(); delay_hook = {};
  CHECK(g_wallpaper_worker_ready);
}
static void first_boot() {
  restore_boot_wallpaper(); CHECK(g_boot_wallpaper_prepared); CHECK(applies == 0);
  start_consumer();
}
static WallpaperDiskHeader header(int slot) { WallpaperDiskHeader result; CHECK(disk[kWallpaperSlots[slot]].size() >= sizeof(result)); std::memcpy(&result, disk[kWallpaperSlots[slot]].data(), sizeof(result)); return result; }
static void change_sequence(int slot, uint32_t sequence) {
  WallpaperDiskHeader value = header(slot); value.sequence = sequence;
  value.header_crc = g_crc32.update(0, reinterpret_cast<const uint8_t *>(&value), offsetof(WallpaperDiskHeader, header_crc));
  std::memcpy(disk[kWallpaperSlots[slot]].data(), &value, sizeof(value));
}
static unsigned passed, failed;
static void test(const char *name, const std::function<void()> &body) {
  try { reset(); body(); CHECK(open_handles == 0); ++passed; std::printf("PASS %s\n", name); }
  catch (const std::exception &error) { ++failed; std::fprintf(stderr, "FAIL %s: %s\n", name, error.what()); }
}

#ifdef MICBAND_WALLPAPER_CONTROL_HOST
#include "wallpaper_host/transfer_cases.inc"
#endif

int main() {
  test("first boot with no files keeps original factory policy and performs no writes", [] {
    first_boot(); CHECK(disk.empty()); CHECK(writes == 0); CHECK(g_wallpaper_disk_slot == -1); CHECK(!g_wallpaper_buffer_ready);
    restore_boot_wallpaper(); CHECK(applies == 0);
  });
  test("actual image save and boot restore preserve metadata pixels and active buffer", [] {
    first_boot(); const auto candidate = image(0, 7, 240); const auto expected = std::vector<uint8_t>(buffers[0], buffers[0] + candidate.image_bytes);
    save(candidate, 0); CHECK(replies.back() == "done:"); CHECK(g_wallpaper_disk_slot == 0); CHECK(g_wallpaper_disk_sequence == 1);
    CHECK(syncs == 1); CHECK(disk[kWallpaperSlots[0]].size() == 160 + candidate.image_bytes);
    CHECK(*std::max_element(write_sizes.begin(), write_sizes.end()) <= 2048); CHECK(shown_pixels() == expected);
    reboot_ram(); restore_boot_wallpaper(); CHECK(applies == 1); CHECK(displayed.restored_from_storage);
    CHECK(displayed.image_width == 240); CHECK(displayed.epoch_ms == candidate.epoch_ms); CHECK(std::strcmp(displayed.title, candidate.title) == 0);
    CHECK(g_wallpaper_active_buffer == 0); CHECK(g_wallpaper_buffer_ready); CHECK(shown_pixels() == expected); CHECK(writes == 0);
  });
  test("text save replaces previous image selection and restores no pixel pointer", [] {
    first_boot(); save(image(0, 1), 0); save(text("text-new"), 0); CHECK(g_wallpaper_disk_slot == 1); CHECK(displayed.image_pixels == nullptr);
    CHECK(disk[kWallpaperSlots[1]].size() == 160); reboot_ram(); restore_boot_wallpaper();
    CHECK(std::strcmp(displayed.title, "text-new") == 0); CHECK(displayed.image_bytes == 0); CHECK(!g_wallpaper_buffer_ready); CHECK(displayed.image_pixels == nullptr);
    CHECK(std::strcmp(displayed.category, "today") == 0); CHECK(std::strcmp(displayed.mark, "TXT") == 0);
    CHECK(std::strcmp(displayed.subtitle, "fixture metadata") == 0); CHECK(displayed.epoch_ms == 123);
    CHECK(displayed.restored_from_storage);
  });
  test("storage not ready does not classify first boot and a later ready retry restores saved image", [] {
    first_boot(); save(image(0, 19), 0); const auto expected = shown_pixels(); reboot_ram(); g_storage_ready = false;
    restore_boot_wallpaper(); CHECK(!g_boot_wallpaper_prepared); CHECK(applies == 0); CHECK(reads == 0); CHECK(writes == 0);
    CHECK(!queue_wallpaper_save(text("not-mounted"), 1)); g_storage_ready = true; restore_boot_wallpaper();
    CHECK(g_boot_wallpaper_prepared); CHECK(applies == 1); CHECK(std::strcmp(displayed.title, "image-19") == 0); CHECK(shown_pixels() == expected);
  });
  for (const std::string fault : {"path", "header_open", "header_read", "header_close", "slot_open", "slot_header", "pixels", "tail", "slot_close"}) {
    test(("boot IO " + fault + " defers all display and worker retry restores latest before starting").c_str(), [fault] {
      first_boot(); save(image(0, 22), 0); save(image(1, 23), 1); const auto expected = shown_pixels(); reboot_ram();
      if (fault == "path") faults.path_io_at = 1;
      if (fault == "header_open") faults.open_read_at = 1;
      if (fault == "header_read") faults.negative_read_at = 1;
      if (fault == "header_close") faults.close_read_at = 1;
      if (fault == "slot_open") faults.open_read_at = 3;
      if (fault == "slot_header") faults.negative_read_at = 3;
      if (fault == "pixels") faults.negative_read_at = 4;
      if (fault == "tail") faults.negative_read_at = 8;
      if (fault == "slot_close") faults.close_read_at = 3;
      unsigned retry_waits = 0;
      delay_hook = [&](unsigned ms) {
        if (ms == 5000) {
          ++retry_waits; CHECK(!g_boot_wallpaper_prepared); CHECK(applies == 0); CHECK(display_starts == 0);
          CHECK(!queue_wallpaper_save(text("during-IO"), 1));
        }
        if (ms == 20) throw StopWorker{};
      };
      run_worker(); CHECK(retry_waits == 1); CHECK(prepare_calls == 2); CHECK(display_starts == 1); CHECK(applies == 1);
      CHECK(g_boot_wallpaper_prepared); CHECK(g_wallpaper_disk_slot == 1); CHECK(std::strcmp(displayed.title, "image-23") == 0);
      CHECK(displayed.restored_from_storage); CHECK(shown_pixels() == expected); CHECK(writes == 0);
    });
  }
  test("worker first boot with no files follows caller fallback without a retry", [] {
    std::snprintf(displayed.title, sizeof(displayed.title), "factory-sentinel");
    delay_hook = [](unsigned ms) { CHECK(ms != 5000); if (ms == 20) throw StopWorker{}; };
    run_worker(); CHECK(g_boot_wallpaper_prepared); CHECK(applies == 0); CHECK(prepare_calls == 1); CHECK(display_starts == 1);
    CHECK(std::strcmp(displayed.title, "factory-sentinel") == 0); CHECK(disk.empty()); CHECK(writes == 0);
  });
  test("worker waits for recording init mount admission without issuing a competing preparation", [] {
    first_boot(); save(image(0, 27), 0); const auto expected = shown_pixels(); reboot_ram(); g_storage_ready = false;
    unsigned waits = 0;
    delay_hook = [&](unsigned ms) {
      if (ms == 5000) { ++waits; CHECK(prepare_calls == 0); CHECK(applies == 0); CHECK(display_starts == 0); g_storage_ready = true; }
      if (ms == 20) throw StopWorker{};
    };
    run_worker(); CHECK(waits == 1); CHECK(prepare_calls == 1); CHECK(display_starts == 1); CHECK(shown_pixels() == expected);
    CHECK(g_boot_wallpaper_prepared); CHECK(std::strcmp(displayed.title, "image-27") == 0); CHECK(writes == 0);
  });
  test("display cannot start until wallpaper is prepared", [] {
    CHECK(!start_prepared_boot_display()); CHECK(display_starts == 0); CHECK(!g_boot_display_started);
  });
  test("synchronous start failure is retried without reloading saved wallpaper", [] {
    first_boot(); save(image(0, 31), 0); const auto expected = shown_pixels(); reboot_ram();
    CHECK(prepare_boot_display_auth_state()); const unsigned prior_reads = reads, prior_applies = applies;
    display_start_ok = false; CHECK(!start_prepared_boot_display()); CHECK(!g_boot_display_started);
    display_start_ok = true; unsigned ticks = 0;
    delay_hook = [&](unsigned ms) { CHECK(ms == 20); if (++ticks == 5) throw StopWorker{}; };
    run_worker(); CHECK(display_starts == 2); CHECK(g_boot_display_started); CHECK(ticks == 5);
    CHECK(reads == prior_reads); CHECK(applies == prior_applies); CHECK(shown_pixels() == expected);
    CHECK(start_prepared_boot_display()); CHECK(display_starts == 2);
  });
  test("deferred display initialization retries with 5s waits then stops on success", [] {
    display_start_ok = false; unsigned waits = 0, ticks = 0;
    delay_hook = [&](unsigned ms) {
      if (ms == 5000) { CHECK(g_boot_wallpaper_prepared); CHECK(!g_boot_display_started);
        if (++waits == 3) display_start_ok = true; }
      if (ms == 20 && ++ticks == 5) throw StopWorker{};
    };
    run_worker(); CHECK(waits == 3); CHECK(ticks == 5); CHECK(display_starts == 4);
    CHECK(g_boot_display_started); CHECK(path_queries == 2); CHECK(applies == 0); CHECK(writes == 0);
  });
  test("successful boot startup is not repeated by main caller or wallpaper worker", [] {
    CHECK(prepare_boot_display_auth_state()); CHECK(start_prepared_boot_display());
    CHECK(start_prepared_boot_display()); CHECK(display_starts == 1);
    start_consumer(); save(image(0, 32), 0); const auto expected = shown_pixels(); const unsigned before_reads = reads, before_applies = applies;
    unsigned ticks = 0; delay_hook = [&](unsigned ms) { CHECK(ms == 20); if (++ticks == 5) throw StopWorker{}; };
    run_worker(); CHECK(display_starts == 1); CHECK(prepare_calls == 1); CHECK(reads == before_reads);
    CHECK(applies == before_applies); CHECK(shown_pixels() == expected);
  });
#ifdef MICBAND_WALLPAPER_CONTROL_HOST
  for (const int sign : {-1, 1}) {
    for (const unsigned slots : {0u, 1u, 2u, 3u}) {
      test(("real path classifier errno sign " + std::to_string(sign) + " slot mask " + std::to_string(slots)).c_str(), [sign, slots] {
        first_boot(); save(image(0, 33), 0); save(image(1, 34), 1);
        if (!(slots & 1u)) disk.erase(kWallpaperSlots[0]);
        if (!(slots & 2u)) disk.erase(kWallpaperSlots[1]);
        reboot_ram(); path_errno_sign = sign;
        unsigned ticks = 0; delay_hook = [&](unsigned ms) { CHECK(ms != 5000); if (ms == 20 && ++ticks == 3) throw StopWorker{}; };
        run_worker(); CHECK(g_boot_wallpaper_prepared); CHECK(g_boot_display_started); CHECK(display_starts == 1);
        CHECK(g_wallpaper_disk_slot == (slots & 2u ? 1 : (slots ? 0 : -1))); CHECK(writes == 0);
        if (slots) CHECK(std::strcmp(displayed.title, slots & 2u ? "image-34" : "image-33") == 0);
        else CHECK(applies == 0);
      });
    }
    for (const int error : {EIO, EACCES}) {
      test(("real path non-missing error stays deferred then recovers " + std::to_string(sign * error)).c_str(), [sign, error] {
        first_boot(); save(image(0, 35), 0); const auto expected = shown_pixels(); reboot_ram();
        path_errno_sign = sign; path_error_override = sign * error; unsigned waits = 0;
        delay_hook = [&](unsigned ms) {
          if (ms == 5000) { CHECK(waits == 0); ++waits; CHECK(!g_boot_wallpaper_prepared); CHECK(!g_boot_display_started);
            CHECK(applies == 0); CHECK(display_starts == 0); path_error_override = 0; }
          if (ms == 20) throw StopWorker{};
        };
        run_worker(); CHECK(waits == 1); CHECK(display_starts == 1); CHECK(shown_pixels() == expected);
      });
    }
  }
  test("real path null breaker and lock failure stay unavailable", [] {
    CHECK(micband_sf32_storage_path_status(nullptr) == -1); CHECK(path_queries == 0);
    path_breaker = true; CHECK(micband_sf32_storage_path_status(kWallpaperSlots[0]) == -1); CHECK(path_queries == 0);
    path_breaker = false; path_lock_ok = false;
    CHECK(micband_sf32_storage_path_status(kWallpaperSlots[0]) == -1); CHECK(path_queries == 0);
    path_lock_ok = true; CHECK(micband_sf32_storage_path_status(kWallpaperSlots[0]) == 0);
    disk[kWallpaperSlots[0]] = {}; wallpaper_sdk_errno = -EIO;
    CHECK(micband_sf32_storage_path_status(kWallpaperSlots[0]) == 1);
    uint32_t size = 99;
    CHECK(micband_sf32_storage_path_size(kWallpaperSlots[0], &size) == 1 && size == 0);
    disk[kWallpaperSlots[0]] = {1, 2, 3};
    CHECK(micband_sf32_storage_path_size(kWallpaperSlots[0], &size) == 1 && size == 3);
    path_error_override = -EIO;
    CHECK(micband_sf32_storage_path_size(kWallpaperSlots[0], &size) == -1 && size == 0);
    CHECK(!path_locked);
  });
#endif
  test("newest valid slot is selected independent of timestamp", [] {
    first_boot(); auto first = image(0, 2); first.epoch_ms = 999999; save(first, 0);
    auto latest = image(1, 3); latest.epoch_ms = 1; save(latest, 1); reboot_ram(); restore_boot_wallpaper();
    CHECK(g_wallpaper_disk_slot == 1); CHECK(g_wallpaper_disk_sequence == 2); CHECK(std::strcmp(displayed.title, "image-3") == 0);
  });
  for (const std::string corruption : {"header_crc", "pixels_crc", "truncate", "extra", "invalid_dimension", "unterminated_metadata", "text_with_pixels_crc"}) {
    test(("newest " + corruption + " falls back to older complete slot").c_str(), [corruption] {
      first_boot(); save(image(0, 4), 0); const auto expected = shown_pixels(); save(image(1, 5), 1);
      auto &latest = disk[kWallpaperSlots[1]];
      if (corruption == "header_crc") latest[offsetof(WallpaperDiskHeader, title)] ^= 1;
      if (corruption == "pixels_crc") latest[160 + 23] ^= 1;
      if (corruption == "truncate") latest.resize(latest.size() - 1);
      if (corruption == "extra") latest.push_back(0);
      if (corruption == "invalid_dimension") { auto value = header(1); value.width = 512; value.height = 512; value.bytes = 512 * 512 * 2;
        value.header_crc = g_crc32.update(0, reinterpret_cast<const uint8_t *>(&value), offsetof(WallpaperDiskHeader, header_crc)); std::memcpy(latest.data(), &value, sizeof(value)); }
      if (corruption == "unterminated_metadata" || corruption == "text_with_pixels_crc") {
        auto value = header(1);
        if (corruption == "unterminated_metadata") value.subtitle[47] = 'X';
        else { value.width = value.height = 0; value.bytes = 0; value.pixels_crc = 1; latest.resize(sizeof(value)); }
        value.header_crc = g_crc32.update(0, reinterpret_cast<const uint8_t *>(&value), offsetof(WallpaperDiskHeader, header_crc)); std::memcpy(latest.data(), &value, sizeof(value));
      }
      reboot_ram(); restore_boot_wallpaper(); CHECK(g_wallpaper_disk_slot == 0); CHECK(std::strcmp(displayed.title, "image-4") == 0); CHECK(shown_pixels() == expected);
    });
  }
  test("both invalid slots preserve factory fallback without rewriting them", [] {
    disk[kWallpaperSlots[0]] = {1, 2}; disk[kWallpaperSlots[1]] = std::vector<uint8_t>(160, 0); const auto before = disk;
    restore_boot_wallpaper(); CHECK(g_boot_wallpaper_prepared); CHECK(applies == 0); CHECK(disk == before); CHECK(writes == 0);
  });
  test("pending rejects image/text requests without IO or mutating submitted snapshot", [] {
    first_boot(); auto candidate = image(0, 6); CHECK(queue_wallpaper_save(candidate, 0, 0xfedcba98u)); const unsigned before = writes;
    CHECK(!queue_wallpaper_save(text("should-not-win"), 1, 42)); CHECK(!queue_wallpaper_save(candidate, 1)); CHECK(writes == before);
    CHECK(std::strcmp(g_wallpaper_save.status.title, "image-6") == 0); CHECK(g_wallpaper_save.session_id == 0xfedcba98u);
    unsigned attempts = 0; yield_hook = [&] { ++attempts; CHECK(!queue_wallpaper_save(text("yield-racer"), 1)); };
    work(); CHECK(attempts > 1); CHECK(std::strcmp(displayed.title, "image-6") == 0); CHECK(replies.back() == "done:");
    CHECK(scoped_replies.back().json.find("\"session_id\":4275878552") != std::string::npos);
  });
  test("draining retains the queue between save completion and the next sleep decision", [] {
    first_boot(); CHECK(queue_wallpaper_save(text("submitted"), 0));
    CHECK(!wallpaper_seal_for_sleep()); work(); CHECK(replies.size() == 1);
    CHECK(!queue_wallpaper_save(text("too late"), 1));
    wallpaper_cancel_sleep(); CHECK(queue_wallpaper_save(text("next"), 1)); work();
    CHECK(wallpaper_seal_for_sleep()); wallpaper_cancel_sleep();
    CHECK(!queue_wallpaper_save(text("sealed"), 0));
    wallpaper_cancel_sleep(true); CHECK(queue_wallpaper_save(text("awake"), 0)); work();
    CHECK(replies.size() == 3 && replies.back() == "done:");
  });
  test("missing worker or unprepared boot rejects without writing", [] {
    CHECK(!queue_wallpaper_save(text("early"), 0)); first_boot(); g_wallpaper_save_thread = nullptr;
    CHECK(!queue_wallpaper_save(text("no-worker"), 0)); CHECK(writes == 0); CHECK(!g_wallpaper_save.busy);
  });
  test("write failure keeps old slot and shown pixels while releasing busy", [] {
    first_boot(); save(image(0, 10), 0); const auto previous = disk[kWallpaperSlots[0]]; const auto pixels = shown_pixels();
    faults.fail_write_at = int(writes + 2); save(image(1, 11), 1);
    CHECK(disk[kWallpaperSlots[0]] == previous); CHECK(shown_pixels() == pixels); CHECK(std::strcmp(displayed.title, "image-10") == 0);
    CHECK(replies.back() == "error:storage"); CHECK(g_wallpaper_disk_sequence == 1);
    reboot_ram(); restore_boot_wallpaper(); CHECK(std::strcmp(displayed.title, "image-10") == 0);
  });
  for (const std::string fault : {"open_write", "header_short", "sync", "close_write", "readback_open", "readback_short", "readback_corrupt", "readback_close"}) {
    test(("failure " + fault + " preserves old image and cannot resurrect failed slot on reboot").c_str(), [fault] {
      first_boot(); save(image(0, 12), 0); const auto previous = disk[kWallpaperSlots[0]]; const auto pixels = shown_pixels();
      if (fault == "open_write") faults.open_write = true;
      if (fault == "header_short") faults.fail_write_at = int(writes + 1);
      if (fault == "sync") faults.sync = true;
      if (fault == "close_write") faults.close_write = true;
      if (fault == "readback_open") faults.readback_open = true;
      if (fault == "readback_short") faults.readback_short = true;
      if (fault == "readback_corrupt") faults.readback_corrupt = true;
      if (fault == "readback_close") faults.readback_close = true;
      save(image(1, 13), 1); CHECK(disk[kWallpaperSlots[0]] == previous); CHECK(shown_pixels() == pixels);
      CHECK(std::strcmp(displayed.title, "image-12") == 0); CHECK(g_wallpaper_disk_sequence == 1); CHECK(replies.back() == "error:storage");
      reboot_ram(); restore_boot_wallpaper(); CHECK(std::strcmp(displayed.title, "image-12") == 0);
    });
  }
  test("wrong incoming pixel CRC never applies or becomes newest valid record", [] {
    first_boot(); save(image(0, 14), 0); auto candidate = image(1, 15); candidate.image_crc32 ^= 1; save(candidate, 1);
    CHECK(std::strcmp(displayed.title, "image-14") == 0); CHECK(replies.back() == "error:storage"); reboot_ram(); restore_boot_wallpaper(); CHECK(std::strcmp(displayed.title, "image-14") == 0);
  });
  test("simultaneous sync and cleanup failure still leaves runtime image unchanged", [] {
    first_boot(); save(image(0, 20), 0); const auto previous = disk[kWallpaperSlots[0]]; const auto pixels = shown_pixels();
    faults.sync = true; faults.remove = true; save(image(1, 21), 1);
    CHECK(replies.back() == "error:storage"); CHECK(std::strcmp(displayed.title, "image-20") == 0); CHECK(shown_pixels() == pixels);
    CHECK(disk[kWallpaperSlots[0]] == previous); CHECK(g_wallpaper_disk_sequence == 1); CHECK(!g_wallpaper_save.busy);
    // The storage layer gave contradictory durability results and refused cleanup.
    // Runtime rollback is verified; reboot cannot be promised in this double-failure.
    CHECK(disk.count(kWallpaperSlots[1]) == 1);
  });
  test("sequence wraps and after-wrap slot outranks UINT32_MAX", [] {
    first_boot(); save(image(0, 16), 0); change_sequence(0, UINT32_MAX); reboot_ram(); restore_boot_wallpaper(); CHECK(g_wallpaper_disk_sequence == UINT32_MAX);
    start_consumer(); save(image(1, 17), 1); const uint32_t after = g_wallpaper_disk_sequence;
    CHECK(int32_t(after - UINT32_MAX) > 0); reboot_ram(); restore_boot_wallpaper(); CHECK(g_wallpaper_disk_slot == 1); CHECK(std::strcmp(displayed.title, "image-17") == 0);
  });
  test("connection generation change retains submitting generation in scoped reply and completes locally", [] {
    first_boot(); CHECK(queue_wallpaper_save(image(0, 18), 0, 0x87654321u)); yield_hook = [] { connection_generation = 12; }; work();
    CHECK(scoped_replies.size() == 1); CHECK(scoped_replies[0].generation == 11); CHECK(scoped_replies[0].requires_auth);
    CHECK(scoped_replies[0].json.find("\"session_id\":2271560481") != std::string::npos);
    CHECK(replies.back() == "done:"); CHECK(std::strcmp(displayed.title, "image-18") == 0); CHECK(g_wallpaper_disk_sequence == 1);
    reboot_ram(); restore_boot_wallpaper(); CHECK(std::strcmp(displayed.title, "image-18") == 0);
  });
  test("failed save replies with the original session and generation", [] {
    first_boot(); CHECK(queue_wallpaper_save(image(0, 24), 0, 1234567)); faults.sync = true;
    yield_hook = [] { connection_generation = 12; }; work();
    CHECK(scoped_replies.size() == 1); CHECK(scoped_replies[0].generation == 11); CHECK(scoped_replies[0].requires_auth);
    CHECK(scoped_replies[0].json.find("\"session_id\":1234567") != std::string::npos); CHECK(replies.back() == "error:storage"); CHECK(applies == 0);
  });
  test("prepared boot restore is idempotent and cannot replace a newer accepted wallpaper", [] {
    first_boot(); save(image(0, 25), 0); reboot_ram(); restore_boot_wallpaper();
    start_consumer(); save(image(1, 26), 1); const auto pixels = shown_pixels(); const unsigned before_reads = reads, before_applies = applies;
    restore_boot_wallpaper(); CHECK(reads == before_reads); CHECK(applies == before_applies);
    CHECK(g_wallpaper_disk_sequence == 2); CHECK(std::strcmp(displayed.title, "image-26") == 0); CHECK(shown_pixels() == pixels);
  });
#ifdef MICBAND_WALLPAPER_CONTROL_HOST
  test("actual stale-transfer function preserves unfinished input in the same live generation", [] {
    g_wallpaper_transfer.active = true; g_wallpaper_transfer.conn_generation = 11; g_wallpaper_transfer.session_id = 37;
    g_wallpaper_transfer.buffer = buffers[1]; g_wallpaper_transfer.total_bytes = 128;
    drop_stale_wallpaper_transfer(); CHECK(g_wallpaper_transfer.active); CHECK(g_wallpaper_transfer.session_id == 37);
    CHECK(g_wallpaper_transfer.buffer == buffers[1]); CHECK(g_wallpaper_transfer.total_bytes == 128); CHECK(path_queries == 0); CHECK(replies.empty());
  });
  test("actual stale-transfer function clears only unfinished input after generation change", [] {
    g_wallpaper_transfer.active = true; g_wallpaper_transfer.conn_generation = 11; g_wallpaper_transfer.session_id = 38;
    g_wallpaper_transfer.buffer = buffers[0]; connection_generation = 12; drop_stale_wallpaper_transfer();
    CHECK(!g_wallpaper_transfer.active); CHECK(g_wallpaper_transfer.session_id == 0); CHECK(g_wallpaper_transfer.conn_generation == 0);
    CHECK(g_wallpaper_transfer.buffer == nullptr); CHECK(path_queries == 0); CHECK(reads == 0); CHECK(writes == 0); CHECK(replies.empty());
  });
  test("actual stale-transfer function clears unfinished input when disconnected", [] {
    g_wallpaper_transfer.active = true; g_wallpaper_transfer.conn_generation = 11; g_wallpaper_transfer.session_id = 39;
    connection_generation = 0; drop_stale_wallpaper_transfer(); CHECK(!g_wallpaper_transfer.active); CHECK(g_wallpaper_transfer.session_id == 0);
    CHECK(path_queries == 0); CHECK(reads == 0); CHECK(writes == 0);
  });
  test("stale unfinished input cleanup permits the legacy text queue in a new generation", [] {
    first_boot(); g_wallpaper_transfer.active = true; g_wallpaper_transfer.conn_generation = 11; connection_generation = 12;
    drop_stale_wallpaper_transfer(); CHECK(!g_wallpaper_transfer.active); CHECK(queue_wallpaper_save(text("legacy-after-reconnect"), 1));
    work(); CHECK(std::strcmp(displayed.title, "legacy-after-reconnect") == 0); CHECK(scoped_replies.back().generation == 12);
    CHECK(replies.back() == "done:");
  });
  test("stale unfinished input cleanup never cancels an accepted busy save or changes its identity", [] {
    first_boot(); CHECK(queue_wallpaper_save(image(0, 28), 0, 7654321));
    g_wallpaper_transfer.active = true; g_wallpaper_transfer.conn_generation = 11; connection_generation = 12;
    const auto snapshot = g_wallpaper_save.status; drop_stale_wallpaper_transfer();
    CHECK(!g_wallpaper_transfer.active); CHECK(g_wallpaper_save.busy); CHECK(g_wallpaper_save.session_id == 7654321);
    CHECK(g_wallpaper_save.conn_generation == 11); CHECK(g_wallpaper_save.status.image_pixels == snapshot.image_pixels);
    CHECK(g_wallpaper_save.status.image_crc32 == snapshot.image_crc32); work();
    CHECK(std::strcmp(displayed.title, "image-28") == 0); CHECK(scoped_replies.back().generation == 11);
    CHECK(scoped_replies.back().json.find("\"session_id\":7654321") != std::string::npos); CHECK(replies.back() == "done:");
  });
  test_transfers();
#endif
  std::printf("WALLPAPER_STORE_HOST_%s %u passed, %u failed; production include directly executed\n", failed ? "FAIL" : "PASS", passed, failed);
  return failed ? 1 : 0;
}
