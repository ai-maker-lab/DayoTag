// Execute the production BLE handlers, mbwall and scheduled shutdown checks.
// Only external operations are simulated. Stop at the power-off boundary.
#include "../../src/micband_night_wake.h"
#include "../../src/micband_epd_cleanup_policy.h"

static constexpr uint64_t night = 1767225600000ull + 15 * 3600000u;
static uint64_t epoch = night;
static uint32_t g_shutdown_rewake_ms, g_night_drill_at_ms, g_pair_deadline_ms;
static bool g_recorder_running, g_shutdown_requested, g_night_config_ready = true, g_night_shutdown_enabled;
static bool g_transfer_requested, g_storage_operation_in_progress, g_pair_reset_in_progress;
static bool intent_ok, manual_override, g_capture_stopping;
static int g_pcm_sem, stops, shutdowns, intents, cleanups;
static std::function<void()> intent_hook, buffer_hook, clock_hook;
struct Operation { bool pending, in_progress; };
static Operation g_night_operation, g_pending_ack;
#ifdef MICBAND_HW_V2
static Operation g_buzzer_operation;
#endif
static struct { bool active; } g_transfer_state, g_button_pairing;
static struct { bool open; } g_idea;
using rt_base_t = int;
int rt_hw_interrupt_disable() { return critical_depth++; }
void rt_hw_interrupt_enable(int previous) { CHECK(--critical_depth == previous); }
bool micband_ota_session_active() { return false; }
bool auth_transfer_allowed() { return true; }
bool transfer_link_ready() { return connection_generation != 0; }
void rt_sem_release(int) {}
void low_battery_finalize() { CHECK(!critical_depth); ++shutdowns; }
extern "C" void micband_sf32_idle_deep_wfi_enable(bool) {}
extern "C" bool micband_sf32_power_orderly_shutdown_in_progress() { return false; }
extern "C" bool micband_sf32_audio_stop() { CHECK(!critical_depth && g_capture_stopping); ++stops; return true; }
extern "C" bool micband_sf32_power_night_begin(uint16_t, uint16_t) {
  CHECK(!critical_depth); ++intents;
  if (intent_hook) intent_hook();
  return intent_ok;
}
extern "C" bool micband_sf32_power_night_override(uint64_t, uint16_t, uint16_t) { return manual_override; }
extern "C" const MicbandPhoneZone *micband_sf32_phone_zone() { static MicbandPhoneZone z = {480, 480, 0}; return &z; }
extern "C" uint64_t micband_sf32_clock_epoch_ms() { CHECK(!critical_depth); if (clock_hook) clock_hook(); return epoch; }
extern "C" bool micband_sf32_power_read_battery(MicbandSf32BatteryStatus *battery) {
  CHECK(!critical_depth); battery->available = true; battery->millivolt = 3800; return true;
}
extern "C" void micband_sf32_display_request_wallpaper_cleanup() { ++cleanups; }
extern "C" bool micband_sf32_display_wallpaper_buffer_in_use(const uint16_t *pixels) {
  CHECK(!critical_depth); if (buffer_hook) buffer_hook();
  return pixels && pixels == displayed.image_pixels;
}
#include "wallpaper_transfer_functions_under_test.inc"

struct Picture {
  uint8_t bytes[8192];
  uint32_t crc;
  Picture() { memset(bytes, 0xab, sizeof(bytes)); crc = g_crc32.update(0, bytes, sizeof(bytes)); }
  void frame(uint8_t op, uint32_t id = 42, uint32_t offset = 0) const {
    uint8_t p[143] = {'M', 'B', 'W', 'P', op};
    auto put = [&](unsigned pos, uint32_t v, unsigned n = 4) {
      for (unsigned i = 0; i < n; ++i) p[pos + i] = v >> (8 * i);
    };
    put(5, id);
    if (op == 1) { put(9, 64, 2); put(11, 64, 2); put(13, sizeof(bytes)); put(17, crc); }
    if (op == 2) { put(9, offset); put(13, 128, 2); memcpy(p + 15, bytes + offset, 128); }
    if (op == 3) { put(9, sizeof(bytes)); put(13, crc); }
    handle_wallpaper_image_control(p, op == 1 ? 21 : op == 2 ? sizeof(p) : 17);
  }
  void fill(unsigned offset = 0) const {
    for (; offset < sizeof(bytes); offset += 128) frame(2, 42, offset);
  }
};

static void tick_after(uint32_t ms) { now_ms += ms; night_shutdown_tick(); }
static void begin_night() {
  static uint32_t base;
  first_boot(); now_ms = (base += 2000000u);
  epoch = night; g_night_shutdown_enabled = intent_ok = true; manual_override = false;
  g_capture_stopping = false;
  stops = shutdowns = intents = 0;
  intent_hook = {}; buffer_hook = {}; clock_hook = {};
}
static bool last_status(const char *word) { return !controls.empty() && controls.back().find(word) != std::string::npos; }

static void test_transfers() {
  test("no consumer or 12 display failures reject both inputs, recovery accepts only new work", [] {
    first_boot(); save(image(0, 55), 0); const auto old = disk; reboot_ram();
    CHECK(prepare_boot_display_auth_state()); CHECK(g_wallpaper_save_thread); Picture p;
    auto rejected = [&] {
      const auto before = controls.size();
      p.frame(1); CHECK(last_status("storage_busy")); CHECK(!g_wallpaper_transfer.active);
      handle_wallpaper_control("{}"); CHECK(last_status("storage_busy"));
      CHECK(controls.size() == before + 2 && !g_wallpaper_save.busy && !writes && replies.empty() && disk == old);
    };
    CHECK(start_prepared_boot_display()); rejected(); // A thread handle and a display are not a consumer.
    reboot_ram(); CHECK(prepare_boot_display_auth_state()); display_start_ok = false; unsigned waits = 0;
    delay_hook = [&](unsigned ms) {
      if (ms == 20) throw StopWorker{};
      CHECK(ms == 5000); rejected(); CHECK(++waits <= 12); if (waits == 12) display_start_ok = true;
    };
    run_worker(); delay_hook = {};
    CHECK(waits == 12 && display_starts == 13 && !writes && replies.empty());
    p.frame(1); CHECK(last_status("\"start\"")); p.fill(); p.frame(3); work();
    CHECK(syncs == 1 && replies.size() == 1 && replies[0] == "done:");
    CHECK(g_wallpaper_disk_slot == 1 && disk[kWallpaperSlots[0]] == old.at(kWallpaperSlots[0]));
  });
  test("idle expiry across tick wrap, alien sessions do not cancel or extend the live input", [] {
    first_boot(); Picture p; now_ms = UINT32_MAX - 99; p.frame(1);
    now_ms += 29999; p.frame(2); CHECK(g_wallpaper_transfer.received_bytes == 128);
    now_ms += 29999; p.frame(3, 43); p.frame(2, 43); CHECK(g_wallpaper_transfer.received_bytes == 128);
    ++now_ms; p.frame(2, 42, 128); CHECK(!g_wallpaper_transfer.active && last_status("storage_busy"));
    const auto count = controls.size(); p.frame(3); CHECK(controls.size() == count && !g_wallpaper_save.busy);
    p.frame(1); p.frame(2); now_ms += 3000000; handle_wallpaper_control("{}"); work();
    CHECK(replies.size() == 1 && !displayed.image_bytes);
  });
  test("continuous reception outside sleep has no total limit, stale END cannot save", [] {
    first_boot(); Picture p; p.frame(1);
    for (unsigned i = 0; i < sizeof(p.bytes); i += 128) { now_ms += 20000; p.frame(2, 42, i); }
    CHECK(g_wallpaper_transfer.received_bytes == sizeof(p.bytes));
    clock_hook = [] { ++connection_generation; }; p.frame(3); clock_hook = {};
    CHECK(!g_wallpaper_save.busy && !writes && controls.size() == 1);
    p.frame(1);
    for (unsigned i = 0; i < sizeof(p.bytes); i += 128) { now_ms += 20000; p.frame(2, 42, i); }
    p.frame(3); work(); CHECK(replies.size() == 1 && displayed.image_bytes == sizeof(p.bytes));
  });
  for (bool at_limit : {false, true}) {
    test(at_limit ? "END at 600s refused before next tick" : "END at 599999ms protects save through reply", [=] {
      begin_night(); Picture p; p.frame(1); p.frame(2); night_shutdown_tick();
      CHECK(!intents);
      for (unsigned i = 1; i <= 23; ++i) {
        tick_after(25000); CHECK(!intents);
        p.frame(1, 50); CHECK(last_status("storage_busy"));
        p.frame(2, 42, i * 128); CHECK(g_wallpaper_transfer.received_bytes == (i + 1) * 128);
      }
      now_ms += 24999; p.fill(24 * 128);
      if (at_limit) clock_hook = [] { ++now_ms; };
      p.frame(3); clock_hook = {};
      if (at_limit) {
        CHECK(!g_wallpaper_save.busy && !writes && last_status("storage_busy"));
      } else {
        CHECK(g_wallpaper_save.busy); connection_generation = 12;
        unsigned checks = 0;
        auto check = [&] {
          tick_after(++checks == 1 ? 601000 : 1000);
          CHECK(g_wallpaper_save.busy && !intents && !stops && !shutdowns);
          handle_wallpaper_control("{}"); CHECK(last_status("busy"));
        };
        yield_hook = sync_hook = reply_hook = check;
        work(); CHECK(checks == 10 && syncs == 1 && !g_wallpaper_save.busy);
        CHECK(scoped_replies.size() == 1 && scoped_replies[0].generation == 11);
        CHECK(scoped_replies[0].json.find("\"session_id\":42") != std::string::npos);
        CHECK(replies.size() == 1 && replies[0] == "done:");
      }
      tick_after(1000); CHECK(shutdowns == 1 && stops == 1 && intents == 1);
      CHECK(g_shutdown_rewake_ms == 8u * 3600000u);
    });
  }
  test("failed sleep intent cannot revive a timed-out transfer", [] {
    begin_night(); Picture p; p.frame(1); night_shutdown_tick();
    for (unsigned i = 0; i < 23; ++i) { now_ms += 25000; p.frame(2, 42, i * 128); }
    p.fill(23 * 128); intent_ok = false; tick_after(25000);
    CHECK(intents == 1 && !stops && g_wallpaper_transfer.active);
    p.frame(3); CHECK(!g_wallpaper_save.busy && !writes && last_status("storage_busy"));
    handle_wallpaper_control("{}"); CHECK(g_wallpaper_save.busy); work(); CHECK(replies.size() == 1 && replies[0] == "done:");
  });
  test("failed sync keeps previous slot and hands off one scoped error before sleep", [] {
    begin_night(); save(image(0, 88), 0); const auto old = disk;
    replies.clear(); scoped_replies.clear(); Picture p; p.frame(1); p.fill(); p.frame(3); faults.sync = true;
    sync_hook = [] { connection_generation = 0; tick_after(1000); CHECK(!intents); };
    reply_hook = [] { tick_after(601000); CHECK(!intents && !stops && g_wallpaper_save.busy); };
    work(); CHECK(!g_wallpaper_save.busy && disk == old);
    CHECK(scoped_replies.size() == 1 && scoped_replies[0].generation == 11);
    CHECK(replies.size() == 1 && replies[0] == "error:storage");
    tick_after(1000); CHECK(intents == 1 && shutdowns == 1);
  });
  test("sleep races START, intent failure reopens, successful seal excludes both kinds", [] {
    begin_night(); Picture p; intent_ok = false;
    intent_hook = [&] {
      p.frame(1); CHECK(last_status("storage_busy"));
      handle_wallpaper_control("{}"); CHECK(last_status("storage_busy"));
    };
    night_shutdown_tick(); CHECK(intents == 1 && !stops && !shutdowns);
    handle_wallpaper_control("{}"); CHECK(g_wallpaper_save.busy); work();
    intent_ok = true; buffer_hook = [] { tick_after(1000); };
    p.frame(1); buffer_hook = {}; intent_hook = {};
    CHECK(intents == 2 && shutdowns == 1 && stops == 1 && !g_wallpaper_transfer.active);
    CHECK(last_status("storage_busy")); handle_wallpaper_control("{}"); CHECK(!g_wallpaper_save.busy);
  });
  test("scheduled gates and override release drain, stale input cannot pin sleep", [] {
    begin_night(); Picture p; p.frame(1); tick_after(1000);
    tick_after(100); p.frame(1, 43); CHECK(last_status("storage_busy"));
    manual_override = true; tick_after(1000); p.frame(1, 43); CHECK(last_status("\"start\""));
    manual_override = false; tick_after(1000);
    g_pending_ack.pending = true; tick_after(1000); p.frame(1); CHECK(last_status("\"start\""));
    g_pending_ack.pending = false; g_transfer_state.active = true; tick_after(30000);
    CHECK(!intents); g_transfer_state.active = false; tick_after(1000); CHECK(shutdowns == 1);
    CHECK(g_wallpaper_transfer.active); p.frame(3); CHECK(!g_wallpaper_save.busy && !writes);
  });
#ifdef MICBAND_HW_V2
  test("cleanup skips live input once and ignores abandoned or disconnected input without touching pixels", [] {
    begin_night(); Picture p; g_night_shutdown_enabled = false; epoch += 55u * 60000u;
    p.frame(1); p.frame(2); run_clean_tick(); CHECK(!cleanups);
    now_ms += 3000000; run_clean_tick(); CHECK(!cleanups);
    CHECK(g_wallpaper_transfer.active && micband_sf32_app_wallpaper_cleanup_allowed());
    epoch += 86400000; now_ms += 1000; run_clean_tick(); CHECK(cleanups == 1);
    p.frame(1); CHECK(!micband_sf32_app_wallpaper_cleanup_allowed());
    connection_generation = 0; CHECK(micband_sf32_app_wallpaper_cleanup_allowed());
    CHECK(g_wallpaper_transfer.active); connection_generation = 13;
    handle_wallpaper_control("{}"); CHECK(!micband_sf32_app_wallpaper_cleanup_allowed());
    work(); CHECK(micband_sf32_app_wallpaper_cleanup_allowed());
  });
#endif
}
