"""Compile production scheduler functions against a deterministic clock and BLE stub."""
from pathlib import Path
import re
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()


def function(name):
    return re.search(r"^\w+ " + name + r"\([^;\n]*\) \{.*?^\}", app, re.M | re.S).group() + "\n"


fixture = r'''
#include <cassert>
#include <cstdint>
struct MicbandSf32BleStatus { bool connected, notify_enabled; uint32_t conn_generation; };
static MicbandSf32BleStatus ble_state;
static void micband_sf32_ble_get_status(MicbandSf32BleStatus *out) { *out = ble_state; }
static bool micband_sf32_ble_is_connected() { return ble_state.connected; }
static uint32_t auth_generation;
static bool auth_transfer_allowed() {
  return auth_generation && ble_state.conn_generation == auth_generation;
}
static bool g_pair_reset_in_progress, g_storage_operation_in_progress;
static bool g_transfer_requested, g_transfer_start_ack_seen, ota;
static bool micband_ota_session_active() { return ota; }
static struct {
  bool active, start_sent, start_acked;
  unsigned spans_parts_sent, spans_parts_total, start_retry_count;
  uint32_t offset;
  struct { uint32_t data_bytes; } segment;
  bool chunk_pending;
} g_transfer_state;
static struct { bool request_pending, active; } g_status_bundle;
static struct { bool open; } g_idea;
static struct { uint32_t generation; } g_pending_sync_now;
static struct { decltype(g_pending_sync_now) request; } g_sync_now_batch;
static char g_sync_priority_recording[16], g_last_transfer_name[16];
static uint32_t g_pump_busy_backoff_until_ms, g_last_segment_closed_ms;
static constexpr unsigned kPostCloseTransferDelayMs = 2000;
static uint32_t g_last_transfer_done_wait_ms, g_transfer_ack_offset;
static constexpr unsigned kBleAckWindowBytes = 16384;
static unsigned signals, g_pcm_sem = 1;
static void rt_sem_release(unsigned) { ++signals; }

#include <cstring>
static uint32_t now_ms, g_pair_deadline_ms, g_listen_last_voice_ms;
static bool vbus, low, fast, g_vad_voiced, g_dvfs_want_high_asap;
static bool g_recording_mark_open, g_idea_toggle_requested, g_idea_toggle_in_progress;
static unsigned g_vad2_phase, g_ota_seal_state;
enum { VAD2_IDLE = 0, OTA_SEAL_IDLE = 0 };
static bool g_sniff_enabled = true, g_sniff_paused, g_sd_rail_off;
static bool g_recording_ready = true, g_capture_stopping, g_capture_paused;
static bool owner = true;
static bool capture_allowed() { return owner; }
static uint8_t g_listen_tier;
static uint32_t g_sniff_pause_started_ms, g_sniff_phase_start_ms;
static struct { bool active; } g_button_pairing;
static struct { bool busy; } g_wallpaper_save;
static bool g_ble_interaction_seen;
static bool micband_sf32_power_vbus_present() { return vbus; }
static void micband_sf32_ble_set_link_profile(uint32_t gen, bool target) {
  assert(gen == ble_state.conn_generation && ble_state.connected);
  fast = target;
}
static void micband_sf32_dvfs_request(bool want_low) { low = want_low; }
static bool micband_sf32_audio_pause() { return true; }
static bool micband_sf32_audio_resume() { return true; }
static void pcm_ring_inject_gap_ms(uint32_t) {}
static void rt_kprintf(const char *, ...) {}
using rt_base_t = int;
static int rt_hw_interrupt_disable() { return 0; }
static void rt_hw_interrupt_enable(int) {}
static bool parse_json_string_after(const char *str, const char *, char *out, size_t size) {
  if (strlen(str) >= size) return false;
  strcpy(out, str);
  return true;
}
struct LinkActivity { bool connected, cpu_busy, pairing; };
'''
production = "".join(map(function, [
    "transfer_link_ready", "transfer_work_pending", "request_transfer", "transfer_window_full", "recorder_wait_ms",
    "interactive_control", "link_profile_tick", "listen_tier_tick",
]))
tests = r'''
int main() {
  // Same scheduling path for closed hours, empty-hour notices and quick notes.
  for (int i = 0; i < 3; ++i) request_transfer();
  assert(!g_transfer_requested && !signals && recorder_wait_ms(3600000) == 50);
  g_transfer_requested = true; // disconnect between request and worker
  g_transfer_state.active = true;
  assert(!transfer_work_pending() && recorder_wait_ms(3600001) == 50);
  g_transfer_state = {};
  g_transfer_requested = false;
  ble_state = {true, false, 2};
  request_transfer();
  assert(!transfer_work_pending() && recorder_wait_ms(0) == 50);
  ble_state.notify_enabled = true;
  auth_generation = 1;
  assert(!transfer_work_pending());
  auth_generation = 2;
  request_transfer();
  assert(signals == 2 && transfer_work_pending() && recorder_wait_ms(5) == 1);
  g_last_segment_closed_ms = UINT32_MAX - 1990;
  assert(recorder_wait_ms(8) == 50 && recorder_wait_ms(9) == 1);
  g_last_segment_closed_ms = 0;
  g_pump_busy_backoff_until_ms = 4;
  assert(recorder_wait_ms(UINT32_MAX - 9) == 14 && recorder_wait_ms(4) == 1);
  g_pump_busy_backoff_until_ms = 0;
  g_idea.open = true;
  assert(recorder_wait_ms(8) == 50);
  g_sync_now_batch.request.generation = 2;
  assert(recorder_wait_ms(8) == 1);
  g_sync_now_batch = {};
  g_idea.open = false;
  g_transfer_state.active = g_transfer_state.start_sent = true;
  assert(recorder_wait_ms(9) == 50);
  g_transfer_state.spans_parts_total = 1;
  assert(recorder_wait_ms(10) == 1);
  g_transfer_state.spans_parts_sent = 1;
  g_transfer_start_ack_seen = true;
  assert(recorder_wait_ms(11) == 1);
  g_transfer_state = {};
  g_last_transfer_name[0] = 'x';
  assert(recorder_wait_ms(12) == 50);
  g_last_transfer_name[0] = 0;
  g_status_bundle.request_pending = true;
  assert(recorder_wait_ms(13) == 50);
  g_status_bundle = {};
  ota = true;
  assert(recorder_wait_ms(14) == 50);
  ota = false;
  g_transfer_requested = false;
  assert(!interactive_control("status_request") && !interactive_control("ack"));
  assert(interactive_control("sync_now") && interactive_control("auth_begin") &&
         interactive_control("arm_ota") && interactive_control("wallpaper"));
  auto advance = [](uint32_t elapsed) {
    now_ms += elapsed;
    listen_tier_tick(now_ms, link_profile_tick(now_ms));
  };
  now_ms = UINT32_MAX - 30500;
  advance(0); assert(!low && fast);
  advance(14999); assert(!low && fast);
  advance(1); assert(!low && !fast);
  advance(44999); assert(!low && !fast);
  advance(1); assert(low && !fast);
  for (int i=0; i<31; ++i) {
    g_ble_interaction_seen = interactive_control("status_request");
    advance(30000);
    assert(!fast && low && !g_sniff_paused && g_listen_tier == 0);
  }
  g_vad_voiced = true;
  advance(1); assert(!low && !fast);
  g_vad_voiced = false;
  advance(60000); assert(low);
  g_ble_interaction_seen = true;
  advance(1); assert(!low && fast);
  advance(3000); assert(!fast);
  advance(57000); assert(low);
  g_transfer_requested = true;
  advance(1); assert(!low && fast);
  g_transfer_state.active = true;
  g_transfer_state.start_retry_count = 3;
  advance(60000); assert(low && !fast);
  g_transfer_state.start_acked = true;
  advance(1); assert(!low && fast);
  g_transfer_state.offset = kBleAckWindowBytes;
  g_transfer_state.segment.data_bytes = kBleAckWindowBytes + 1;
  assert(recorder_wait_ms(now_ms) == 50);
  advance(1); assert(fast);
  advance(60000); assert(low && !fast);
  g_transfer_ack_offset = 1;
  assert(recorder_wait_ms(now_ms) == 1);
  advance(1); assert(!low && fast);
  g_transfer_requested = false;
  g_transfer_state = {};
  advance(60000); assert(low);
  ota = true;
  advance(1); assert(!low && fast);
  ota = false;
  vbus = true;
  advance(60000); assert(!low && !fast);
  vbus = false;
  advance(60000); assert(low);
  ble_state.connected = false;
  request_transfer();
  advance(1); assert(low && !g_listen_tier);
  advance(299998); assert(!g_listen_tier);
  advance(1); assert(g_listen_tier == 1);
  for (int i=0; i<60000; ++i) advance(10);
  assert(g_listen_tier == 2);
  advance(250); assert(g_sniff_paused);
  // Plugging in must not resume capture after revocation.
  owner = false;
  vbus = true;
  advance(1000); assert(g_sniff_paused);
  vbus = false;
  owner = true;
  g_dvfs_want_high_asap = true;
  advance(1); assert(!low && !g_sniff_paused && !g_listen_tier);
  advance(60000); assert(low);
  ble_state.connected = true;
  ++ble_state.conn_generation;
  advance(1); assert(!low && fast && !g_sniff_paused && !g_listen_tier);
  advance(60000); assert(low && !fast);
  ++ble_state.conn_generation; // rapid reconnect between two main-loop polls
  advance(1); assert(!low && fast);
  g_button_pairing.active = true;
  advance(90000); assert(!low && fast);
}
'''
with tempfile.TemporaryDirectory(prefix="dayotag-idle-") as tmp:
    path = Path(tmp)
    (path / "test.cpp").write_text(fixture + production + tests)
    subprocess.run(["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", str(src),
                    str(path / "test.cpp"), "-o", str(path / "test")], check=True)
    subprocess.run([str(path / "test")], check=True)
print("IDLE_POWER_HOST_PASS")
