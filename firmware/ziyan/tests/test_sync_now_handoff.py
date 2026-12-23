"""Verify a reconnect cannot consume a new sync request while the previous batch closes."""
from pathlib import Path
import re
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()


def function(name):
    return re.search(r"^(?:static )?\w+ " + name + r"\([^;\n]*\) \{.*?^\}", app, re.M | re.S).group() + "\n"


fixture = r'''
#include <cassert>
#include <cstdint>
#include <cstring>
#include "micband_sf32_platform.h"
static MicbandSf32BleStatus ble_state;
void micband_sf32_ble_get_status(MicbandSf32BleStatus *out) { *out = ble_state; }
bool micband_sf32_ble_is_connected() { return ble_state.connected; }
static uint32_t auth_generation;
static bool auth_transfer_allowed() {
  return micband_sf32_ble_is_connected() && auth_generation && ble_state.conn_generation == auth_generation;
}
static bool g_pair_reset_in_progress, g_storage_operation_in_progress;
static bool g_transfer_requested, g_capture_paused, g_recording_ready = true;
bool storage_backoff_active() { return false; }
bool valid_epoch_ms(uint64_t) { return true; }
uint64_t micband_sf32_clock_epoch_ms() { return 1800000000000ULL; }
bool transfer_skip_matches(const MicbandSf32FileInfo *, void *) { return false; }
struct PendingSyncNow { char request_id[37]; uint32_t generation; bool batch; };
static PendingSyncNow g_pending_sync_now;
static bool g_transfer_abort_requested, ledger_busy;
static bool pending_ack_busy() { return ledger_busy; }
static struct TransferProgress {
  unsigned count;
  bool legacy_used;
  char last_request_id[37];
} g_transfer_progress;
static unsigned critical, scans, replies;
static void rt_enter_critical() { ++critical; }
static void rt_exit_critical() { assert(critical); --critical; }
static void request_transfer(void);
static bool queue_current_recording(bool &has_audio, bool *) {
  assert(!critical); ++scans; has_audio = false; request_transfer(); return true;
}
static struct { const char *name; uint32_t data_bytes, crc; bool open; } g_segment, g_idea;
static const char kStorageRoot[] = "/micband";
MicbandSf32AudioScanResult micband_sf32_storage_scan_pending_audio(
    const char *, const char *, const char *, MicbandSf32FileSkipCallback, void *, MicbandSf32FileInfo *) {
  assert(false && "batch handoff must not rescan before the pump");
  return MICBAND_SF32_AUDIO_SCAN_ERROR;
}
namespace micband_reply {
  enum { kBufferSize = 64 };
  static bool format_request_result(char *, size_t, const char *, const char *, const char *) { return true; }
  static bool format_sync_now_result(char *, size_t, const char *, const char *, uint32_t, uint32_t) { return true; }
}
static bool send_or_queue_control_reply(const char *, uint32_t generation, bool) {
  assert(!critical && generation == ble_state.conn_generation); ++replies; return true;
}
static struct { decltype(g_pending_sync_now) request; bool checkpoint_blocked; } g_sync_now_batch;
static unsigned signals, g_pcm_sem = 1;
static void rt_sem_release(unsigned) { ++signals; }

static void rt_kprintf(const char *, ...) {}
'''
production = function("request_transfer") + function("apply_sync_now")
tests = r'''
int main() {
  ble_state.connected = ble_state.notify_enabled = true;
  ble_state.conn_generation = 2;
  // New sync_now races the old generation's asynchronous close. No ready
  // or completion for the old generation may consume this request.
  auth_generation = ble_state.conn_generation;
  g_pending_sync_now.generation = auth_generation;
  g_pending_sync_now.batch = true;
  g_transfer_abort_requested = true;
  apply_sync_now();
  assert(!critical && !scans && !replies && g_pending_sync_now.generation == auth_generation);
  g_transfer_abort_requested = false;
  ledger_busy = true;
  apply_sync_now();
  assert(!critical && !scans && !replies && g_pending_sync_now.generation == auth_generation);
  ledger_busy = false;
  apply_sync_now();
  assert(!critical && scans == 1 && replies == 1 && g_transfer_requested && signals == 1);
  assert(!g_pending_sync_now.generation && g_sync_now_batch.request.generation == auth_generation);
  g_pending_sync_now.generation = auth_generation - 1;
  apply_sync_now();
  assert(!critical && scans == 1 && replies == 1 && !g_pending_sync_now.generation);
}
'''
with tempfile.TemporaryDirectory(prefix="dayotag-sync-handoff-") as tmp:
    path = Path(tmp)
    (path / "rtconfig.h").touch()
    (path / "test.cpp").write_text(fixture + production + tests)
    subprocess.run(["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", tmp, "-I", str(src),
                    str(path / "test.cpp"), "-o", str(path / "test")], check=True)
    subprocess.run([str(path / "test")], check=True)
print("SYNC_NOW_HANDOFF_HOST_PASS")
