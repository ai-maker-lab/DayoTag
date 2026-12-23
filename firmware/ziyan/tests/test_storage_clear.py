"""Exercise the recording clear worker and its storage reads on an in-memory volume."""
import json
import os
from pathlib import Path
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
port = (src / "micband_sf32_platform_port.c").read_text()
app = (src / "micband_sf32_app.cpp").read_text()


def section(source, start, end):
    at = source.index(start)
    return source[at:source.index(end, at)]


host = r'''
#include "micband_sf32_platform.h"
#include "micband_button_pairing_policy.h"
#include "micband_control_reply_protocol.h"
#include "micband_storage_clear_policy.h"
#include <cassert>
#include <cerrno>
#include <cstdlib>
#include <map>
#include <string>
#include <vector>
#define RT_NULL nullptr
#define O_RDONLY 0
#define O_BINARY 0
#define O_RDWR 1
#define O_CREAT 2
#define O_TRUNC 4
#define DT_DIR 2
#define format_path snprintf
using std::string;
const char *kStorageRoot = ".";
std::map<string, string> files;
string fault, input;
// The first two walks are INFO and the sealed recheck. Then come audio and orphan cleanup.
int pass, locked, handles, truncates, unlinks;
bool fail(const char *kind) {
  if (fault != kind) return false;
  errno = -EIO;
  return true;
}
bool storage_lock(int id) { assert(!locked); locked = id; return true; }
void storage_unlock() { assert(locked && !handles); locked = 0; }
bool storage_breaker_blocked() { return false; }
void storage_note_result(bool ok) {
  if (fault == "lock-peer" || fault == "open-revoke") assert(ok);
}
struct dirent { char d_name[64]; int d_type; };
struct DIR { std::vector<dirent> entries; size_t i; } dir;
DIR *opendir(const char *) {
  assert(locked);
  ++pass;
  if ((pass == 3 && fail("clear-open")) || (pass == 4 && fail("orphan-open"))) return nullptr;
  dir = {};
  for (auto &file : files) {
    dirent entry = {};
    strcpy(entry.d_name, file.first.c_str());
    dir.entries.push_back(entry);
  }
  ++handles;
  return &dir;
}
dirent *readdir(DIR *d) {
  if (pass <= 2 && d->i == 2 && fail("directory")) return nullptr;
  if (pass == 3 && d->i == 2 && (fail("clear-read") || fault == "short")) return nullptr;
  if (pass == 4 && fail("orphan-read")) return nullptr;
  return d->i == d->entries.size() ? nullptr : &d->entries[d->i++];
}
int closedir(DIR *) {
  --handles;
  return fail(pass <= 2 ? "dir-close" : pass == 3 ? "clear-close" : "orphan-close") ? -1 : 0;
}
struct stat { int st_size; };
int stat(const char *p, struct stat *st) {
  if (string(p+2) == "B.opus" && (pass <= 2 ? fail("stat") : fail("clear-stat"))) return -1;
  if (!files.count(p+2)) { errno = -ENOENT; return -1; }
  st->st_size = files.at(p+2).size();
  if (pass == 3 && fault == "bytes") ++st->st_size;
  return 0;
}
int access(const char *p, int) {
  if (pass == 4 && fail("orphan-stat")) return -1;
  struct stat st;
  return stat(p, &st);
}
int unlink(const char *p) {
  assert(locked == 15);
  if (string(p+2) == "B.opus" && (fail("unlink") || fault == "orphan-stat")) return -1;
  if (!files.erase(p+2)) { errno = -ENOENT; return -1; }
  ++unlinks;
  return 0;
}
int open(const char *p, int flags, int) {
  bool ack = string(p+2) == "ACKED.txt";
  if (flags & O_TRUNC) {
    assert(ack && locked == 15);
    ++truncates;
    files[p+2].clear();
  }
  if (!files.count(p+2)) { errno = -ENOENT; return -1; }
  input = files.at(p+2);
  ++handles;
  return ack ? 1 : 2;
}
int read(int fd, char *out, size_t n) {
  if (fail(fd == 1 ? "ack-read" : "crc-read")) return -1;
  const auto count = input.copy(out, n);
  input.erase(0, count);
  return count;
}
int close(int fd) { --handles; return fail(fd == 1 ? "ack-close" : "crc-close") ? -1 : 0; }
int fsync(int) { return 0; }
'''
host += section(port, "static bool ends_with(", "static bool parse_json_string(")
host += section(port, "static bool parse_crc32_text(", "int micband_sf32_storage_acked_name_status(")
host += section(port, "static bool remove_file_if_exists(", "static bool prune_sidecar(")
host += section(port, "static uint64_t micband_snapshot_hash_bytes(", "bool micband_sf32_storage_ensure_free_ex(")
host += section(app, "constexpr uint32_t kTransferSkipCapacity", "// Recorder worker only.")
host += section(app, "enum StorageOperationType {", "struct PendingNightOperation {")
host += r'''
int rt_hw_interrupt_disable() { return 0; }
void rt_hw_interrupt_enable(int) {}
using rt_base_t = int;
void rt_kprintf(const char *, ...) {}
bool auth_transfer_allowed() { return fault != "open-revoke" || pass < 3; }
struct IdleRecovery { bool stop() { return true; } } g_recovery;  // No recovery reader in this fixture.
bool pending_ack_busy() { return false; }
bool micband_sf32_idea_recording_data_active() { return false; }
bool micband_sf32_audio_pause() { return true; }
bool g_capture_paused, g_transfer_requested, g_transfer_retry_requested;
bool g_transfer_abort_requested, g_transfer_abort_no_requeue, g_ack_persist_blocked;
int g_vad2_confirm_count, g_vad2_confirm_head, g_vad2_confirm_mark, g_vad2_backfill_active;
int g_vad_frame_fill, g_vad_open_history, g_pending_ack;
int g_last_transfer_done_wait_ms, g_last_transfer_size, g_last_transfer_crc32;
char g_sync_priority_recording[64], g_last_transfer_name[64];
struct { bool open; const char *name; unsigned sequence; } g_segment = {false, "B.opus", 1};
const int kRecorderDrainSamples = 1;
void micband_sf32_ble_get_status(MicbandSf32BleStatus *s) {
  s->connected = true;
  const bool changed = (fault == "peer" && pass >= 2) ||
      (fault == "lock-peer" && locked == 15) ||
      (fault == "commit-peer" && truncates);
  s->conn_generation = changed ? 10 : 9;
}
MicbandSf32BleNotifyResult try_notify_json_scoped(const char *json, uint32_t) {
  puts(json);
  return MICBAND_SF32_BLE_NOTIFY_OK;
}
bool queue_protocol_event_scoped(const char *, uint32_t, bool) { abort(); }
bool drain_pcm_ring(int) {
  if (fault == "drain") g_segment.sequence += 2;
  return false;
}
void close_transfer_state() {}
void vad_gate_close() {}
bool close_segment() {
  g_segment.open = false;
  if (fault == "growth") files["B.opus"] += "tail";
  return true;
}
bool storage_resume_after_clear_preflight() { g_capture_paused = false; return true; }
'''
host += section(app, "void deliver_worker_json(const char *json, uint32_t expected_generation) {", "void storage_audio_resume_retry_tick(")
host += section(app, "micband_policy::StorageSnapshot storage_snapshot_from_info(", "bool storage_resume_after_clear_preflight(")
host += section(app, "void storage_operation_worker_tick(", "void night_operation_finish(")
host += r'''
void run(StorageOperationType type, int count) {
  g_storage_operation.type = type;
  g_storage_operation.conn_generation = 9;
  strcpy(g_storage_operation.request_id, "123e4567-e89b-12d3-a456-426614174000");
  g_storage_operation.expected_files = count;
  g_storage_operation.expected_unsynced = fault == "no-ack" ? count : count > 1;
  g_storage_operation.expected_bytes = count * 5;
  storage_operation_worker_tick();
  assert(!g_storage_operation_in_progress && !g_capture_paused && !locked && !handles);
}
int main(int argc, char **argv) {
  assert(argc == 2);
  string mode = argv[1];
  files = {{"A.opus","audio"},{"A.opus.crc","abc"},{"ACKED.txt","A.opus\n"},{"B.opus","audio"}};
  g_segment.open = mode == "growth" || mode == "swap" || mode == "drain";
  const bool wip = mode == "wip" || mode == "wip-unlink";
  if (wip) {
    files["B.opus.wip"] = "";
    files["device.cfg"] = "keep";
    if (mode == "wip-unlink") mode = "unlink";
  }
  if (mode == "empty") files.clear();
  if (mode == "orphan-stat") files["B.opus.start"] = "start";
  if (mode == "late") files.erase("B.opus");
  if (mode == "no-ack") files.erase("ACKED.txt");
  fault = mode == "twice" ? "stat" : mode;
  run(STORAGE_OP_INFO, 0);
  if (mode == "late") { files["B.opus"] = "audio"; fault = "stat"; }
  if (mode == "swap") g_segment.sequence += 2;  // A -> another part -> A with equal size.
  if (mode == "crc-change") files["A.opus.crc"] = "def";
  // Repeat the old faulty count for the two cases that used to hide B.
  const bool one = mode == "twice" || mode == "late";
  const bool expired = mode == "lock-peer" || mode == "open-revoke";
  g_ack_persist_blocked = expired || mode == "commit-peer";
  g_retention.count = g_retention.replay_generation = 1;
  g_transfer_skips[0].used = true;
  run(STORAGE_OP_CLEAR, one ? 1 : mode == "empty" ? 0 : 2);
  if (mode == "commit-peer" || mode == "normal" || mode == "empty") {
    assert(!g_retention.count && !g_retention.replay_generation && !g_transfer_skips[0].used);
  } else if (expired || mode == "unlink" || mode == "clear-close") {
    assert(g_retention.count && g_retention.replay_generation && g_transfer_skips[0].used);
  }
  if (expired) {
    assert(!truncates && !unlinks && !g_last_storage_info_valid && !g_last_storage_clear_result[0]);
    assert(g_ack_persist_blocked && files.at("ACKED.txt") == "A.opus\n");
    fault.clear();
    run(STORAGE_OP_CLEAR, 2);  // Reauthorization must not revive the consumed ticket.
  }
  if (mode == "commit-peer") {
    assert(!g_ack_persist_blocked && g_last_storage_clear_generation == 9);
    assert(strstr(g_last_storage_clear_result, "\"status\":\"ok\""));
  }
  if (mode == "orphan-stat") assert(files.count("B.opus.start"));
  if (wip) {
    assert(files.count("B.opus") == (mode == "unlink"));
    assert(files.count("B.opus.wip") == files.count("B.opus"));
    assert(files.count("device.cfg") && files.at("device.cfg") == "keep");
  }
  printf("%d %d %zu\n", truncates, unlinks, files.count("B.opus"));
}
'''
with tempfile.TemporaryDirectory(prefix="micband-clear-") as tmp:
    binary = Path(tmp) / "clear"
    (Path(tmp) / "rtconfig.h").touch()
    subprocess.run([os.environ.get("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
                    "-Wno-unused-function", "-I", tmp, "-I", src, "-x", "c++", "-", "-o", binary],
                   input=host, text=True, check=True, timeout=20)

    def check(case, preview, final, deleted=0):
        a, *replies, calls = subprocess.check_output([binary, case], text=True, timeout=5).splitlines()
        info = json.loads(a)
        writes = tuple(map(int, calls.split()))  # Ledger truncates, unlinks, B still present.
        if final is None:
            assert info["status"] == preview and not replies
            assert writes == ((1, 3, 0) if case == "commit-peer" else (0, 0, 1))
            return
        b, = replies
        clear = json.loads(b)
        result = info["status"], clear["status"], clear.get("deleted", 0)
        assert result == (preview, final, deleted), (case, info, clear, writes)
        if final in ("io_error", "confirm_required") or case == "clear-open":
            assert writes == (0, 0, 1), (case, writes)
        if case == "normal":
            assert (info["files"], info["unsynced"], info["bytes"], writes) == (2, 1, 10, (1, 3, 0))

    for case in ("twice", "directory", "dir-close", "ack-read", "ack-close", "crc-read", "crc-close"):
        check(case, "io_error", "io_error")
    check("late", "ok", "io_error")
    check("peer", "ok", None)
    check("commit-peer", "ok", None)
    for case in ("swap", "drain", "crc-change", "lock-peer", "open-revoke"):
        check(case, "ok", "confirm_required")
    for case in ("normal", "growth", "no-ack"):
        check(case, "ok", "ok", 2)
    check("wip", "ok", "ok", 2)
    check("wip-unlink", "ok", "partial", 1)
    check("empty", "ok", "ok")
    check("clear-open", "ok", "failed")
    for case in ("clear-stat", "clear-read", "short", "unlink", "orphan-stat"):
        check(case, "ok", "partial", 1)
    for case in ("clear-close", "bytes", "orphan-open", "orphan-read", "orphan-close"):
        check(case, "ok", "partial", 2)
print("PASS storage preview, sealed confirmation and clear faults")
