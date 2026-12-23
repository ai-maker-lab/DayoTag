"""Exercise the firmware scanner and sync_now_done against temporary recording sets."""
import json
import os
from pathlib import Path
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()
port = (src / "micband_sf32_platform_port.c").read_text()


def section(source, start, end):
    at = source.index(start)
    return source[at:source.index(end, at)]


scanner = r'''
#include "micband_sf32_platform.h"
#include <dirent.h>
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>
#define O_BINARY 0
#define RT_NULL NULL
#define stat(path, out) (strcmp(path, "./unreadable.opus") == 0 ? -1 : stat(path, out))
static bool storage_lock(int id) { return id == 12; }
static void storage_unlock(void) {}
'''
scanner += section(port, "static void format_path(char *out, size_t out_len, const char *pattern, ...) {", "\n}\n") + "\n}\n"
scanner += section(port, "static bool ends_with(", "static uint8_t micband_font_row(")
scanner += section(port, "static bool parse_crc32_text(", "static bool acked_contains_name(")
after_ledger = port.index("\n}\n", port.index("bool micband_sf32_storage_mark_acked(")) + 3
scanner += port[after_ledger:port.index("static uint64_t micband_snapshot_hash_bytes(")]

worker = r'''
#include "micband_sf32_platform.h"
#include "micband_button_pairing_policy.h"
#include "micband_control_reply_protocol.h"
#include <cassert>
#include <fstream>
const char *kStorageRoot = ".";
struct ActiveFile { bool open; const char *name; };
ActiveFile g_segment = {true, "12.19.12.opus"}, g_idea = {true, "12.19.12_idea0102.opus"};
bool micband_sf32_ble_is_connected() { return true; }
uint64_t micband_sf32_clock_epoch_ms() { return 0; }
bool valid_epoch_ms(uint64_t) { return false; }
uint64_t hour_floor_ms(uint64_t t) { return t; }
bool select_open_recording_part(uint64_t, char *, size_t) { return false; }
struct CriticalSectionScope { CriticalSectionScope() {} };
bool g_transfer_requested = true;
bool g_transfer_abort_requested = false;
uint32_t g_ble_last_conn_generation = 1;
char g_sync_priority_recording[64], g_last_transfer_name[64];
void rt_kprintf(const char *, ...) {}
void send_pending_recording_mark() { puts("mark"); }
bool send_or_queue_control_reply(const char *json, uint32_t, bool) { puts(json); return true; }
'''
worker += section(app, "struct PendingSyncNow {", "struct RecordingMarkNotice {")
worker += section(app, "constexpr uint32_t kTransferSkipCapacity", "struct PendingAckPersist")
worker += section(app, "bool transfer_identity_skipped(", "bool transfer_skip_add(")
worker += section(app, "static void finish_sync_now_batch(", "  close_transfer_state();")
worker += r'''
  // Only the phone save and successful ACK are simulated after selection.
  puts(info.name);
  std::ofstream("ACKED.txt", std::ios::app) << info.name << "\n";
  ++g_sync_now_batch.acknowledged_files;
  return true;
}
int main(int argc, char **argv) {
  assert(argc == 2 && strlen(argv[1]) < sizeof(g_sync_priority_recording));
  g_sync_now_batch.request = {"batch", 1, true};
  g_transfer_skips[0] = {true, false, "11.opus", 1, 42};
  strcpy(g_sync_priority_recording, argv[1]);
  unsigned sent = 0;
  while (begin_next_transfer(1)) { assert(++sent <= 2); }
  assert(!g_transfer_requested && !g_sync_now_batch.request.generation);
  finish_sync_now_batch("failed");  // Worker fallback must not settle a second time.
  // The old API still reports EOF for an exhausted scan with filtered files.
  MicbandSf32FileInfo info;
  bool complete = false;
  assert(!micband_sf32_storage_find_pending_audio_ex(
      ".", g_idea.name, transfer_skip_matches, nullptr, &info, &complete));
  puts(complete ? "eof" : "error");
}
'''


def check(files, status, sent=(), priority="", mark=True):
    with tempfile.TemporaryDirectory(dir=work) as directory:
        for name, text in files.items():
            path = Path(directory) / name
            if text is None:
                path.mkdir()  # A directory cannot be read as the ACK ledger.
            else:
                path.write_text(text)
        lines = subprocess.check_output([exe, priority], cwd=directory, text=True, timeout=5).splitlines()
        assert lines.pop() == ("eof" if mark else "error")
        if mark:
            assert lines.pop() == "mark"
        reply = json.loads(lines.pop())
        assert reply == {"type": "sync_now_done", "request_id": "batch",
                         "status": status, "files": len(sent)}, (files, reply)
        assert lines == list(sent)
        for name, text in files.items():
            if name != "ACKED.txt":
                assert (Path(directory) / name).read_text() == text


with tempfile.TemporaryDirectory() as tmp:
    work = Path(tmp)
    exe = work / "scan"
    (work / "rtconfig.h").touch()
    (work / "scan.c").write_text(scanner)
    (work / "worker.cpp").write_text(worker)
    flags = ["-I", str(src), "-I", tmp]
    subprocess.run([os.getenv("CC", "cc"), "-std=c99", *flags, "-c", "scan.c"], cwd=work, check=True, timeout=20)
    subprocess.run([os.getenv("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra", "-Werror",
                    *flags, "worker.cpp", "scan.o", "-o", exe], cwd=work, check=True, timeout=20)

    good = {"10.opus": "a", "10.opus.start": "{}", "10.opus.crc": "00000001"}
    skipped = {"11.opus": "b", "11.opus.start": "{}", "11.opus.crc": "0000002a"}
    missing = {"09.opus": "c", "09.opus.start": "{}"}
    check({}, "ok")
    check(missing, "failed")
    check({"unreadable.opus": "c"}, "failed")
    check({"09.opus": "c", "09.opus.crc": "01"}, "failed")
    check({**missing, "09.opus.crc": "invalid"}, "failed")
    check(skipped, "failed")
    check(good, "ok", ["10.opus"], "absent.opus")
    check({**good, "ACKED.txt": None}, "failed", mark=False)
    check({**good, **missing}, "failed", ["10.opus"])
    check({**good, **skipped}, "failed", ["10.opus"])
    check({**missing, **skipped, "ACKED.txt": "09.opus\n11.opus\n"}, "ok")
    check({"12.19.12.opus": "open", "12.19.12_idea0102.opus": "open", "empty.opus": ""}, "ok")
    check({key.replace("10.opus", "12.19.12_idea0102.opus"): value for key, value in good.items()}, "ok")
    check({**good, **skipped, "11.opus.crc": "0000002b"}, "ok", ["11.opus", "10.opus"], "11.opus")
print("PENDING_AUDIO_SCAN_PASS")
