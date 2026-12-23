"""Run the real retention loops against an in-memory recording directory."""
import os
from pathlib import Path
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
port = (src / "micband_sf32_platform_port.c").read_text()


def section(start, end):
    at = port.index(start)
    return port[at:port.index(end, at)]


host = r'''
#include <assert.h>
#include <errno.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdarg.h>
#include <string.h>
#include <sys/types.h>
#include "micband_ack_ledger.h"
enum { O_RDWR = 2, O_CREAT = 4, O_EXCL = 8 };
#define RT_NULL NULL
#define O_RDONLY 0
#define O_BINARY 0
#define DT_DIR 2
static void quiet(const char *fmt, ...) { (void)fmt; }
#define LOG_I quiet
#define LOG_W quiet
#define LOG_E quiet
#define MIB (1024u * 1024u)

enum { REPLAY, REPLAY_ACK, CLAIM_RACE, NORMAL, LEDGER_IO, DIR_IO, META_IO, GROWING, NO_LEDGER, EMPTY, WIP, WIP_IO, WIP_BOTH, PROTECTED, CLOSED_BAD, ZERO_WIP, ZERO_ERROR, ZERO_OLD, FIRST_IO, ALL_IO, WALK_IO, CLOSE_IO, BAD_READBACK };
enum ReplayRace { SAME_CLASS, DEFER_B, REORDERED, B_MARKER_IO, B_MARKER_PRESENT, RESERVE_SPACE_IO };
static enum ReplayRace race;
static int fault, space, fail_at, passes, pos, locked, checks, stats;
static int crc_len, reads, writes, closes, unmarks, notes;
static void storage_note_result(bool ok) { assert(!locked); notes += ok ? 1 : -1; }
static char removed[8];
static bool storage_breaker_blocked(void) { return false; }
static bool storage_lock(int id) { assert((id == 10 || id == 11 || id == 12 || id == 13) && !locked); locked = 1; return true; }
static void storage_unlock(void) { assert(locked); locked = 0; }
struct statfs { unsigned f_bsize, f_bfree; };
struct stat { int st_size; };
static int space_read(struct statfs *buf) {
  assert(locked);
  if (space == fail_at) return -1;
  buf->f_bsize = 512;
  buf->f_bfree = space * (MIB / 512);
  return 0;
}
#define statfs(path, buf) space_read(buf)
static int stat(const char *path, struct stat *buf) {
  assert(locked);
  ++stats;
  if (!strncmp(path, "/micband/", 9)) {
    if (strstr(path, ".crc") && crc_len < 0) { errno = -ENOENT; return -1; }
    buf->st_size = strstr(path, ".crc") ? crc_len : strstr(path, ".wip") ? 31 : 1;
    return 0;
  }
  if (fault == ALL_IO || (fault == FIRST_IO && path[2] == 'A')) { errno = -EIO; return -1; }
  if (strstr(path, ".wip")) {
    checks++;
    if (race == B_MARKER_PRESENT && path[2] == 'B') { buf->st_size = 1; return 0; }
    if (fault == WIP_IO || fault == ZERO_ERROR || (race == B_MARKER_IO && path[2] == 'B')) { errno = -EIO; return -1; }
    if (!(fault == ZERO_WIP || fault == WIP_BOTH || (fault == WIP && (path[2]=='A' || path[2]=='O')))) {
      errno = -ENOENT; return -1;
    }
  }
  buf->st_size = fault >= ZERO_WIP && fault <= ZERO_OLD ? 0 : 1;
  return 0;
}
typedef int DIR;
struct dirent { char d_name[16]; int d_type; };
static DIR *opendir(const char *root) { assert(!strcmp(root, ".")); ++passes; pos = 0; return &pos; }
static struct dirent *readdir(DIR *dir) {
  static struct dirent files[] = {{"N.opus",0}, {"A.opus",0}, {"O.opus",0}, {"B.opus",0}};
  if (fault >= FIRST_IO) {
    static struct dirent markers[] = {
      {"B.opus.wip",0}, {"A.opus.wip",0}, {"0.opus.wip",DT_DIR}, {".opus.wip",0},
      {"0/1.opus.wip",0}, {"0\\1.opus.wip",0}, {"",0}
    };
    if (fault == ALL_IO) memcpy(markers[5].d_name, "0000000.opus.wip", 16);  // No NUL.
    if (fault == WALK_IO && *dir == 1) { errno = -EIO; return NULL; }
    return *dir == (int)(sizeof(markers) / sizeof(*markers)) ? NULL : &markers[(*dir)++];
  }
  if (fault == DIR_IO && passes == 2 && *dir == 1) { errno = -EIO; return NULL; }
  while (*dir < 4) {
    struct dirent *file = &files[(*dir)++];
    if (!strchr(removed, file->d_name[0])) return file;
  }
  return NULL;
}
static int closedir(DIR *dir) { assert(dir == &pos); return fault == CLOSE_IO ? -1 : 0; }
static const char *body;
static int open(const char *path, int flags, int mode) {
  if (strstr(path, "/micband/") && strstr(path, ".crc")) {
    assert(locked && ((!flags && !mode) || (flags == O_RDWR && mode == 0644)));
    return 3;
  }
  assert(!flags && !mode);
  if (strstr(path, "ACKED.txt")) {
    if (fault == NO_LEDGER) { errno = -ENOENT; return -1; }
    if (fault == LEDGER_IO) return 2;
    body = fault == EMPTY ? "" : fault == REPLAY_ACK ? "A.opus\nB.opus\nO.opus\n" : "A.opus\nB.opus\n";
  } else if (strstr(path, ".crc")) {
    if (fault == GROWING && path[2] == 'O') { errno = ENOENT; return -1; }
    body = "abc";
  } else {
    if (fault == META_IO && path[2] == 'O') { errno = EACCES; return -1; }
    body = path[2] == 'O' ? "start_ts:1" : "start_ts:2";
  }
  return 1;
}
static int read(int fd, char *out, size_t n) {
  if (fd == 3) {
    assert(locked && n > 9 && crc_len >= 0);
    ++reads;
    memcpy(out, "00000001\n", crc_len);
    return crc_len;
  }
  if (fd == 2) { errno = EIO; return -1; }
  assert(fd == 1 && n >= strlen(body));
  int len = strlen(body);
  memcpy(out, body, len);
  body = "";
  return len;
}
static int write(int fd, const char *s, int n) {
  assert(locked && fd == 3 && !crc_len && n == 9 && !memcmp(s, "00000001\n", 9));
  ++writes;
  return crc_len = n;
}
static int fsync(int fd) { assert(fd == 3 && locked); return 0; }
static int close(int fd) {
  if (fd == 3) return ++closes == 3 && fault == BAD_READBACK ? -1 : 0;
  assert(fd == 1 || fd == 2);
  return fault == CLOSED_BAD ? -1 : 0;
}
static int access(const char *path, int mode) { assert(path && mode == 0); return 0; }
static bool keep(const char *name) {
  return fault == PROTECTED && (name[0]=='A' || name[0]=='O');
}
static int unlink(const char *path) {
  assert(locked);
  if (strstr(path, ".opus.wip")) {
    ++unmarks;
    return fault == WIP_IO ? -1 : 0;
  }
  if (!strcmp(path + 3, ".opus")) {
    assert(!strchr(removed, path[2]));
    removed[strlen(removed)] = path[2];
    ++space;
  }
  return 0;
}
'''
header = (src / "micband_sf32_platform.h").read_text()
host += header[header.index("typedef struct MicbandSf32FileInfo"):header.index("typedef struct MicbandSf32BleStatus")]
host += section("static void format_path(char *out,", "static uint8_t micband_font_row(")
host += section("static bool parse_crc32_text(", "int micband_sf32_storage_acked_name_status(")
host += header[header.index("typedef enum MicbandSf32PublishResult"):header.index("bool micband_sf32_storage_ensure_free_ex(")]
host += section("int micband_sf32_storage_path_size(", "int micband_sf32_storage_path_status(")
host += section("static const char *available_recording_name(", "bool micband_sf32_storage_open_recording(")
host += section("static bool recording_crc_matches(", "typedef struct MicbandAckFdContext")
host += section("MicbandSf32AudioScanResult micband_sf32_storage_scan_pending_audio(",
                "bool micband_sf32_storage_find_pending_audio_ex(")
host += section("static bool remove_file_if_exists(", "static uint8_t *micband_gatts_get_cbk(")
host += section("bool micband_sf32_storage_ensure_free_ex(", "bool micband_sf32_ble_start(")
host += r'''
static const char *arrivals;
static size_t accepted, selections;
static bool added, claimed, changed;
static bool take_changes(void) {
  assert(locked && !claimed);
  if (arrivals) ++selections;
  bool pending = changed;
  changed = false;
  return pending;
}
static MicbandSf32PruneOrder order(const char *name) {
  if (arrivals && memchr(arrivals, *name, accepted)) return MICBAND_PRUNE_KEEP;
  if (race == DEFER_B && *name == 'B') return MICBAND_PRUNE_DEFER;
  if (keep(name) || (added && *name == 'O')) return MICBAND_PRUNE_KEEP;
  return (fault == REPLAY || fault == REPLAY_ACK) && *name == 'O'
      ? MICBAND_PRUNE_DEFER : MICBAND_PRUNE_NORMAL;
}
static bool claim(const char *name) {
  assert(!claimed && locked);
  if (fault == CLAIM_RACE && *name == 'O') { added = true; return false; }
  // Replay one exclusion just as the recorder tries to claim its selected name.
  if (arrivals && arrivals[accepted]) {
    assert(*name == arrivals[accepted]);
    ++accepted;
    if (race == REORDERED && *name == 'A') changed = true;
    if (race == RESERVE_SPACE_IO && *name == 'A') fail_at = space;
  }
  if (arrivals && (changed || order(name) == MICBAND_PRUNE_KEEP)) return false;
  claimed = true;
  return true;
}
static void release(void) { assert(locked && claimed); claimed = false; }
static const MicbandSf32PrunePolicy policy = {take_changes, order, claim, release};
static void check(int available, int failed_read, int error, bool ok, const char *expected) {
  space = available; fail_at = failed_read; fault = error; passes = 0;
  memset(removed, 0, sizeof(removed));
  checks = 0;
  added = false;
  bool result = micband_sf32_storage_ensure_free_ex(".", 24 * MIB, &policy);
  assert(!claimed);
  if (available >= 24) assert(!checks);
  assert(!locked && !strcmp(removed, expected) && result == ok);
}
static void replay(const char *adds, enum ReplayRace event, const char *expected) {
  race = event;
  arrivals = adds;
  accepted = selections = 0;
  check(23, -1, EMPTY, *expected != 0, expected);
  assert(!adds[accepted] && selections == 3);  // B must share the last selection with A.
  arrivals = NULL;
  changed = false;
  race = SAME_CLASS;
}
static bool skip(const MicbandSf32FileInfo *info, void *name) {
  assert(locked);
  return strcmp(info->name, name) != 0;
}
static void scan(int error, char *wanted, MicbandSf32AudioScanResult expected, int count) {
  checks = passes = 0;
  fault = error;
  MicbandSf32FileInfo info;
  assert(micband_sf32_storage_scan_pending_audio(".", "N.opus", NULL, skip, wanted, &info) == expected);
  assert(!locked && checks == count);
  if (expected == MICBAND_SF32_AUDIO_FOUND) assert(!strcmp(info.name, wanted) && info.crc32 == 0xabc);
}
int main(void) {
  char name[64];
  for (fault = FIRST_IO; fault <= ALL_IO; ++fault) {
    // Only the chosen name gets a separate audio check, after advancing the cursor.
    char cursor[64] = "";
    stats = 0;
    for (int i = 0; i < 2; ++i) {
      assert(micband_sf32_storage_next_recording_wip(".", cursor, name, sizeof(name)) == 1);
      assert(!locked && stats == i);
      assert(!strcmp(name, i ? "B.opus" : "A.opus"));
      strcpy(cursor, name);
      char path[68];
      snprintf(path, sizeof(path), "./%s", name);
      uint32_t size;
      int status = micband_sf32_storage_path_size(path, &size);
      if (i == 1 && fault == FIRST_IO) assert(status == 1 && size == 1);
      else assert(status == -1 && !size);
    }
    assert(micband_sf32_storage_next_recording_wip(".", cursor, name, sizeof(name)) == 0);
    assert(!locked && !name[0] && stats == 2);
  }
  for (fault = WALK_IO; fault <= CLOSE_IO; ++fault) {
    assert(micband_sf32_storage_next_recording_wip(".", NULL, name, sizeof(name)) == -1);
    assert(!locked && !name[0]);
  }
  scan(ZERO_WIP, "O.opus", MICBAND_SF32_AUDIO_SKIPPED, 1);
  scan(ZERO_ERROR, "O.opus", MICBAND_SF32_AUDIO_SKIPPED, 1);
  scan(ZERO_OLD, "O.opus", MICBAND_SF32_AUDIO_EMPTY, 1);
  scan(NORMAL, "O.opus", MICBAND_SF32_AUDIO_FOUND, 1);
  scan(NORMAL, "A.opus", MICBAND_SF32_AUDIO_SKIPPED, 0);
  scan(GROWING, "O.opus", MICBAND_SF32_AUDIO_SKIPPED, 0);
  scan(WIP, "O.opus", MICBAND_SF32_AUDIO_SKIPPED, 1);
  scan(WIP_IO, "O.opus", MICBAND_SF32_AUDIO_SKIPPED, 1);
  // Even unacknowledged audio is eligible under the normal low-space policy.
  // A silent notification must never reach that directory walk.
  passes = 0; space = 23; fail_at = -1;
  assert(micband_sf32_storage_space_status(".", 24 * MIB) == 0);
  space = fail_at = 24;
  assert(micband_sf32_storage_space_status(".", 24 * MIB) == -1);
  fail_at = -1;
  assert(micband_sf32_storage_space_status(".", 24 * MIB) == 1);
  assert(!locked && !passes && !removed[0]);
  check(64, 64, NORMAL, false, "");  // A failed reading does not prove the card is full.
  check(64, -1, NORMAL, true, "");
  check(24, -1, NORMAL, true, "");
  check(23, 24, NORMAL, false, "A");
  check(21, 24, NORMAL, false, "ABO");
  check(21, -1, NORMAL, true, "ABO");
  check(21, -1, REPLAY, true, "ABN");
  check(20, -1, REPLAY, true, "ABNO");
  check(22, -1, REPLAY_ACK, true, "AB");
  check(21, -1, REPLAY_ACK, true, "ABO");  // Even deferred ACKs precede ordinary unACKed files.
  check(21, -1, CLAIM_RACE, true, "ABN");
  replay("ONA", SAME_CLASS, "B");
  replay("ONAB", SAME_CLASS, "");
  replay("ONA", DEFER_B, "");
  replay("ONA", REORDERED, "");
  replay("ONA", B_MARKER_IO, "");
  replay("ONA", B_MARKER_PRESENT, "");
  replay("ONA", RESERVE_SPACE_IO, "");
  replay("ON", B_MARKER_IO, "A");  // No conflict on A, no reason to read B's marker.
  check(0, -1, NORMAL, false, "ABON");
  check(23, -1, LEDGER_IO, false, "");
  check(21, -1, DIR_IO, false, "AB");
  check(21, -1, META_IO, false, "AB");
  check(21, -1, GROWING, true, "ABN");
  check(23, -1, EMPTY, true, "O");
  check(23, -1, NO_LEDGER, true, "O");
  check(22, -1, WIP, true, "BN");
  check(22, -1, PROTECTED, true, "BN");
  check(23, -1, WIP_IO, false, "");
  check(23, -1, CLOSED_BAD, false, "");
  check(0, -1, WIP_BOTH, false, "");
  check(23, -1, NORMAL, true, "A");
  assert(checks == 1);

  assert(!recording_marker_size(30));
  assert(micband_sf32_storage_publish_recording("/micband/A.opus", 1, 1) == MICBAND_SF32_PUBLISH_FAILED);
  // A failed readback close must veto removal even if the bytes match.
  fault = BAD_READBACK;
  assert(!micband_sf32_storage_finish_recording_publication("/micband/X.opus", 1, 1));
  assert(reads == 2 && closes == 3 && writes == 1 && !unmarks && notes == -1);
  fault = NORMAL;
  crc_len = 0;
  assert(micband_sf32_storage_finish_recording_publication("/micband/Y.opus", 1, 1));
  assert(reads == 4 && closes == 6 && writes == 2 && unmarks == 1 && !notes);
  fault = WIP_IO;
  for (char path[] = "/micband/C.opus"; path[9] <= 'E'; ++path[9])
    assert(!micband_sf32_storage_finish_recording_publication(path, 1, 1));
  assert(unmarks == 4 && notes == -3);
  // All four names are still protected, even when no marker is visible.
  fault = NORMAL;
  assert(storage_lock(12));
  assert(recording_marker(".", "X.opus") == 1 && recording_marker(".", "E.opus") == 1);
  storage_unlock();
  assert(!micband_sf32_storage_finish_recording_publication("/micband/F.opus", 1, 1));
  crc_len = 0;
  assert(!micband_sf32_storage_finish_recording_publication("/micband/F.opus", 1, 1));
  crc_len = -1;
  assert(micband_sf32_storage_publish_recording("/micband/G.opus", 1, 1) == MICBAND_SF32_PUBLISH_DEFERRED);
  assert(!locked && unmarks == 4 && notes == -3 && writes == 2);
  passes = stats = 0;
  strcpy(name, "stale");
  assert(micband_sf32_storage_next_recording_wip(".", NULL, name, sizeof(name)) == -1);
  assert(!locked && !name[0] && !passes && !stats);
}
'''
with tempfile.TemporaryDirectory(prefix="micband-prune-") as tmp:
    binary = Path(tmp) / "prune"
    subprocess.run([os.environ.get("CC", "cc"), "-std=c99", "-Wall", "-Wextra", "-Werror", "-Wno-unused-function",
                    "-I", src, "-x", "c", "-", "-o", binary], input=host, text=True, check=True, timeout=20)
    subprocess.run([binary], check=True, timeout=5)
print("PASS recording retention, incomplete reads and storage errors")
