"""Test the actual checkpoint filename selector and ACK reader with host storage."""
import os
from pathlib import Path
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1] / "src"
app = (ROOT / "micband_sf32_app.cpp").read_text()
port = (ROOT / "micband_sf32_platform_port.c").read_text()
app = app[app.index("bool select_open_recording_part("):app.index("bool restore_current_hour_progress(")]
port = port[port.index("static bool acked_line_matches("):port.index("static bool acked_contains_name(")]
harness = r'''
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <unistd.h>

#define O_BINARY 0
#define format_path snprintf
#define fmt snprintf
constexpr size_t kMaxPath = 512;
const char *kStorageRoot;
struct { uint64_t slot; uint32_t bytes; char name[64]; } g_recording_gap;
struct LocalDateTime { unsigned month, day, hour; };
LocalDateTime local_time_from_epoch_ms(uint64_t) { return {11, 17, 18}; }

int micband_sf32_storage_path_status(const char *path) {
  if (access(path, F_OK) == 0) return 1;
  return errno == ENOENT ? 0 : -1;
}

'''
main = r'''
int micband_sf32_storage_acked_name_status(const char *root, const char *name) {
  return acked_name_status(root, name);
}
''' + app + r'''
int main(int argc, char **argv) {
  assert(argc == 2);
  kStorageRoot = argv[1];
  char name[64];
  unsigned stat_errors = 0;
  assert(select_open_recording_part(42, name, sizeof(name), false, stat_errors));
  assert(strcmp(name, "11.17.18.opus") == 0);
  char file_path[kMaxPath];
  snprintf(file_path, sizeof(file_path), "%s/ACKED.txt", kStorageRoot);
  FILE *ledger = fopen(file_path, "w");
  assert(ledger);
  for (int i = 0; i < 253; ++i) fputc('\n', ledger);
  fputs("11.17.18.opus\r\n11.17.18_004.opus", ledger);
  fclose(ledger);
  assert(acked_name_status(kStorageRoot, "11.17.18_004.opus") == 1);
  snprintf(file_path, sizeof(file_path), "%s/11.17.18_001.opus.start", kStorageRoot);
  FILE *sidecar = fopen(file_path, "w");
  assert(sidecar);
  fputs("{\"checkpoint_slot\":42}", sidecar);
  fclose(sidecar);
  assert(select_open_recording_part(42, name, sizeof(name), false, stat_errors));
  assert(strcmp(name, "11.17.18_002.opus") == 0);
  snprintf(file_path, sizeof(file_path), "%s/11.17.18_002.opus.crc", kStorageRoot);
  sidecar = fopen(file_path, "w");
  assert(sidecar && fclose(sidecar) == 0);
  assert(select_open_recording_part(42, name, sizeof(name), false, stat_errors));
  assert(strcmp(name, "11.17.18_003.opus") == 0 && stat_errors == 0);
  snprintf(file_path, sizeof(file_path), "%s/%s", kStorageRoot, name);
  FILE *file = fopen(file_path, "w");
  assert(file && fclose(file) == 0);
  assert(select_open_recording_part(42, name, sizeof(name), false, stat_errors));
  assert(strcmp(name, "11.17.18_003.opus") == 0);
  assert(select_open_recording_part(42, name, sizeof(name), true, stat_errors));
  assert(strcmp(name, "11.17.18_005.opus") == 0 && stat_errors == 0);
  g_recording_gap = {42, 30111, "11.17.18_004.opus"};  // Already ACKed.
  snprintf(file_path, sizeof(file_path), "%s/%s", kStorageRoot, g_recording_gap.name);
  file = fopen(file_path, "w");
  assert(file && fclose(file) == 0);
  assert(select_open_recording_part(42, name, sizeof(name), false, stat_errors));
  assert(!strcmp(name, "11.17.18_003.opus"));
}
'''
with tempfile.TemporaryDirectory(prefix="dayotag-checkpoint-test-") as directory:
    work = Path(directory)
    source = work / "checkpoint.cpp"
    source.write_text(harness + port + main)
    binary = work / "checkpoint"
    subprocess.run([os.getenv("CXX", "c++"), "-std=c++11", "-Wall", "-Wextra",
                    "-Werror", str(source), "-o", str(binary)], check=True)
    subprocess.run([str(binary), directory], check=True)
print("PASS checkpoint ID after ACKed audio and metadata were pruned")
