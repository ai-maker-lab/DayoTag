"""Run the production file_start and file_spans path with a bounded ATT sink."""
import json
from pathlib import Path
import re
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()


def function(name):
    return re.search(r"^\w+ " + name + r"\([^;{}]*\) \{.*?^\}", app, re.M | re.S).group() + "\n"


def section(begin, end):
    start = app.index(begin)
    return app[start:app.index(end, start)]


fixture = r'''
#include <cassert>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include "micband_recorder_core.h"
#define rt_kprintf(...) fprintf(stderr, __VA_ARGS__)
struct MicbandSf32BleStatus { unsigned mtu; };
static unsigned mtu;
void micband_sf32_ble_get_status(MicbandSf32BleStatus *s) { s->mtu = mtu; }
enum MicbandSf32BleNotifyResult { MICBAND_SF32_BLE_NOTIFY_BUSY, MICBAND_SF32_BLE_NOTIFY_OK, MICBAND_SF32_BLE_NOTIFY_ERROR };
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify_generation(const uint8_t *p, size_t n, uint32_t generation) {
  assert(generation == 7);
  static std::string busy;
  assert(n <= mtu - 3);
  const std::string frame((const char *)p, n);
  if (busy.empty()) { busy = frame; return MICBAND_SF32_BLE_NOTIFY_BUSY; }
  assert(busy == frame);
  busy.clear();
  puts(frame.c_str());
  return MICBAND_SF32_BLE_NOTIFY_OK;
}
struct SegmentState {
  char name[64], start_path[64], start_ts_source[24];
  uint64_t first_sample_ts, start_ts, hour_base_samples, source_samples;
  uint32_t data_bytes, crc;
};
#define segment_rec_gap_samples(s) 0
#define segment_dropped_samples(s) 0
#define segment_clipping_ppm(s) 0
#define segment_p95_q15(s) 0
#define segment_peak_q15(s) 0
static std::string sidecar;
bool read_storage_text(const char *, char *out, size_t size) {
  if (sidecar.empty()) return false;
  assert(sidecar.size() < size);
  strcpy(out, sidecar.c_str());
  return true;
}
'''
for constant in ("kVadMaxSpans", "kStartJsonCapacity", "kControlJsonBufferMax"):
    fixture += re.search(r"^constexpr \w+ " + constant + r" = .*;", app, re.M).group() + "\n"
fixture += "struct TransferState { SegmentState segment; uint32_t generation;\n" + section("  char spans_text[kVadMaxSpans", "\n};")
fixture += r'''
} g_transfer_state;
uint32_t g_span_count, g_span_src_ms[kVadMaxSpans], g_span_dur_ms[kVadMaxSpans];
bool g_transfer_requested = true;
void clear_transfer_request(uint32_t generation) { assert(generation == 7); g_transfer_requested = false; }
'''
for fn in ("fmt", "duration_ms_for_samples", "hour_encoded_samples", "capture_start_ts",
           "build_spans_text", "control_payload_limit", "try_notify_json_scoped"):
    fixture += function(fn)
fixture += section("// ---- VAD spans 转发助手", "static void recording_mark_path")
fixture += function("send_file_start")
fixture += "bool prepare(SegmentState &pending, uint32_t generation) {\n"
fixture += section("  // VAD spans:", "  if (!micband_sf32_storage_open_read(pending.audio_path")
fixture += r'''
  return true;
}
int main(int argc, char **argv) {
  assert(argc == 5);
  mtu = atoi(argv[1]);
  TransferState &t = g_transfer_state;
  t.generation = 7;
  SegmentState &s = t.segment;
  strcpy(s.name, argv[2]);
  strcpy(s.start_ts_source, "app_epoch_ms");
  s.start_ts = 1797595200000ULL;
  s.crc = 3999999999u;
  s.data_bytes = 265000;
  g_span_count = atoi(argv[3]);
  assert(g_span_count <= kVadMaxSpans);
  for (unsigned i = 0; i < g_span_count; ++i) {
    g_span_src_ms[i] = 1000000 + i * 20000;
    g_span_dur_ms[i] = i == 6 || i == 7 ? 8000 : 10000;
    s.source_samples += g_span_dur_ms[i] * 16;
  }
  char text[kVadMaxSpans * 16 + 8];
  build_spans_text(text, sizeof(text));
  sidecar = g_span_count ? std::string("{\"spans\":\"") + text + "\"}" : argv[4];
  if (!prepare(s, t.generation)) return 2;
  for (unsigned retry = 0; retry < 2; ++retry) {
    t.spans_parts_sent = 0;
    auto result = send_file_start(s);
    if (result == MICBAND_SF32_BLE_NOTIFY_ERROR) return 2;
    assert(result == MICBAND_SF32_BLE_NOTIFY_BUSY);
    assert(send_file_start(s) == MICBAND_SF32_BLE_NOTIFY_OK);
    while (t.spans_parts_sent < t.spans_parts_total) {
      const auto part = t.spans_parts_sent;
      result = send_file_spans_part(t, part);
      if (result == MICBAND_SF32_BLE_NOTIFY_ERROR) return 3;
      assert(result == MICBAND_SF32_BLE_NOTIFY_BUSY);
      assert(send_file_spans_part(t, part) == MICBAND_SF32_BLE_NOTIFY_OK);
      ++t.spans_parts_sent;
    }
  }
}
'''


def check(mtu, count, name="12.18.12_002.opus", raw="{}", reject=False):
    run = subprocess.run([exe, str(mtu), name, str(count), raw], capture_output=True, timeout=5)
    lines = run.stdout.splitlines()
    if reject:
        assert run.returncode == 2 and not lines, (lines, run.stderr)
        return
    assert run.returncode == 0, (lines, run.stderr)
    frames = [json.loads(line) for line in lines]
    n = frames[0]["spans_parts"]
    assert frames[0]["type"] == "file_start" and len(lines) == (n + 1) * 2
    assert lines[:n + 1] == lines[n + 1:]
    assert all(len(line) <= mtu - 3 and f["name"] == name for line, f in zip(lines, frames))
    bodies = []
    for i, f in enumerate(frames[1:n + 1]):
        assert f["type"] == "file_spans" and f["part"] == i and f["parts"] == n and f["s"]
        bodies.append(f["s"])
    expected = ",".join(f"{1000000 + i * 20000}:{8000 if i in (6, 7) else 10000}" for i in range(count))
    assert ",".join(bodies) == (expected if count else json.loads(raw).get("spans", ""))
    print(mtu, name, count, "parts", n, "max bytes", max(map(len, lines)))
    return n


with tempfile.TemporaryDirectory() as tmp:
    cpp, exe = Path(tmp) / "spans.cpp", Path(tmp) / "spans"
    cpp.write_text(fixture)
    subprocess.run(["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", src, cpp, "-o", exe],
                   check=True, timeout=20)
    for mtu in (185, 247, 517):
        assert check(mtu, 9) == 2
        check(mtu, 0)
        check(mtu, 1, "1.2.03.opus")
        assert check(mtu, 128) >= 10
    check(150, 9)
    check(23, 1, reject=True)
    check(23, 0, reject=True)
    check(185, 0, raw='{"spans":""}')
    for raw in ("", '{"spans":"0:8100,9', '{"spans":"0:8100,"}'):
        check(185, 0, raw=raw, reject=True)
    check(185, 0, raw=json.dumps({"spans": "1:" + "2" * 200}, separators=(",", ":")), reject=True)
