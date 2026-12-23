"""Run the recorder pump, ACK handling and batch settlement with a virtual clock."""
from pathlib import Path
import re
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()


def section(start, end):
    at = app.index(start)
    return app[at:app.index(end, at)]


def function(name):
    return re.search(r"^(?:static )?[\w *]+[ *]" + name + r"\([^;{}]*\) \{.*?^\}", app, re.M | re.S).group() + "\n"


fixture = r'''
#include <cassert>
#include <cstdio>
#include <cstring>
#include <string>
#include "micband_sf32_platform.h"
#include "micband_phone_zone.h"
#include "micband_recorder_core.h"
#include "micband_button_pairing_policy.h"
#include "micband_control_reply_protocol.h"
using OpusEncoder = void;
using rt_base_t = int;
int rt_hw_interrupt_disable() { return 0; }
void (*after_unlock)();
void rt_hw_interrupt_enable(int) {
  auto action = after_unlock;
  after_unlock = nullptr;
  if (action) action();
}
void rt_enter_critical() {}
void rt_exit_critical() {}
void rt_kprintf(const char *, ...) {}
bool deferred, g_pcm_sem, g_storage_operation_in_progress, ota, end_error, saved;
void rt_sem_release(bool) {}
struct { bool active, request_pending; uint32_t requested_generation; } g_status_bundle;
uint32_t g_last_segment_closed_ms, g_pcm_ring_dropped, g_pcm_write_gap_samples;
unsigned scans, marks, replies, closes, chunks, spans, attempts, rejected;
uint32_t generation = 1, g_ble_last_conn_generation = 1;
uint32_t g_pair_code_generation = 0;
char g_pair_code[8] = {};
void pair_clear() { g_pair_code[0] = 0; g_pair_code_generation = 0; }
bool g_ble_was_connected = true, g_last_storage_info_valid, read_error, with_spans, busy;
char g_last_storage_info_request_id[37];
std::string handoff;
void switch_at(const char *point);
uint32_t file_crc;
unsigned now = UINT32_MAX - 60000, starts, ends, commits, finished, size = 65536;
std::string result, initial;
bool backoff, clock_set;
bool storage_backoff_active() { return backoff; }
const char *file = "a.opus";
uint32_t micband_sf32_millis() { switch_at("timeout"); return now; }
bool micband_sf32_ble_is_connected() { return true; }
void micband_sf32_ble_get_status(MicbandSf32BleStatus *s) {
  s->connected = s->notify_enabled = true;
  s->conn_generation = generation;
  s->mtu = 247;
}
bool auth_transfer_allowed();
size_t micband_sf32_ble_payload_max() { return 244; }
bool micband_ota_session_active() { return ota; }
void update_display_recording_status(bool) {}
void send_pending_recording_mark() { ++marks; }
bool queue_protocol_event_scoped(const char *, uint32_t, bool) { return true; }
bool send_or_queue_control_reply(const char *json, uint32_t generation, bool) {
  if (generation != ::generation) return false;
  if (strstr(json, R"("type":"sync_now_result")")) {
    initial = json;
    if (deferred || backoff) {
      ++replies;
      assert(generation == 1 && !starts && !finished);
      assert(strstr(json, R"("request_id":"req")"));
    }
  }
  if (strstr(json, R"("type":"sync_now_done")")) { result = json; ++finished; }
  return true;
}
uint64_t micband_sf32_clock_epoch_ms() { return clock_set ? 1800000000000ULL : 0; }
''' + function("valid_epoch_ms") + r'''
uint64_t hour_floor_ms(uint64_t t) { return t; }
bool read_storage_text(const char *, char *out, size_t) {
  strcpy(out, with_spans ? R"({"spans":"10:20"})" : "{}");
  return true;
}
MicbandSf32AudioScanResult micband_sf32_storage_scan_pending_audio(
    const char *, const char *, const char *, MicbandSf32FileSkipCallback skip,
    void *context, MicbandSf32FileInfo *info) {
  ++scans;
  if (handoff == "scan") {
    switch_at("scan");
    return MICBAND_SF32_AUDIO_EMPTY;
  }
  if (saved) return deferred ? MICBAND_SF32_AUDIO_SKIPPED : MICBAND_SF32_AUDIO_EMPTY;
  *info = {};
  strcpy(info->name, file);
  info->size = size;
  info->crc32 = file_crc;
  return skip && skip(info, context) ? MICBAND_SF32_AUDIO_SKIPPED : MICBAND_SF32_AUDIO_FOUND;
}
unsigned cursor, seeks, reads, chunk_offset;
bool seek_error, check_offsets;
void (*during_seek)();
uint8_t file_byte(unsigned pos) { return generation + (check_offsets ? pos % 251 : 0); }
bool micband_sf32_storage_open_read(const char *, MicbandSf32File *f) { cursor = 0; f->impl = f; return true; }
bool micband_sf32_storage_close(MicbandSf32File *f) {
  if (f->impl) ++closes;
  f->impl = nullptr;
  switch_at("close");
  return true;
}
bool micband_sf32_storage_seek(MicbandSf32File *f, uint32_t pos) {
  assert(f->impl && pos < size);
  ++seeks;
  if (during_seek) during_seek();
  if (seek_error) return false;
  cursor = pos;
  return true;
}
int32_t micband_sf32_storage_read(MicbandSf32File *f, void *out, size_t n) {
  assert(f->impl);
  ++reads;
  for (size_t i = 0; i < n; ++i) static_cast<uint8_t *>(out)[i] = file_byte(cursor++);
  switch_at("read");
  return read_error ? -1 : (int32_t)n;
}
bool micband_sf32_storage_mark_acked(const char *n) {
  assert(!saved && !strcmp(n, file));
  switch_at("mark");
  ++commits;
  saved = true;
  return true;
}
bool pending_ack_busy();
'''
for name in ("kStorageRoot kMaxPath kOpusFrameMs kOpusFrameSamples kOpusMaxPacketBytes kOggBodyCapacity "
             "kOggMaxSegments kVadMaxSpans kStartJsonCapacity kPostCloseTransferDelayMs").split():
    fixture += re.search(r"^constexpr [^=\n]+\b" + name + r" =\s*[^;]*;", app, re.M).group() + "\n"
fixture += section("constexpr uint32_t kBinaryFrameHeaderBytes", "constexpr uint32_t kBatteryCapacityMah")
fixture += section("struct SegmentState {", "SegmentState g_segment;")
fixture += section("bool g_recording_ready =", "enum StorageOperationType")
fixture += r'''
SegmentState g_segment, g_idea;
TransferState g_transfer_state;
#define fmt snprintf
size_t control_payload_limit() { return 244; }
#define segment_rec_gap_samples(s) 0
#define segment_dropped_samples(s) 0
#define segment_clipping_ppm(s) 0
#define segment_p95_q15(s) 0
#define segment_peak_q15(s) 0
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify_generation(const uint8_t *p, size_t n, uint32_t owner) {
  const bool chunk = !memcmp(p, "MBF1", 4);
  const std::string frame((const char *)p, n);
  const char *kind = chunk ? "chunk" : frame.find("file_start") != std::string::npos ? "start" :
      frame.find("file_spans") != std::string::npos ? "spans" : "end";
  ++attempts;
  switch_at(kind);
  if (owner && owner != generation) { ++rejected; return MICBAND_SF32_BLE_NOTIFY_ERROR; }
  if (busy) return MICBAND_SF32_BLE_NOTIFY_BUSY;
  if (chunk) {
    assert(n > 15);
    chunk_offset = p[9] | (p[10] << 8) | (p[11] << 16) | (uint32_t(p[12]) << 24);
    for (size_t i = 15; i < n; ++i) assert(p[i] == file_byte(chunk_offset + i - 15));
    ++chunks;
  }
  else if (!strcmp(kind, "start")) ++starts;
  else if (!strcmp(kind, "spans")) ++spans;
  else { ++ends; if (end_error) return MICBAND_SF32_BLE_NOTIFY_ERROR; }
  return MICBAND_SF32_BLE_NOTIFY_OK;
}
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify(const uint8_t *p, size_t n) {
  return micband_sf32_ble_try_notify_generation(p, n, 0);
}
'''
for fn in ("duration_ms_for_samples", "hour_encoded_samples", "capture_start_ts", "try_notify_json",
           "try_notify_json_scoped", "send_file_start", "send_file_end", "send_binary_chunk"):
    fixture += function(fn)
fixture += section("// ---- VAD spans 转发助手", "static void recording_mark_path")
fixture += section("bool transfer_link_ready(", "void update_display_recording_status(")
fixture += section("void close_transfer_state(void) {", "// ---- VAD spans")
fixture += section("static void finish_sync_now_batch(", "bool seal_recording(")
fixture += section("bool pending_ack_busy(void) {", "void deliver_worker_json(")
fixture += r'''
bool queue_current_recording(bool &, bool *held) {
  *held = deferred;
  if (!deferred) request_transfer();
  return !deferred;
}
'''
fixture += function("apply_sync_now")
for fn in ("find_token find_json_key parse_uint64_after parse_json_string_after control_file_id_matches_name "
           "control_type_is control_file_id_matches_current control_file_id_matches_last").split():
    fixture += function(fn)
fixture += r"""
struct { bool reading; char cursor[64]; } g_recovery;
bool micband_auth_serial_trusted() { return false; }
bool g_auth_session_ok = true;
uint32_t g_auth_session_generation = 1;
void auth_reset_session() { g_auth_session_ok = false; g_auth_session_generation = 0; }
#define micband_diag_event(...) ((void)0)
void notify_request_result(const char*, const char*, const char *status) { result = status; }
void notify_auth_required() { assert(false); }
"""
fixture += function("send_device_status")
fixture += section("bool recording_name_busy(", "// Unpublished slots.")
fixture += function("auth_session_matches_current")
fixture += function("auth_transfer_allowed")
fixture += function("sync_auth_connection_lifecycle")
fixture += function("parse_json_bool_after")
fixture += function("parse_request_uuid")
fixture += section("void finish_skip_replay(", "bool schedule_storage_operation(")
fixture += function("queue_segment_reschedule_after_clock_sync")
fixture += r'''
MicbandPhoneZone g_pending_phone_zone;
bool g_phone_zone_pending;
unsigned sets, persists;
bool micband_sf32_clock_set_epoch_ms(uint64_t ms) {
  assert(g_transfer_start_ack_seen && g_transfer_ack_offset == size && ms == 1800000000000ULL);
  ++sets;
  return true;
}
bool persist_clock_state(bool force) { assert(force); ++persists; return true; }
void control(const char *text) {
  sync_auth_connection_lifecycle();
'''
fixture += section('  if (control_type_is(text, "status_request")) {', '  if (!auth_session_allowed()) {')
fixture += section('  if (control_type_is(text, "sync_now")) {', '  if (control_type_is(text, "storage_info")) {')
fixture += section('  if (control_type_is(text, "skip_reset")) {', '  if (control_type_is(text, "record_mark_ack")) {')
clock = app.index("  uint64_t epoch_ms = 0;", app.index("void handle_control_text("))
fixture += app[clock:app.index('  if (control_type_is(text, "wallpaper"))', clock)]
fixture += section('  if (\n    !auth_transfer_allowed() &&', r' else if (find_token(text, "\"type\":\"idea_toggle\"")) {')
fixture += section(r' else if (find_token(text, "\"type\":\"ready\"")) {', '\n}')
fixture += r'''
  // The ready handshake drains its status reply immediately in this fixture.
  if (control_type_is(text, "ready")) g_status_bundle.request_pending = false;
}
void ack(const char *status, unsigned off = 0, const char *id = file) {
  char text[120];
  snprintf(text, sizeof(text), R"({"status":"%s","offset":%u,"fileId":"%s"})", status, off, id);
  control(text);
}
void tick(unsigned elapsed = 0) { now += elapsed; pump_transfer_once(); }
void worker_tick(unsigned elapsed = 0) {
  tick(elapsed);
''' + section("    if (!g_transfer_requested && !g_transfer_state.active && !g_last_transfer_name[0]) {",
              "    if (!storage_pending && g_storage_operation.type") + r'''
}
bool new_ready = true;
void switch_at(const char *point) {
  if (handoff != point) return;
  handoff.clear();
  g_pair_code_generation = generation;
  g_pair_code[0] = '1';
  ++generation;
  sync_auth_connection_lifecycle();
  assert(!g_pair_code[0] && !g_pair_code_generation);
  assert(!g_auth_session_ok && !g_transfer_requested);
  g_auth_session_ok = true;
  g_auth_session_generation = generation;
  if (new_ready) control(R"({"type":"ready","next":"file_start"})");
  assert(g_transfer_requested == new_ready);
}
void sync() {
  g_pending_sync_now = {"req", 1, true};
  if (finished) strcpy(g_pending_sync_now.request_id, "next");
  apply_sync_now();
  tick();
}
void test_stall(bool report_error) {
  const char *first = R"({"type":"sync_now","request_id":"00000000-0000-4000-8000-000000000001","batch":true})";
  const char *next = R"({"type":"sync_now","request_id":"00000000-0000-4000-8000-000000000002","batch":true})";
  const unsigned prefix = 32768;
  check_offsets = g_segment.open = true;
  file_crc = 42;
  control(first); apply_sync_now(); worker_tick();
  assert(starts == 1 && initial.find("draining") != std::string::npos);
  ack("ready");
  auto stream = [](unsigned confirm_through) {
    for (int i = 1; i <= 256 && !transfer_window_full() && !g_last_transfer_name[0]; ++i) {
      worker_tick();
      if (i % 16 == 0 && g_transfer_state.offset <= confirm_through) ack("chunk", g_transfer_state.offset);
    }
  };
  stream(prefix);
  assert(transfer_window_full() && g_transfer_progress.high == prefix && !ends);
  worker_tick(90000);
  if (report_error) ack("error", prefix);
  worker_tick();
  assert(starts == (report_error ? 2u : 1u) && g_transfer_progress.high == prefix);
  ack("done");  // No file_end for this offer.
  assert(!pending_ack_busy());
  control(R"({"type":"status_request"})");
  worker_tick(29999);
  assert(!g_transfer_progress.count && g_transfer_state.active);
  g_status_bundle.request_pending = false;
  worker_tick(1); worker_tick();
  assert(g_transfer_progress.count == 1 && !g_transfer_state.active && !commits);
  assert(finished == 1 && result.find(R"("status":"failed")") != std::string::npos);
  assert(result.find(R"("files":0})") != std::string::npos);

  // A status bundle can delay a new file, but cannot consume its request.
  worker_tick(60000);
  file = "b.opus"; size = 128;
  request_transfer();
  control(R"({"type":"status_request"})");
  assert(g_status_bundle.request_pending && g_status_bundle.requested_generation == generation);
  worker_tick();
  assert(g_transfer_requested && !g_transfer_state.active);
  g_status_bundle.request_pending = false;
  worker_tick(); ack("ready"); worker_tick(); worker_tick();
  assert(ends == 1 && !strcmp(g_last_transfer_name, file));
  ack("done", 0, "a.opus");
  assert(!pending_ack_busy());
  ack("done"); ack_persist_worker_tick();
  assert(commits == 1 && g_transfer_requested);

  file = "a.opus"; size = 65536; saved = false;
  const unsigned offers = starts, sent = chunks;
  worker_tick();
  assert(!g_transfer_state.active && !g_transfer_requested && starts == offers);
  control(first); apply_sync_now(); worker_tick();
  assert(initial.find("busy") != std::string::npos && starts == offers && !g_transfer_state.active);
  control(next); apply_sync_now(); worker_tick();
  assert(initial.find("draining") != std::string::npos && starts == offers + 1);
  ack("ready", prefix); worker_tick();
  assert(chunks == sent + 1 && chunk_offset == prefix);
  stream(size);
  assert(ends == 2 && !strcmp(g_last_transfer_name, file));
  ack("done"); ack("done");
  assert(pending_ack_busy() && commits == 1 && finished == 1);
  ack_persist_worker_tick(); worker_tick(); ack("done"); ack_persist_worker_tick(); worker_tick();
  assert(commits == 2 && finished == 2 && !pending_ack_busy());
  assert(result.find(R"("request_id":"00000000-0000-4000-8000-000000000002")") != std::string::npos);
  assert(result.find(R"("status":"ok")") != std::string::npos);
  assert(result.find(R"("files":1})") != std::string::npos);
}
void test_handoff(const std::string &at) {
  g_segment.open = true;
  size = 128;
  file_crc = 0x89abcdefu;
  with_spans = at == "spans";
  new_ready = at != "idle" && at != "batch";
  read_error = at == "failure" || at == "close" || at == "after";
  if (at != "timeout") handoff = at == "failure" || !new_ready ? "read" : at;
  sync();
  if (at == "timeout") {
    ack("ready", size); tick();
    new_ready = false;
    handoff = at;
    tick(kBleEndAckTimeoutMs); tick(); tick();
    assert(generation == 2 && starts == 1 && ends == 1 && !commits && !g_transfer_requested);
    return;
  }
  if (at == "ledger") {
    ack("ready", size); tick(); ack("done");
    switch_at(at.c_str()); tick();
    assert(pending_ack_busy() && !commits && starts == 1);
    ack_persist_worker_tick(); tick();
    assert(commits == 1 && !pending_ack_busy() && !finished);
    return;
  }
  if (at != "start" && at != "scan") {
    if (!with_spans) ack("ready", at == "end" ? size : 0);
    busy = at == "busy";
    tick();
    if (busy || at == "after") {
      assert(closes == (busy ? 0u : 1u) && g_transfer_requested == busy);
      switch_at(at.c_str());
    }
  }
  assert(generation == 2 && !chunks && !spans && !ends && !commits && !finished);
  if (at == "start" || at == "spans" || at == "chunk" || at == "end")
    assert(rejected == 1 && attempts == starts + 1);
  busy = read_error = with_spans = false;
  if (at == "batch") {
    g_pending_sync_now = {"new", 2, true};
    apply_sync_now();
    assert(g_pending_sync_now.generation == 2);
  }
  tick(15); apply_sync_now(); tick(); tick();
  const unsigned old_starts = at == "start" || at == "scan" ? 0 : 1;
  assert(starts == old_starts + (at != "idle") && !chunks && !ends && !commits);
  const unsigned old_closes = at == "scan" ? 0 : 1;
  assert(closes == old_closes && !finished);
  if (at == "idle") return;
  ack("ready");
  if (at == "busy") {
    busy = true; tick(); busy = false;
    const unsigned tries = attempts;
    tick(14); assert(attempts == tries && !chunks);
    tick(1);
  } else tick();
  tick();
  assert(chunks == 1 && ends == 1 && closes == old_closes + 1);
  ack("done"); ack("done"); ack_persist_worker_tick(); tick();
  assert(commits == 1 && finished == (at == "batch"));
  if (finished) assert(result.find(R"("request_id":"new")") != std::string::npos &&
                       result.find(R"("files":1)") != std::string::npos);
}
void test_seek(const std::string &at) {
  check_offsets = g_segment.open = true;
  size = 8192;
  sync();
  const bool prior = at == "prior";
  if (prior) {
    ack("ready", size); tick(); ack("done"); ack_persist_worker_tick();
    assert(commits == 1 && !seeks && !finished);
    file = "b.opus"; saved = false; tick();
  }
  const bool retry = at == "retry" || at == "rewind";
  const unsigned prefix = retry ? 0 : 4096;
  if (retry) {
    ack("ready"); tick();
    assert(!seeks && cursor == 4096 && chunks == 1 && !chunk_offset);
    busy = true; tick(); busy = false;
    ack("retry", 0); tick(14);
    assert(!seeks && g_transfer_state.chunk_pending);
  } else {
    ack("ready", prefix);
    if (at == "both") ack("retry", 128);
    if (at == "snapshot") during_seek = [] { ack("chunk", 4200); };
    if (at == "switch") during_seek = [] { handoff = "seek"; switch_at("seek"); };
  }
  seek_error = at != "both" && at != "snapshot" && at != "rewind";
  worker_tick(1);
  assert(seeks == 1);
  if (seek_error) {
    assert(closes == 1u + prior && !g_transfer_state.active && !pending_ack_busy());
    assert(chunks == unsigned(retry) && reads == unsigned(retry) && ends == unsigned(prior));
    if (at == "switch") {
      tick();
      assert(starts == 2 && !finished && !commits && !chunks);
      return;
    }
    ack("done"); ack("retry"); ack_persist_worker_tick(); worker_tick();
    assert(commits == unsigned(prior) && !g_transfer_requested && finished == 1);
    assert(result.find(R"("status":"failed")") != std::string::npos);
    assert(result.find(prior ? R"("files":1})" : R"("files":0})") != std::string::npos);
    seek_error = false;
    control(R"({"type":"ready","next":"file_start"})"); tick();
    ack("ready", prefix); tick();
  }
  assert(chunks == 1u + retry && chunk_offset == prefix);
  for (int i = 0; i < 40 && ends == unsigned(prior); ++i) tick();
  assert(ends == 1u + prior);
  ack("done"); ack("done"); ack_persist_worker_tick();
  assert(commits == 1u + prior);
}
void exclude_b() {
  result.clear();
  control(R"({"type":"skip_add","request_id":"11111111-1111-4111-8111-111111111111","fileId":"b.opus","size":128,"crc32":42})");
  assert(result == "ok");
}
void test_skip(const std::string &at) {
  g_segment.open = true;
  size = 128;
  assert(transfer_skip_add("b.opus", size, 42, false));
  sync(); ack("ready", size); tick(); ack("done");
  if (at == "replay") { new_ready = false; handoff = "mark"; }
  ack_persist_worker_tick();
  assert(commits == 1 && g_transfer_requested && starts == 1 && ends == 1);
  file = "b.opus"; file_crc = at == "different" ? 43 : 42; saved = false;
  control(R"({"type":"skip_reset","request_id":"22222222-2222-4222-8222-222222222222"})");
  assert(result == "ok");
  if (at == "scan") {
    strcpy(g_sync_priority_recording, file);
    after_unlock = exclude_b;  // Priority scan has just accepted B.
  }
  busy = at == "busy";
  with_spans = at == "spans";
  worker_tick();
  assert(!after_unlock);
  busy = false;
  if (at == "started") { ack("ready"); tick(); assert(chunks == 1); }
  if (at == "snapshot") {
    // Both arrive as the worker releases the skip table. Defer this ready to the next check.
    after_unlock = [] { exclude_b(); ack("ready"); };
    worker_tick();
    assert(!after_unlock && !chunks);
  } else if (at != "scan") exclude_b();
  if (at == "replay") {
    assert(generation == 2 && starts == 2);
    control(R"({"type":"ready","next":"file_start"})");
  }
  if (at == "queued") ack("ready", size);
  worker_tick(1000);
  if (at == "replay") {
    assert(closes == 2 && !g_transfer_state.active && g_transfer_requested);
    file = "c.opus";
    worker_tick();
    ack("ready", 0, "b.opus"); ack("done", 0, "b.opus");
    worker_tick();
    assert(!reads && !pending_ack_busy() && starts == 3);
  } else worker_tick();
  if (at == "replay" || at == "started" || at == "different") {
    if (at != "started") { ack("ready"); tick(); tick(); }
    assert(chunks == 1 && ends == 2);
    ack("done"); ack_persist_worker_tick(); assert(commits == 2);
    return;
  }
  assert(starts == (at == "scan" || at == "busy" ? 1u : 2u));
  assert(!g_transfer_state.active && !g_transfer_requested && closes == 2);
  ack("ready"); ack("done"); worker_tick(120000);
  assert(!reads && !spans && !chunks && ends == 1 && commits == 1 && !pending_ack_busy());
  assert(!g_transfer_progress.count && finished == 1);
  assert(result.find("failed") != std::string::npos &&
         result.find(R"("files":1)") != std::string::npos);
}
int main(int, char **argv) {
  std::string mode = argv[1];
  if (mode == "stall") { test_stall(std::string(argv[2]) == "error"); return 0; }
  if (mode == "skip") { test_skip(argv[2]); return 0; }
  if (mode == "seek") { test_seek(argv[2]); return 0; }
  if (mode == "handoff") { test_handoff(argv[2]); return 0; }
  if (mode == "retention") {
    const char *reset = R"({"type":"skip_reset","request_id":"00000000-0000-4000-8000-000000000001"})";
    const char *add = R"({"type":"skip_add","request_id":"00000000-0000-4000-8000-000000000002","fileId":"a.opus","size":1,"crc32":2})";
    const char *ready = R"({"type":"ready","next":"file_start"})";
    auto &policy = recording_prune_policy;
    control(reset);
    control(add);
    control(ready);
    assert(g_transfer_requested && policy.order(file) == MICBAND_PRUNE_KEEP);
    control(reset);
    control(R"({"type":"ack","status":"ready","fileId":"a.opus","offset":0})");
    assert(policy.order(file) == MICBAND_PRUNE_DEFER && !recording_name_busy(file));
    policy.take_changes();
    control(add);
    assert(result == "ok" && !policy.claim(file));
    control(reset);
    control(ready);
    assert(policy.order(file) == MICBAND_PRUNE_NORMAL);
    policy.take_changes();
    assert(policy.claim(file));
    control(add);
    assert(result == "invalid");
    policy.release();
    strcpy(g_pending_ack.name, file);
    g_ack_persist_blocked = true;
    assert(policy.order(file) == MICBAND_PRUNE_KEEP);
    return 0;
  }
  if (mode == "deadline") file_crc = 0x89abcdefu;
  deferred = mode == "deferred";
  backoff = mode == "backoff" || mode == "empty" || mode == "legacy";
  clock_set = deferred || backoff;
  if (clock_set) file = "b.opus";
  g_segment.open = !clock_set;
  g_recording_ready = backoff;
  if (mode == "empty" || mode == "legacy") {
    saved = mode == "empty";
    g_pending_sync_now = {"req", 1, mode != "legacy"};
    apply_sync_now();
    assert(replies == 1 && initial.find(R"("status":"failed")") != std::string::npos);
    assert(!g_sync_now_batch.request.generation && g_transfer_requested == !saved);
    return 0;
  }
  sync();
  assert(starts == 1);
  if (deferred || backoff) {
    assert(replies == 1 && scans == 2 && !g_sync_priority_recording[0] && !finished);
    assert(initial.find(R"("status":"draining")") != std::string::npos);
    backoff = false;  // Expire the delay before the old file's ACK.
    assert(!strcmp(g_transfer_state.segment.name, "b.opus"));
    ack("ready", size - 1); tick(); tick(); ack("done"); tick();
    assert(pending_ack_busy() && !finished);
    ack_persist_worker_tick(); tick();
    assert(commits == 1 && finished == 1 && result.find(R"("request_id":"req")") != std::string::npos);
    assert(result.find(R"("status":"failed")") != std::string::npos);
    assert(result.find(R"("files":1})") != std::string::npos);
    tick(120000);
    assert(!g_transfer_requested && finished == 1 && starts == 1);
    if (!deferred) {
      g_pending_sync_now = {"req", 1, true};
      apply_sync_now(); tick();
      assert(finished == 1 && scans == 3 && starts == 1);
      sync();
      assert(finished == 2 && result.find(R"("status":"ok")") != std::string::npos);
    }
    return 0;
  }
  if (mode == "clock") {
    const char *ready = R"({"type":"ack","status":"ready","fileId":"a.opus","offset":65536,"epoch_ms":1800000000000})";
    control(R"({"status":"ready","fileId":"b.opus","offset":0,"epoch_ms":1800000000000})");
    control(R"({"status":"ready","fileId":"a.opus","offset":65537,"epoch_ms":1800000000000})");
    control(R"({"type":"ack","status": "ready","fileId":"a.opus","offset":0,"epoch_ms":1800000000000})");
    assert(!sets && !persists && !g_pending_clock_segment_start_ms && !g_transfer_start_ack_seen);
    const char *conflict = R"({"type":"ack","fileId":"a.opus","status":"ready","offset":65536,"epoch_ms":1800000000000,"details":{"status":"done"}})";
    control(conflict);
    assert(!sets && !persists && !g_pending_clock_segment_start_ms);
    assert(!g_transfer_start_ack_seen && !g_transfer_ack_offset && !pending_ack_busy() && !commits);
    control(ready);
    assert(sets == 1 && persists == 1 && g_pending_clock_segment_start_ms == 1800000000000ULL);
    g_pending_clock_segment_start_ms = 0;
    control(ready);
    tick();
    assert(ends == 1 && !g_transfer_state.active);
    control(ready);
    assert(sets == 1 && persists == 1 && !g_pending_clock_segment_start_ms);
    control(conflict);
    assert(!pending_ack_busy() && !commits);
    ack("done"); ack("done");
    assert(pending_ack_busy() && !commits);
    ack_persist_worker_tick();
    ack("done"); ack_persist_worker_tick();
    assert(commits == 1 && !pending_ack_busy());
    return 0;
  }
  if (mode == "full") {
    for (const char *next : {"b.opus", "c.opus"}) {
      tick(120000); file = next; tick();
    }
    tick(120000);
    assert(starts == 3 && scans == 3 && finished == 1 && !commits);
    file = "d.opus";
    strcpy(g_sync_priority_recording, file);
    const unsigned prior_marks = marks;
    for (unsigned i = 0; i < 4; ++i) {
      request_transfer(); tick(5000);
      assert(scans == 3 && marks == prior_marks + i + 1);
      assert(!g_transfer_requested && !g_sync_priority_recording[0]);
    }
    sync();
    assert(starts == 4 && scans == 4 && finished == 1 && !commits);
    return 0;
  }
  if (mode == "ready") {
    for (int i = 0; i < 300; ++i) { tick(10000); tick(); }
    assert(starts > 1 && starts < 10);
  } else if (mode == "window") {
    ack("ready");
    for (unsigned i = 0; i < 3; ++i) {
      for (int j = 0; j < 100; ++j) tick();
      assert(g_transfer_state.offset == (i + 1) * kBleAckWindowBytes);
      tick(110000);
      assert(!finished);
      if (i < 2) ack("chunk", g_transfer_state.offset);
    }
    ota = true; tick(); tick(180000); ota = false; tick();
    assert(!finished);
    for (int i = 0; i < 5; ++i) { ack("retry"); tick(5000); }
  } else if (mode == "deadline") {
    // Lost done retries keep the same high-water mark across the tick wrap.
    const unsigned began = now;
    for (int i = 0; i < 3; ++i) { ack("ready", size); tick(); tick(30000); }
    ack("ready", size); tick(); tick(29999);
    assert(now < began && !finished && ends == 4 && !strcmp(g_last_transfer_name, file));
    tick(1);
    assert(finished == 1 && !g_last_transfer_name[0]);
  } else {
    end_error = mode == "error";
    for (int i = 0; i < 7; ++i) { ack("ready", size); tick(); tick(30001); }
    assert(end_error ? ends == 1 : ends > 1 && ends < 7);
  }
  tick();
  assert(finished == 1 && !commits && result.find("failed") != std::string::npos);
  assert(!g_transfer_requested && !g_transfer_state.active && !g_last_transfer_name[0]);
  ack("done"); request_transfer(); tick();
  assert(!pending_ack_busy() && !g_transfer_state.active);
  g_pending_sync_now = {"req", 1, true};  // Redelivery of the same request.
  apply_sync_now(); tick();
  assert(!g_sync_now_batch.request.generation && !g_transfer_state.active && finished == 1);
  end_error = false;
  sync(); ack("ready", size - 1); tick();
  assert(g_transfer_state.offset == size);
  tick();
  if (mode == "deadline") {
    ack("done", 0, "other.opus");
    assert(!pending_ack_busy() && !commits && !strcmp(g_last_transfer_name, file));
  }
  ack("done");
  assert(g_pending_ack.pending && !commits);
  ack("done"); tick(180000);
  assert(pending_ack_busy() && finished == 1 && !commits);
  assert(g_pending_ack.pending && !strcmp(g_pending_ack.name, file));
  assert(g_pending_ack.size == size && g_pending_ack.crc32 == file_crc);
  ack_persist_worker_tick();
  assert(commits == 1 && !pending_ack_busy());
  file = "b.opus"; saved = false; tick(); tick(120000); tick();
  assert(commits == 1 && finished == 2 && result.find("failed") != std::string::npos);
  assert(result.find("\"files\":1") != std::string::npos);
}
'''
with tempfile.TemporaryDirectory(prefix="micband-transfer-") as tmp:
    path = Path(tmp)
    (path / "rtconfig.h").touch()
    (path / "pump.cpp").write_text(fixture)
    subprocess.run(["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", tmp, "-I", str(src),
                    str(path / "pump.cpp"), "-o", str(path / "pump")], check=True, timeout=20)
    for scenario in ("retention", "ready", "window", "done", "deadline", "error", "full", "deferred", "backoff", "empty", "legacy", "clock"):
        subprocess.run([path / "pump", scenario], check=True, timeout=5)
    for point in ("failure", "read", "close", "after", "idle", "batch", "busy", "scan", "start", "spans", "chunk", "end", "ledger", "timeout"):
        subprocess.run([path / "pump", "handoff", point], check=True, timeout=5)
    for point in ("resume", "retry", "prior", "both", "snapshot", "switch", "rewind"):
        subprocess.run([path / "pump", "seek", point], check=True, timeout=5)
    for point in ("replay", "queued", "scan", "busy", "spans", "snapshot", "different", "started"):
        subprocess.run([path / "pump", "skip", point], check=True, timeout=5)
    for point in ("error", "silence"):
        subprocess.run([path / "pump", "stall", point], check=True, timeout=5)
