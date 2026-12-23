"""Run the recorder, including its write and seal paths, on an in-memory port."""
import os
from pathlib import Path
import runpy
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()


def chunk(start, end):
    i = app.index(start)
    return app[i:app.index(end, i)]


platform = (src / "micband_sf32_platform.h").read_text()
i = platform.index("typedef enum MicbandSf32PublishResult")
publish_result = platform[i:platform.index(";", i) + 1]
fixture = r'''
#include <cassert>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include "micband_recorder_core.h"
using std::string;
using opus_int32 = int;
struct OpusEncoder {} encoder;
#define OPUS_OK 0
#define opus_encoder_ctl(...) 0
#define opus_encoder_create(...) (&encoder)
#define opus_encoder_destroy(x) assert(x == &encoder)
#define fmt snprintf
#define micband_diag_event(...) ((void)0)
void rt_kprintf(const char *, ...) {}
void rt_enter_critical() {}
void rt_exit_critical() {}
void update_display_recording_status(bool = false) {}
bool fail_encode;
int opus_encode(OpusEncoder *e, int16_t *, int n, uint8_t *p, int size) {
  assert(e == &encoder && n == 320 && size >= 60);
  memset(p, 1, 60);
  return fail_encode ? -1 : 60;
}

struct MicbandSf32File { string *bytes; size_t at; bool reading; };
std::map<string, string> fs;
string fault, ack;
unsigned reads, writes, handles, transfers, closes;
size_t fail_at, partial;
int micband_sf32_storage_path_status(const string &p) { return fs.count(p); }
int micband_sf32_storage_path_size(const string &p, uint32_t *n) {
  if (p == fault || fault == "offline") return -1;
  *n = fs.count(p) ? fs.at(p).size() : 0; return fs.count(p);
}
int micband_sf32_storage_acked_name_status(const char *, const string &n) { return n == ack; }
bool micband_sf32_storage_open_read(const string &p, MicbandSf32File *f) {
  if (!fs.count(p)) return false;
  *f = {&fs.at(p), 0, true}; ++handles; return true;
}
int micband_sf32_storage_read(MicbandSf32File *f, void *out, size_t n) {
  ++reads;
  if (fault == "read") return -1;
  n = f->bytes->copy(static_cast<char *>(out), n, f->at);
  f->at += n; return int(n);
}
bool micband_sf32_storage_open_append(const string &p, MicbandSf32File *f) {
  *f = {&fs[p], fs[p].size(), false}; ++handles; return true;
}
bool micband_sf32_storage_write(MicbandSf32File *f, const void *p, size_t n) {
  assert(f->bytes && !f->reading && n);
  const bool fail = ++writes == fail_at;
  f->bytes->append(static_cast<const char *>(p), fail ? std::min(partial, n) : n);
  return !fail;
}
bool micband_sf32_storage_sync(MicbandSf32File *f) {
  assert(f->bytes && !f->reading); return fault != "sync";
}
bool micband_sf32_storage_close(MicbandSf32File *f) {
  assert(handles && f->bytes);
  bool fail = f->reading && fault == "close-read";
  --handles; f->bytes = nullptr;
  if (!f->reading) ++closes;
  return !fail && (f->reading || fault != "close");
}
bool micband_sf32_storage_write_text(const string &p, const string &s) {
  bool fail = p == fault;
  fs[p] = fail ? s.substr(0, 3) : s;
  return !fail;
}
bool micband_sf32_storage_remove(const string &p) { return fault != "remove" && fs.erase(p); }
unsigned scans;
int micband_sf32_storage_next_recording_wip(const char *, const string &after, char *name, size_t size) {
  ++scans;
  for (const auto &entry : fs) {
    const auto p = entry.first;
    if (p.size() < 15 || p.substr(p.size()-5) != ".opus" || !fs.count(p+".wip")) continue;
    const auto n = p.substr(9);
    if (n <= after) continue;
    snprintf(name, size, "%s", n.c_str()); return 1;
  }
  return 0;
}
using rt_base_t = int;
int irq;
int rt_hw_interrupt_disable() { return irq++; }
void rt_hw_interrupt_enable(int before) { assert(irq == before+1); irq=before; }
''' + chunk('constexpr uint32_t kTransferSkipCapacity', '// Recorder worker only.') + platform[
    platform.index('typedef enum MicbandSf32PruneOrder'):platform.index('bool micband_sf32_storage_ensure_free_ex(')] + r'''
bool g_ack_persist_blocked;
bool micband_sf32_storage_open_recording(const string &p, uint32_t n, MicbandSf32File *f) {
  if (p == "/micband/"+ack || fs.count(p+".crc") || fault == "open") return false;
  if (n) {
    if (!fs.count(p) || fs.at(p).size() != n || !fs.count(p+".wip")) return false;
  } else {
    if (fs.count(p) || fs.count(p+".start") || !fs[p+".wip"].empty()) return false;
  }
  return micband_sf32_storage_open_append(p, f);
}
''' + publish_result + r'''
MicbandSf32PublishResult micband_sf32_storage_publish_recording(const string &p, uint32_t n, uint32_t crc) {
  if (fault == "size" || !fs.count(p) || fs.at(p).size() != n ||
      fs[p+".start"].empty() || !fs.count(p+".wip") || fs.count(p+".crc")) return MICBAND_SF32_PUBLISH_FAILED;
  if (fault == "defer") return MICBAND_SF32_PUBLISH_DEFERRED;
  char text[16]; snprintf(text, sizeof(text), "%08x\n", crc);
  if (!micband_sf32_storage_write_text(p+".crc", text) || fault == "unlink") return MICBAND_SF32_PUBLISH_FAILED;
  return fs.erase(p+".wip") ? MICBAND_SF32_PUBLISHED : MICBAND_SF32_PUBLISH_FAILED;
}
bool micband_sf32_storage_finish_recording_publication(const string &p, uint32_t n, uint32_t crc) {
  char text[10]; snprintf(text, sizeof(text), "%08x\n", crc);
  if (!fs.count(p+".crc") || fs.at(p).size() != n || !fs.count(p+".wip")) return false;
  if (fs.at(p+".crc").empty()) fs.at(p+".crc") = text;
  return fs.at(p+".crc") == text && fs.erase(p+".wip");
}
bool micband_sf32_storage_ensure_free_ex(const char *, uint32_t, const MicbandSf32PrunePolicy *) {
  assert(fault != "low");  // Reclaiming older audio is reserved for actual capture.
  return fault != "space";
}
int micband_sf32_storage_space_status(const char *, uint32_t needed) {
  assert(needed == 24 * 1024 * 1024);
  return fault == "unknown" ? -1 : fault != "low";
}
''' + chunk('constexpr const char *kStorageRoot', 'constexpr const char *kStorageSchemaMarker') + chunk(
    'constexpr uint32_t kMaxPath', 'constexpr uint64_t kLocalTimezoneOffsetMs') + chunk(
    'constexpr uint32_t kSf32MinFreeBytes', '// PCM 环缓冲大小') + chunk(
    'struct SegmentState {', '\n};') + r'''
};
constexpr unsigned kVadMaxSpans = 128, kStartJsonCapacity = 3072, kProgressPersistMs = 10000;
uint32_t g_span_src_ms[kVadMaxSpans], g_span_dur_ms[kVadMaxSpans], g_span_count;
uint32_t g_pcm_ring_dropped, g_pcm_write_gap_samples, g_progress_persist_last_ms;
constexpr unsigned kShortMarkMs = 60000;
uint32_t g_last_segment_closed_ms, ticks = 10, g_recording_mark_started_ms;
bool g_span_open, g_recording_mark_open, g_idea_display_on;
uint64_t g_span_open_base_samples, g_next_segment_start_ms;
char g_sync_priority_recording[64], g_last_transfer_name[64];
struct PendingAck { bool pending, in_progress; char name[64]; } g_pending_ack;
SegmentState g_segment{}, g_idea{};
struct Transfer { bool active; SegmentState segment; } g_transfer_state;
micband::Crc32 g_crc32;
constexpr uint64_t slot = 1800000000000ULL;
uint64_t current = slot + 20000, g_last_seen_slot_ms = slot + kSf32SegmentMs;
uint64_t micband_sf32_clock_epoch_ms() { return current; }
uint32_t micband_sf32_millis() { return ticks; }
''' + chunk('uint64_t hour_floor_ms(uint64_t epoch_ms) {', 'void schedule_current_hour_from_clock(') + r'''
struct LocalDateTime { unsigned month, day, hour, minute; };
LocalDateTime local_time_from_epoch_ms(uint64_t t) { return {1, 2, t >= slot + kSf32SegmentMs ? 4u : 3u, 4}; }
void request_transfer() { ++transfers; }
bool persist_clock_state(bool) { return fault != "clock"; }
void idea_publish_display(bool value) { g_idea_display_on = value; }
bool remember_recording_mark(uint64_t, uint64_t) { return true; }
static bool queue_current_recording(bool &, bool * = nullptr);
bool g_idea_toggle_requested, g_pair_reset_in_progress, g_shutdown_requested;
uint32_t g_pcm_ring_count, g_ota_seal_state, OTA_SEAL_IDLE;
struct Sync { unsigned generation; } g_pending_sync_now;
bool pending_ack_busy() { return g_pending_ack.pending || g_pending_ack.in_progress; }
uint64_t g_pcm_time_anchor_sample = 1, g_pcm_time_anchor_epoch_ms = slot + 10;
bool g_capture_paused, g_storage_operation_in_progress, g_recording_ready = true;
// These write-fault cases begin in an established recording session.
bool capture_allowed() { return true; }
void capture_session_tick() {}
constexpr unsigned kVadFrameSamples = 320, kVadPrerollSamples = 40000, kVad2ConfirmBufFrames = 4;
uint32_t g_vad_dropped_samples;
uint64_t g_pcm_ring_first_sample_index, g_vad_frame_first_index, g_vad_preroll_first_index;
uint64_t g_vad2_confirm_idx[kVad2ConfirmBufFrames], g_pcm_total_input_samples;
unsigned g_vad_frame_fill, g_vad_preroll_count, g_vad_preroll_write;
unsigned g_vad2_confirm_count, g_vad2_confirm_head, g_vad2_confirm_mark;
int16_t g_vad_preroll[kVadPrerollSamples], g_vad2_confirm_buf[kVad2ConfirmBufFrames][kVadFrameSamples];
enum { VAD2_IDLE, VAD2_CONFIRM } g_vad2_phase;
bool g_idea_toggle_in_progress, g_vad2_backfill_active, g_vad_voiced = true;
''' + chunk('void schedule_current_hour_from_clock(void) {', 'MicbandSf32BleNotifyResult try_notify_json') + chunk(
    'uint32_t duration_ms_for_samples(uint64_t samples) {', 'bool persist_clock_state(') + chunk(
    'uint32_t ogg_crc_update(', 'MicbandSf32BleNotifyResult send_file_start(') + chunk(
    'uint32_t g_reported_write_gap =', 'void close_transfer_state(') + chunk(
    'bool seal_recording(', 'static void idea_publish_display(') + chunk('static void idea_extend_mark(', 'static bool queue_current_recording(') + chunk('bool idea_close(', '// Single clicks') + chunk(
    'bool append_sample_at(', '// ---- VAD ') + chunk(
    'void pcm_ring_update_time_anchor(', 'uint32_t pcm_ring_pop(') + chunk(
    'void pcm_ring_inject_gap_ms(', 'struct LinkActivity') + chunk(
    'void vad_preroll_reset(void) {', 'void vad2_window_begin(') + chunk(
    'bool vad2_backfill_step(', 'void vad2_confirm_recycle_to_preroll(') + chunk(
    'static bool queue_current_recording(bool &has_audio, bool *deferred) {', 'static void apply_sync_now(') + r'''
unsigned queued;
bool g_vad_gate_enabled, g_vad_inst;
unsigned pcm_ring_pop(int16_t *p, unsigned count, uint64_t *first) {
  *first = 0; count = std::min(count, queued); queued -= count;
  for (unsigned i = 0; i < count; ++i) p[i] = 42;
  return count;
}
bool vad_gate_feed(const int16_t *p, unsigned count, uint64_t) {
  assert(g_segment.frame_samples < kOpusFrameSamples);
  return append_samples_at(p, count, 0);
}
''' + chunk('uint32_t g_storage_backoff_until_ms =', 'void log_recorder_stats(') + chunk(
    'void recording_recovery_tick(', 'void micband_recorder_worker(') + r'''
// Drive the actual worker loop. Stop it at a chosen idle wait.
bool g_recorder_running = true, g_storage_ready = true, g_pcm_sem = true, g_transfer_requested;
uint32_t g_rec_loop_beat_ms, g_rec_loop_stage, turns = 40;
constexpr unsigned kRecorderDrainSamples = 2560;
struct Bundle { bool active, request_pending; } g_status_bundle;
bool ota;
bool micband_ota_session_active() { return ota; }
bool ota_install_worker_tick() { return false; }
uint64_t g_pending_clock_segment_start_ms;
unsigned wakeups;
void rt_sem_release(bool sem) { assert(sem); ++wakeups; }
''' + chunk('void queue_segment_reschedule_after_clock_sync(uint64_t epoch_ms) {', 'bool append_sample_at(') + r'''
bool pump_transfer_once() { return false; }
struct Progress { struct { char name[64]; } current; bool full() const { return false; } } g_transfer_progress;
bool g_transfer_abort_requested;
bool transfer_link_ready() { return true; }
void finish_sync_now_batch(const char *) {}
void idea_cancel_pending_for_shutdown() {}
void vad2_window_cancel() { g_vad2_phase = VAD2_IDLE; }
void low_battery_finalize() { assert(false); }
void rt_thread_mdelay(unsigned) { assert(false); }
void micband_cpu_acct_dump(unsigned) {}
void micband_cpu_acct_reset() {}
void storage_audio_resume_retry_tick() {}
constexpr int STORAGE_OP_NONE = 0;
struct StorageOp { int type; } g_storage_operation;
void storage_operation_worker_tick() {}
void night_operation_worker_tick() {}
void idea_process_toggle_request() {}
void ack_persist_worker_tick() {}
void recording_mark_worker_tick() {}
void apply_sync_now() {}
''' + chunk('void emit_empty_hour_file(uint64_t slot_ms, bool observed);', 'bool pcm_ring_push_sample(') + r'''
#ifdef MICBAND_HW_V2
#include "micband_status_protocol.h"
#include "micband_control_reply_protocol.h"
bool micband_sf32_storage_open_write(const string &p, MicbandSf32File *f) {
  assert(!irq);
  fs[p].clear();
  return micband_sf32_storage_open_append(p, f);
}
string reply;
void deliver_worker_json(const char *json, uint32_t generation) {
  assert(!irq && !handles && generation == 7 && reply.empty());
  reply = json;
}
''' + chunk('struct PendingBuzzerOperation {', '\n#endif') + chunk(
    'bool read_buzzer_config(', 'void restore_buzzer_config(') + chunk(
    'void buzzer_operation_worker_tick(void) {', '\n#endif') + r'''
#endif
void log_recorder_stats() {}
unsigned recorder_wait_ms(unsigned) { return 50; }
unsigned rt_tick_from_millisecond(unsigned n) { return n; }
void rt_sem_take(bool, unsigned) { if (!--turns) g_recorder_running = false; }
''' + chunk('void micband_recorder_worker(void *parameter) {', 'extern "C" bool micband_sf32_idea_recording_active') + r'''
const string audio = "/micband/1.2.03.opus";
bool feed(unsigned n = kOpusFrameSamples) {
  queued = n;
  return drain_pcm_ring(n);
}

int main(int argc, char **argv) {
#ifdef MICBAND_HW_V2
  assert(micband_sf32_buzzer_init() && micband_sf32_buzzer_set_level(MICBAND_BUZZER_ON));
#endif
  assert(argc == 2);
  g_crc32.init();
  const string test = argv[1];
#ifdef MICBAND_HW_V2
  if (test == "buzzer") {
    turns = 1;
    g_buzzer_operation.pending = true;
    g_buzzer_operation.level = MICBAND_BUZZER_LOW;
    g_buzzer_operation.conn_generation = 7;
    strcpy(g_buzzer_operation.request_id, "22222222-2222-4222-8222-222222222222");
    micband_recorder_worker(nullptr);
    assert(!irq && !handles && writes == 1 && closes == 1 && g_buzzer_config_ready);
    assert(!g_buzzer_operation.pending && !g_buzzer_operation.in_progress);
    assert(micband_sf32_buzzer_level() == MICBAND_BUZZER_LOW);
    assert(reply == R"({"type":"buzzer_config_result","request_id":"22222222-2222-4222-8222-222222222222","status":"ok","level":1})");
    return 0;
  }
#endif
  if (test == "pause-map" || test == "pause-clock" || test == "pause-vad") {
    const bool step = test == "pause-clock";
    const bool second = test == "pause-vad";
    int16_t pcm[320] = {};
    g_pcm_time_anchor_sample = 0;
    for (unsigned i = 0; i < 14; ++i) {
      if (second && i == 13) span_end();
      if (i) pcm_ring_inject_gap_ms(820);
      ticks = 100 + i * 840;
      current = slot + 3000019 + i * 840 + (step && i ? 100 : 0);
      g_pcm_total_input_samples += 320;
      pcm_ring_update_time_anchor(current, ticks);
      assert(append_samples_at(pcm, 320, i * 320));
    }
    const auto &progress = fs.at(audio+".start");
    assert(g_span_open && g_span_count == unsigned(second));
    assert(progress.find("\"spans\":\"3000000:260\"") != string::npos);
    assert(close_segment() && !handles && g_span_count == 1 + unsigned(second));
    const auto &start = fs.at(audio+".start");
    assert(start.size() + RecordingProof::header <= 512);
    const char *expected =
        second ? "\"spans\":\"3000000:260,3010920:20\"" :
        step ? "\"spans\":\"3000000:280\"" :
               "\"spans\":\"3000000:20,3000840:20,3001680:";
    assert(start.find(expected) != string::npos);
    parse_spans_from_start_json(start.c_str());
    unsigned duration = 0;
    for (unsigned i = 0; i < g_span_count; ++i) duration += g_span_dur_ms[i];
    assert(g_span_count <= 9 && duration == 280);
    return 0;
  }
  if (test == "pause-drop" || test == "pause-skip" || test == "pause-tail" || test == "pause-next") {
    const bool tail = test == "pause-tail";
    const unsigned windows = test == "pause-drop" ? 7 : 2;
    const bool next_hour = test == "pause-next";
    int16_t pcm[320] = {};
    current = slot + (next_hour ? kSf32SegmentMs - 1201 : 3000009);
    g_pcm_time_anchor_sample = 0;
    auto block = [&]() {
      g_pcm_total_input_samples += 160;
      ticks += 10;
      current += 10;
      pcm_ring_update_time_anchor(current, ticks);
    };
    auto frame = [&]() {
      block(); block();
      assert(append_samples_at(pcm, 320, g_pcm_total_input_samples - 320));
    };
    for (unsigned i = 0; i < windows; ++i) {
      if (i) { pcm_ring_inject_gap_ms(820); ticks += 820; current += 820; }
      for (unsigned j = 0; j < 9; ++j) frame();
    }
    // The clock step falls inside a missing frame. A split final frame can
    // hide the index jump, while a skipped input need not report a ring drop.
    const uint64_t first = g_pcm_total_input_samples;
    if (tail) block();
    block();
    if (!next_hour) current -= 820 * (windows - 1);
    block();
    if (test == "pause-drop" || tail) g_pcm_ring_dropped += 320;
    if (tail) {
      block();
      assert(append_samples_at(pcm, 320, first));
    } else frame();
    assert(close_segment() && !handles);
    parse_spans_from_start_json(fs.at(audio+".start").c_str());
    if (next_hour) {
      assert(g_span_count == 2 && g_span_src_ms[0] == 3598800 && g_span_src_ms[1] == 3599800);
      assert(g_span_dur_ms[0] == 180 && g_span_dur_ms[1] == 180);
    } else {
      assert(g_span_count == 1 && g_span_src_ms[0] == 3000010 && g_span_dur_ms[0] == windows * 180 + 20);
    }
    return 0;
  }
  const bool retry_space = test == "cap-space";
  if (test == "cap127" || test == "cap128" || test == "cap-held" || retry_space) {
    const bool split = test != "cap127", held = test == "cap-held";
    const unsigned count = split ? 128 : 127;
    for (unsigned i = 0; i < count; ++i) {
      g_pcm_time_anchor_epoch_ms = current = slot + 20000 + ticks;
      fault = "sync";
      assert(!feed() && !handles && storage_backoff_active());
      fault.clear();
      if (retry_space) {
        while ((ticks += 20) < g_storage_backoff_until_ms) assert(feed());
      } else if (i+1 == count) for (int j = 0; j < 49; ++j) { ticks += 20; assert(feed()); }
      ticks = g_storage_backoff_until_ms;
    }
    const auto prior = fs.at(audio);
    if (retry_space) {
      const auto marker = fs.at(audio+".wip"), start = fs.at(audio+".start");
      g_pcm_time_anchor_epoch_ms = current = slot + 20000 + ticks;
      fault = "space";
      assert(!feed() && storage_backoff_active() && !handles && !transfers);
      assert(fs.at(audio+".wip") == marker && fs.at(audio+".start") == start && !fs.count(audio+".crc"));
      fault.clear();
      while ((ticks += 20) < g_storage_backoff_until_ms) assert(feed());
    }
    if (held) fault = "defer";
    g_pcm_time_anchor_epoch_ms = current = slot + 20000 + ticks;
    assert(feed() && g_segment.open && g_segment.source_samples == 320 && g_span_open);
    assert(g_span_count == (split ? 0 : 127));
    assert(g_segment.audio_path == (split ? "/micband/1.2.03_001.opus" : audio));
    if (split) {
      assert(fs.at(audio) == prior && fs.count(audio+".wip") == held);
      assert(fs.count(audio+".crc") == !held && transfers == !held);
    }
    fault.clear();
    assert(close_segment() && !handles && g_span_count == (split ? 1 : 128));
    const auto &start = fs.at(g_segment.start_path);
    if (retry_space) {
      assert(fs.at(audio+".start").find("\"rec_gap_ms\":1980460,") != string::npos);
      assert(start.find("\"rec_gap_ms\":31980,") != string::npos);
    } else assert(start.find(held ? "\"rec_gap_ms\":1000," : "\"rec_gap_ms\":980,") != string::npos);
    return 0;
  }
  if (test == "boot-silence") {
    g_vad_gate_enabled = true;
    g_last_seen_slot_ms = 0;
    vad_hour_tick();
    current = slot + kSf32SegmentMs;
    vad_hour_tick();
    assert(fs.empty() && transfers == 1);
    current += kSf32SegmentMs;
    vad_hour_tick();
    assert(fs.count("/micband/1.2.04.opus.crc") && transfers == 2 && !handles);
    return 0;
  }
  if (test == "silence") {
    assert(feed() && close_segment());
    g_vad_gate_enabled = true;
    g_last_seen_slot_ms = 0;
    vad_hour_tick();
    current = slot + kSf32SegmentMs;
    vad_hour_tick();
    const auto recorded = fs;
    const auto requests = transfers;
    fault = "unknown";
    emit_empty_hour_file(slot + kSf32SegmentMs, true);
    assert(fs == recorded && requests == transfers && !handles);
    fault = "low";
    current = slot + 2 * kSf32SegmentMs;
    vad_hour_tick();
    vad_hour_tick();
    assert(fs == recorded && transfers == requests + 1 && !handles);
    fault.clear();
    emit_empty_hour_file(slot + kSf32SegmentMs, true);
    assert(transfers == requests + 2 && fs.count("/micband/1.2.04.opus.crc"));
    return 0;
  }
  if (test == "clock") {
    assert(feed());
    queue_segment_reschedule_after_clock_sync(current);
    assert(apply_pending_clock_segment_reschedule() && g_segment.open && !closes);
    current = slot + kSf32SegmentMs;
    queue_segment_reschedule_after_clock_sync(current);
    assert(wakeups == 2 && g_segment.open && !closes);
    fault = "defer";
    turns = 1;
    micband_recorder_worker(nullptr);
    assert(!g_segment.open && g_next_segment_start_ms == current && closes == 1);
    assert(!handles && !transfers && !storage_backoff_active() && !g_pcm_write_gap_samples);
    return 0;
  }
  if (test == "rotate" || test == "defer" || test == "real-failure") {
    assert(feed(16*320));
    fault = test == "real-failure" ? "size" : "defer";
    if (test == "rotate") {
      current = slot + kSf32SegmentMs;
      for (unsigned i=0; i<320; ++i) assert(append_sample_at(123, current+i/16));
      assert(g_segment.start_ts == current && g_segment.source_samples == 320);
      assert(!close_segment());
    } else {
      bool has = false, held = false;
      assert(!queue_current_recording(has, &held) && !has);
      assert(held == (test == "defer"));
    }
    assert(!handles && !transfers && !g_sync_priority_recording[0]);
    assert(fs.count(audio+".wip") && !fs.count(audio+".crc"));
    assert(storage_backoff_active() == (test == "real-failure"));
    assert(g_pcm_write_gap_samples == (test == "real-failure" ? 4800u : 0u));
    return 0;
  }
  const bool rollover = test == "hole-roll";
  if (rollover) {
    g_vad_gate_enabled = true;
    g_last_seen_slot_ms = 0;
    current = slot - 1000;
    vad_hour_tick();
    current = slot;
    fault = "unknown";
    vad_hour_tick();
    fault.clear();
  }
  const bool hole = rollover || test == "hole" || test == "hole-sync" || test == "hole-remap";
  const bool resume = hole || test == "retry" || test == "older" || test == "remap";
  if (resume || test == "pause" ||
      test == "sync-first" || test == "idle-first" || test == "late" ||
      test == "held" || test == "unpublished" || test == "sync-older") {
    // A checkpoint can be reclaimed while opening the next part.
    if (hole) {
      bool has = false;
      assert(feed() && queue_current_recording(has) && has);
    }
    assert(feed()); ticks += 20;
    const string part = hole ? "/micband/1.2.03_001.opus" : audio;
    if (hole) for (const auto &file : {audio, audio+".start", audio+".crc"}) assert(fs.erase(file));
    if (rollover) {
      // Drain across the boundary and seal the new hour before the same worker tick.
      current = slot + kSf32SegmentMs;
      bool has = false;
      assert(append_sample_at(123, current) && queue_current_recording(has) && has);
      assert(fs.count(part+".crc") && fs.count("/micband/1.2.04.opus.crc"));
      const auto saved = fs;
      vad_hour_tick();
      assert(fs == saved && !fs.count(audio) && !handles);
      // Rolling the clock back and observing the same hour again does not erase B.
      current = slot - 1000;
      vad_hour_tick();
      current = slot;
      vad_hour_tick();
      current += kSf32SegmentMs;
      vad_hour_tick();
      assert(fs == saved && !handles);
      return 0;
    }
    const auto prior = fs.at(part);
    for (unsigned i=1; i<500; ++i) { assert(feed()); ticks += 20; }
    if (test == "pause") {
      assert(feed());
      cleanup_opus_stream(g_segment); g_segment = {}; handles = 0;
      recording_recovery_tick(slot); recording_recovery_tick(slot);
      assert(g_recovery.reading);
      ota = true; turns = 1; micband_recorder_worker(nullptr);
      assert(!handles && !g_recovery.reading);
      ota = false;
      for (int i=0; i<20; ++i) recording_recovery_tick(slot);
      assert(!handles && transfers == 1 && !fs.count(audio+".wip"));
      return 0;
    }
    const auto first = g_segment.first_sample_ts;
    fault = "sync";
    assert(!feed() && !handles && g_pcm_write_gap_samples == 160000);
    if (test == "older") fs[audio] = prior;
    fault.clear();
    for (int i=0; i<49; ++i) { ticks += 20; assert(feed()); }
    ticks += 20;
    if (!resume) {
      const bool recovered = test == "sync-first" || test == "idle-first";
      const bool published = recovered || test == "sync-older" || test == "late";
      if (test == "sync-older") fs[audio] = prior;
      const auto saved = fs.at(audio);
      if (test == "idle-first" || test == "late") {
        recording_recovery_tick(slot);
        if (test == "late") {
          assert(g_recovery.reading && feed() && g_segment.open);
        }
        const auto baseline = g_reported_write_gap;
        for (int i=0; i<20; ++i) recording_recovery_tick(slot);
        if (test == "late") assert(g_reported_write_gap == baseline);
        assert(!g_recovery.reading && !fs.count(audio+".wip") && fs.count(audio+".crc"));
      } else {
        if (!published) fault = test == "held" ? "defer" : "size";
        bool has = false, held = false;
        assert(queue_current_recording(has, &held) == published && has == published);
        assert(held == (test == "held"));
        assert(fs.count(audio+".wip") == !published && fs.count(audio+".crc") == published);
        fault.clear();
      }
      assert(fs.at(audio) == saved && transfers == unsigned(published));
      if (test != "late") assert(feed());
      assert(close_segment() && !handles && g_pcm_write_gap_samples == 175680);
      const auto &next = fs.at("/micband/1.2.03_001.opus.start");
      assert(next.find(recovered ? "\"rec_gap_ms\":980," : "\"rec_gap_ms\":10980,") != string::npos);
      return 0;
    }
    const auto prefix = fs.at(part);
    if (test == "remap" || test == "hole-remap") {
      // The same audio and hour can carry a different, valid time mapping.
      auto &start = fs.at(part+".start");
      const string key = "\"start_ts\":" + std::to_string(first);
      start.replace(start.find(key), key.size(), "\"start_ts\":" + std::to_string(first + 1000));
      RecordingProof proof = {};
      assert(start.size() < sizeof(proof.text));
      strcpy(proof.text, start.c_str());
      proof.stamp(prefix.size(), g_crc32.update(0, (const uint8_t *)prefix.data(), prefix.size()));
      start = proof.text;
    }
    if (test == "hole-remap") {
      bool has = false;
      assert(queue_current_recording(has) && !has && !fs.count(part+".crc"));
      assert(fs.count(part+".wip") && fs.at(part) == prefix);
    }
    if (test == "hole-sync") {
      bool has = false;
      assert(queue_current_recording(has) && has && fs.count(part+".crc"));
      assert(!fs.count(audio) && !fs.count(part+".wip") && g_sync_priority_recording == part.substr(9));
    }
    assert(feed() && close_segment() && !handles && g_pcm_write_gap_samples == 175680);
    if (hole) {
      const bool appended = test == "hole";
      assert(g_segment.audio_path == (appended ? part : audio));
      assert(fs.at(part).compare(0, prefix.size(), prefix) == 0);
      assert((fs.at(part).size() > prefix.size()) == appended);
      assert(fs.at(g_segment.start_path).find(test == "hole-remap" ?
             "\"rec_gap_ms\":10980," : "\"rec_gap_ms\":980,") != string::npos);
      return 0;
    }
    const auto &start = fs.at(audio+".start");
    if (test == "remap") {
      assert(fs.at(audio).compare(0, prefix.size(), prefix) == 0);
      assert(start.find("\"start_ts\":" + std::to_string(first + 1000)) != string::npos);
      assert(start.find("\"duration_ms\":10040,") != string::npos);
    }
    assert(start.find(test == "retry" ? "\"rec_gap_ms\":980," : "\"rec_gap_ms\":10980,") != string::npos);
    return 0;
  }
  if (test == "stat" || test == "offline") {
    assert(feed());
    cleanup_opus_stream(g_segment); g_segment = {}; handles = 0; g_span_open = false;
    const auto prior = fs.at(audio);
    fault = test == "stat" ? audio : "offline";
    unsigned old = writes;
    if (test == "stat") {
      assert(feed() && close_segment() && fs.count("/micband/1.2.03_001.opus.crc"));
    } else {
      assert(!feed() && storage_backoff_active() && writes == old);
    }
    assert(!handles && fs.at(audio) == prior);
    return 0;
  }
  if (test == "before-sync" || test == "after-sync") {
    for (unsigned i=0; i<501; ++i) { assert(feed()); ticks += 20; }
    const auto prior = fs.at(audio);
    for (unsigned i=0; i<68; ++i) { assert(feed()); ticks += 20; }
    ticks += 9000;
    assert(feed() && fs.at(audio).size() > prior.size());
    // Both progress writes survived. The audio directory can still be one sync behind.
    if (test == "before-sync") fs[audio] = prior;
    const auto saved = fs.at(audio);
    cleanup_opus_stream(g_segment); g_segment = {}; handles = 0; g_span_open = false;
    bool ready = false;
    assert(queue_current_recording(ready) && ready);
    assert(!handles && fs.at(audio) == saved && !fs.count(audio+".wip"));
    assert(fs.at(audio+".start").find(test == "before-sync" ?
           "\"duration_ms\":10020," : "\"duration_ms\":11400,") != string::npos);
    return 0;
  }
  if (test == "dual" || test == "empty-crc" || test == "empty-bad" ||
      test == "short-crc" || test == "wrong-crc") {
    assert(feed());
    fault = "unlink";
    assert(!close_segment() && !handles && !transfers);
    // Reload only the durable files after a cold start.
    fault.clear(); g_storage_backoff_level = 0; g_segment = {}; g_recovery = {};
    auto &crc = fs.at(audio+".crc");
    const auto correct = crc;
    if (test == "empty-crc" || test == "empty-bad") crc.clear();
    if (test == "empty-bad") fs.at(audio+".start").clear();
    if (test == "short-crc") crc.resize(8);
    if (test == "wrong-crc") crc[0] ^= 1;
    const auto saved = fs;
    for (int i=0; i<20; ++i) recording_recovery_tick(slot);
    assert(!handles && fs.at(audio) == saved.at(audio));
    if (test == "dual" || test == "empty-crc") {
      assert(!fs.count(audio+".wip") && transfers == 1 && fs.at(audio+".crc") == correct);
      assert(fs.at(audio+".start") == saved.at(audio+".start"));
    } else assert(!transfers && fs == saved);
    return 0;
  }
  if (test == "body" || test == "zero" || test == "encode") {
    fail_encode = test == "encode";
    fail_at = test == "zero" ? 1 : 8;
    partial = test == "zero" ? 0 : 19;
    assert(!feed(70 * 320));
    assert(!g_segment.open && !g_segment.frame_samples && !g_segment.encoder && !handles);
    assert(!fs.count(audio+".crc") && !transfers && g_pcm_write_gap_samples);
    auto n = writes;
    assert(feed() && writes == n);
    ticks += 1000; fail_encode = false; fail_at = 0;
    assert(feed() && close_segment() && transfers == 1);
  } else if (test == "full" || test == "keep-close" || test == "keep-remove") {
    fail_at = 1;
    assert(!feed() && !handles && fs.empty());
    ticks += 1000;
    assert(feed());
    auto hour = fs.at(audio);
    if (test == "keep-close") fault = "close";
    if (test == "keep-remove") fault = "remove";
    for (int i = 0; i < 8; ++i) {
      fail_at = writes + 1;
      assert(!idea_open() && handles == 1 && hour == fs.at(audio));
      string mark = g_idea.audio_path;
      assert(fs.count(mark) == (test != "full"));
      assert(fs.count(mark+".wip") == fs.count(mark));
    }
    fault.clear(); fail_at = 0;
    assert(close_segment());
  } else if (test == "idea-gap") {
    // Fail the hour tail 1100ms into a short mark and stop 420ms later.
    g_pcm_time_anchor_sample = 320;
    auto frame = [] {
      ticks += 20;
      g_pcm_time_anchor_epoch_ms = current = slot + kSf32SegmentMs - 9900 + ticks - 10;
      return feed();
    };
    for (int i = 0; i < 440; ++i) assert(frame());
    assert(idea_open());
    for (int i = 0; i < 54; ++i) assert(frame());
    fail_at = writes + 1;
    assert(!frame() && !g_segment.open && g_idea.open && storage_backoff_active());
    for (int i = 0; i < 21; ++i) assert(frame());
    assert(g_pcm_write_gap_samples == 164800 && !fs.count(audio+".crc"));
    assert(idea_close("manual") && !handles && transfers == 1);
    const auto &meta = fs.at(g_idea.start_path);
    assert(meta.find("\"duration_ms\":1080,") != string::npos);
    assert(meta.find("\"rec_gap_ms\":440,") != string::npos);
  } else if (test == "idea") {
    assert(idea_open() && feed());
#ifdef MICBAND_HW_V2
    expect_note(MICBAND_BUZZ_IDEA_ON, "idea-recording-start");
#endif
    string path = g_idea.audio_path;
    ticks += 60001; idea_extend_mark();
    assert(!fs.count(path) && !fs.count(path+".wip") && close_segment());
  } else if (test == "cross" || test == "exit" || test == "broken" || test == "lazy" || test == "resume" ||
             test == "prior" || test == "legacy" || test == "stale") {
    for (unsigned i=0; i<=500; ++i) { assert(feed()); ticks += 20; }
    assert(!g_segment.ogg_pending_body_bytes && !fs.count(audio+".crc"));
    // Power loss after the progress write, no close or second flush.
    cleanup_opus_stream(g_segment); g_segment = {}; handles = 0; g_span_open = false;
    if (test == "broken") fs[audio].append("Og");
    const auto saved = fs.at(audio);
    if (test == "prior") {
      const auto original = fs;
      fail_at = writes + 1;
      assert(!feed() && fs == original && !handles && !transfers);
      return 0;
    }
    if (test == "legacy" || test == "stale") {
      fs.erase(audio+".wip");
      auto &info = fs[audio+".start"];
      assert(info.compare(0, 3, "P2:") == 0);
      info.erase(0, RecordingProof::header);  // Legacy sidecars were plain JSON.
      if (test == "stale") info.replace(info.find("10020"), 5, "10040");
      assert(feed() && close_segment());
      if (test == "stale") {
        assert(fs.at(audio) == saved && !fs.count(audio+".wip") && !fs.count(audio+".crc"));
        assert(fs.count("/micband/1.2.03_001.opus.crc"));
      } else {
        assert(fs.at(audio).size() > saved.size() && fs.count(audio+".crc"));
      }
      assert(!handles);
      return 0;
    }
    if (test == "lazy") {
      bool active = false;
      assert(queue_current_recording(active) && active && saved == fs[audio]);
    } else if (test == "resume") {
      assert(feed() && close_segment() && g_segment.quality_samples == 160640);
      assert(fs[audio].compare(0, saved.size(), saved) == 0);
    } else {
      recording_recovery_tick(slot);
      if (test == "exit") turns = 2;
      micband_recorder_worker(nullptr);
      assert(!g_recovery.reading && reads && !turns);
      assert(transfers == (test == "cross") && scans <= 4 && saved == fs[audio]);
    }
    assert(fs.count(audio+".crc") == (test != "broken" && test != "exit"));
  } else if (test == "old") {
    assert(feed() && close_segment());
    const auto original = fs[audio]; g_next_segment_start_ms = slot;
    assert(feed() && close_segment() && fs[audio] == original);
    assert(fs.count("/micband/1.2.03_001.opus.crc"));
  } else {
    assert(feed(321));
    if (test == "tail") { fail_at = writes+1; partial = 2; }
    else if (test == "start" || test == "wip" || test == "crc") fault = audio+"."+test;
    else fault = test;
    assert(!close_segment(true) && !transfers && fs.count(audio+".wip"));
    auto n = writes;
    (void)close_segment();
    assert(writes == n && closes == 1);
  }
  assert(!handles);
}
'''
cases = 'cap127 cap128 cap-held cap-space boot-silence hole-roll hole hole-sync hole-remap silence clock rotate defer real-failure retry older remap sync-older sync-first idle-first late held unpublished pause before-sync after-sync dual empty-crc empty-bad short-crc wrong-crc stat offline body zero encode full keep-close keep-remove idea idea-gap prior legacy stale cross exit broken lazy resume old tail start wip crc sync close size unlink'.split()
cases.extend(['pause-map', 'pause-clock', 'pause-vad', 'pause-drop', 'pause-skip', 'pause-tail', 'pause-next'])
with tempfile.TemporaryDirectory(prefix='rec-write-') as work:
    binary = Path(work) / 'host'
    compiler = [os.getenv("CXX", "c++"), "-std=c++11", "-O1", "-Wall", "-Wextra", "-Werror", "-I", str(src)]
    header, flags = runpy.run_path(str(src.parent / "tests/test_buzzer_production.py"))["recording_buzzer"](work, compiler)
    if header:
        cases.append("buzzer")
    subprocess.run([*compiler, *flags, "-o", str(binary)],
                   input=header + fixture, text=True, check=True)
    for case in cases:
        subprocess.run([str(binary), case], check=True, timeout=5)
print('PASS', len(cases), 'recording write scenarios')
