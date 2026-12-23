"""Exercise the recorder's real hour selection and wall-clock rollover with delayed PCM."""
import os
from pathlib import Path
import runpy
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()
port = (src / "micband_sf32_platform_port.c").read_text()


def section(start, end, source=app):
    i = source.index(start)
    return source[i:source.index(end, i + len(start))]


def function(start):
    return section(start, "\n}") + "\n}\n"


probe = r'''
#include <cassert>
#include <cstdint>
#include <cstdio>
#include <cstring>
#define fmt snprintf
#define rt_kprintf(...)
constexpr unsigned kMaxPath=128, kOpusFrameSamples=320, kVadPrerollSamples=40000;
constexpr unsigned kOpusMaxPacketBytes=1, kOggBodyCapacity=1, kOggMaxSegments=1;
constexpr uint64_t kSf32SegmentMs=3600000, hour=1704103200000ULL, boundary=hour+kSf32SegmentMs;
constexpr unsigned kSf32MinFreeBytes=24*1024*1024;
const char *kStorageRoot="/micband";
using MicbandSf32File=int;
using OpusEncoder=int;
namespace micband {
constexpr unsigned kSampleRate=16000;
struct RecordingGainResult { int16_t sample; bool limited; };
int sent;
RecordingGainResult applyRecordingGain(int16_t x) {
  if (x) assert(x==++sent);
  return {x, false};
}
}
''' + function("struct SegmentState {") + r''';
SegmentState g_segment{}, g_idea{};
uint64_t wall=boundary+100, g_next_segment_start_ms, g_last_seen_slot_ms=hour;
uint64_t g_pending_clock_segment_start_ms, g_pcm_ring_first_sample_index;
uint64_t g_pcm_time_anchor_sample=2560, g_pcm_time_anchor_epoch_ms=boundary+100;
constexpr unsigned kVad2ConfirmBufFrames=8, kVadFrameSamples=320;
uint64_t g_vad_frame_first_index, g_vad_preroll_first_index, g_vad2_confirm_idx[kVad2ConfirmBufFrames];
unsigned g_pcm_ring_count=2560, g_vad_frame_fill, g_vad_preroll_count, g_vad2_confirm_count;
unsigned g_vad2_confirm_head, g_pcm_ring_dropped, g_pcm_write_gap_samples, g_pcm_sem;
unsigned g_progress_persist_last_ms, g_span_count, closed, written[2];
bool g_span_open, g_idea_toggle_in_progress, g_vad_voiced, g_vad_gate_enabled;
constexpr unsigned kVadMaxSpans=128, kMaxPauseCuts=8;
uint32_t g_span_src_ms[kVadMaxSpans], g_span_dur_ms[kVadMaxSpans], g_pause_tail;
uint64_t g_span_open_base_samples, g_expected_sample;
bool g_recording_ready=true, g_capture_paused;
bool capture_allowed() { return true; } // Already bound for these hour-boundary cases.
uint64_t micband_sf32_clock_epoch_ms() { return wall; }
uint64_t g_pcm_total_input_samples=2560;
uint32_t tick, g_vad2_confirm_mark;
uint32_t micband_sf32_millis() { return tick; }
uint64_t micband_sf32_clock_sample_ms(uint32_t *t) { *t=tick; return wall; }
void pcm_ring_push_sample(int16_t) { ++g_pcm_total_input_samples; }
int16_t g_vad2_confirm_buf[kVad2ConfirmBufFrames][kVadFrameSamples]{};
bool g_vad2_backfill_active=true, g_recording_mark_open;
void rt_enter_critical() {}
void rt_exit_critical() {}
void rt_sem_release(unsigned) {}
void update_display_recording_status(bool=true) {}
void span_begin(uint64_t) {}
void cleanup_opus_stream(SegmentState&) {}
void request_transfer() { assert(false); }
uint64_t g_saved_source_samples, g_last_closed_hour_ms, g_silence_from_ms=hour, g_recorded_slot_ms;
uint32_t g_reported_write_gap;
struct { uint64_t slot; uint32_t bytes, crc; char name[64]; } g_recording_gap;
bool backing_off;
bool storage_backoff_active() { return backing_off; }
void note_write_failure() { assert(backing_off); }
void confirm_recording_gap() { assert(false); }
struct RecordingProof { bool formalize(const char*, const char*) { assert(false); return false; } };
bool restore_current_hour_progress(SegmentState&, bool &skip, bool, unsigned&, bool&, bool retry,
                                   bool&, RecordingProof&) {
  assert(!retry);
  skip=false; return true;
}
bool recording_read_busy() { return false; }
bool publish_verified_progress(const char*, unsigned, unsigned, bool* = nullptr) { assert(false); return false; }
''' + section("typedef enum MicbandSf32PruneOrder", "bool micband_sf32_storage_ensure_free_ex(",
              (src / "micband_sf32_platform.h").read_text()) + r'''
const MicbandSf32PrunePolicy recording_prune_policy = {};
void discard_recording_copy(SegmentState&) { assert(false); }
bool finish_segment(bool, bool) { assert(false); return false; }
bool persist_current_hour_progress(bool) { return true; }
bool select_open_recording_part(uint64_t, char *name, size_t cap, bool, unsigned &errors, unsigned * = nullptr, bool * = nullptr) {
  assert(!errors);
  return snprintf(name, cap, "active.opus") > 0;
}
bool init_opus_stream(SegmentState &s) { static int enc; s.encoder=&enc; return true; }
bool micband_sf32_storage_ensure_free_ex(const char*, unsigned, const MicbandSf32PrunePolicy *) { return true; }
bool micband_sf32_storage_open_recording(const char*, uint32_t bytes, int*) { return !bytes; }
bool micband_sf32_storage_close(int*) { return true; }
void micband_sf32_storage_remove(const char*) { assert(false); }
bool micband_sf32_storage_exists(const char*) { return false; }
int micband_sf32_storage_path_status(const char*) { return 0; }
int micband_sf32_storage_acked_name_status(const char*, const char*) { return 0; }
uint64_t hour_recorded_samples(const SegmentState &);
uint64_t expected_empty;
void emit_empty_hour_file(uint64_t slot, bool observed) {
  assert(observed);
  assert(expected_empty && slot == expected_empty);
  expected_empty = 0;
}
using opus_int32=int;
constexpr unsigned kOpusGranuleRate=48000;
int opus_encode(OpusEncoder*,const int16_t*,int,uint8_t*,int) { return 1; }
void record_segment_quality(SegmentState&,int16_t,bool) {}
bool write_ogg_packet(SegmentState &s,const uint8_t *data,unsigned,int64_t,bool,bool) {
  assert(data==g_segment.opus_packet);
  if (&s==&g_idea) return true;
  assert(s.start_ts==hour || s.start_ts==boundary);
  written[s.start_ts==boundary]+=s.frame_samples;
  return true;
}
''' + function("bool encode_current_frame(SegmentState &s, bool eos) {") + r'''
bool close_segment(bool=false, bool * = nullptr) {
  encode_current_frame(g_segment,true);
  g_next_segment_start_ms=g_segment.end_ts;
  g_segment.open=false;
  ++closed;
  return true;
}
constexpr uint64_t kLocalTimezoneOffsetMs=0;
'''
probe += section("struct LocalDateTime {", "void make_idea_paths(")
probe += function("bool valid_epoch_ms(uint64_t epoch_ms) {")
probe += function("uint32_t duration_ms_for_samples(uint64_t samples) {")
probe += function("void reset_frame(SegmentState &s) {")
probe += section("struct CaptureAnchor {", "bool close_segment(")
probe += function("bool rotate_segment() {")
probe += section("void queue_segment_reschedule_after_clock_sync(", "void persist_vad_config(")
probe += function("uint64_t hour_encoded_samples(const SegmentState &s) {")
probe += function("uint64_t hour_recorded_samples(const SegmentState &s) {")
probe += function("void vad_hour_tick(void) {")
probe += function("void pcm_ring_update_time_anchor(") + function("void on_pcm(")
probe += function("void pcm_ring_inject_gap_ms(")
probe += function("bool vad2_confirm_push(") + function("bool vad2_backfill_step(")
probe += function("bool vad2_confirm_flush_append(")
probe += r'''
constexpr unsigned kRecorderDrainSamples=2560;
bool drain_pcm_ring(unsigned) { assert(!g_pcm_ring_count); return false; }
void idea_publish_display(bool) {}
void idea_extend_mark() {}
bool idea_take_toggle_request() { g_idea_toggle_in_progress=true; return true; }
void idea_finish_toggle_request() { g_idea_toggle_in_progress=false; }
void idea_open() { assert(open_segment()); g_idea.open=g_recording_mark_open=true; }
void idea_close(const char*) { g_idea.open=g_recording_mark_open=false; }
''' + function("static void idea_process_toggle_request(") + r'''

// Keep the real platform clock separate from the adjustable recorder clock above.
namespace rtc {
using rt_uint32_t = uint32_t;
using rt_base_t = int;
using rt_device_t = const char *;
enum { RT_EOK, RT_DEVICE_CTRL_RTC_GET_TIME };
#define LOG_I(...)
constexpr uint64_t start = hour + 23000;
uint32_t now = UINT32_MAX - 1, reads;
rt_base_t rt_hw_interrupt_disable() { return 0; }
void rt_hw_interrupt_enable(rt_base_t) {}
uint32_t rt_tick_get_millisecond() { return now; }
rt_device_t rt_device_find(const char *name) { return name; }
int rt_device_control(rt_device_t dev, int op, uint32_t *seconds) {
  assert(!strcmp(dev, "rtc") && op == RT_DEVICE_CTRL_RTC_GET_TIME);
  ++reads;
  *seconds = start / 1000;
  return RT_EOK;
}
'''
probe += "\n".join(line for line in port.splitlines() if line.startswith((
    "#define MICBAND_MIN_VALID_EPOCH_MS ", "#define MICBAND_MAX_VALID_EPOCH_MS ",
    "static uint64_t g_epoch_base_ms;", "static uint32_t g_epoch_base_tick_ms;"))) + "\n"
probe += section("static bool micband_sf32_rtc_get_epoch_ms(", "static bool micband_sf32_rtc_set_epoch_ms(", port)
probe += section("uint64_t micband_sf32_clock_sample_ms(", "bool micband_sf32_clock_set_epoch_ms(", port)
probe += r'''
}  // namespace rtc
int main(int argc, char **argv) {
#ifdef MICBAND_HW_V2
  assert(micband_sf32_buzzer_init() && micband_sf32_buzzer_set_level(MICBAND_BUZZER_ON));
#endif
  assert(rtc::micband_sf32_clock_epoch_ms() == rtc::start && rtc::reads == 1);
  rtc::now += 5;
  uint32_t sampled = 0;
  assert(rtc::micband_sf32_clock_sample_ms(&sampled) == rtc::start + 5);
  assert(sampled == rtc::now && rtc::reads == 1);
  int16_t samples[2560]{};
  if (argc == 2 && !strcmp(argv[1],"part")) {
    g_pcm_ring_count = 0;
    g_vad_gate_enabled = true;
    // The base name is free. A later closed hour predates the clock rollback.
    g_last_closed_hour_ms = boundary + kSf32SegmentMs;
    g_segment.start_ts = hour;
    g_segment.hour_base_samples = 160320;
    vad_hour_tick();
    assert(g_last_seen_slot_ms == boundary);
    expected_empty = boundary;
    wall += kSf32SegmentMs;
    vad_hour_tick();
    assert(!expected_empty);
    return 0;
  }
  if (argc == 2 && !strcmp(argv[1],"loss")) {
    g_pcm_ring_count = 0;
    g_vad_gate_enabled = true;
    g_recording_gap.slot = hour;
    backing_off = true;
    g_pcm_time_anchor_epoch_ms = boundary + 9;
    g_pcm_time_anchor_sample = 320;
    assert(!append_samples_at(samples,320,0) && g_pcm_write_gap_samples == 320);
    vad_hour_tick();
    assert(g_last_seen_slot_ms == boundary);
    wall += kSf32SegmentMs;
    backing_off = false;
    vad_hour_tick();
    expected_empty = boundary + kSf32SegmentMs;
    wall += kSf32SegmentMs;
    vad_hour_tick();
    assert(!expected_empty);
    return 0;
  }
  if (argc > 2) {
    // A dispatched click opens on the queued capture hour. The next click
    // still drains the wrapped FIFO to the hour files and the same short copy.
    g_pcm_ring_count=0;
    g_vad2_confirm_head=kVad2ConfirmBufFrames-2;
    for (int i=0; i<3; ++i) {
      samples[0]=i+1;
      assert(vad2_confirm_push(samples,304+i*320));
    }
    idea_process_toggle_request();
    assert(g_idea.open && g_segment.start_ts==hour && !micband::sent);
    idea_process_toggle_request();
    assert(!g_idea.open && !g_idea_toggle_in_progress && !g_vad2_confirm_count);
#ifdef MICBAND_HW_V2
    expect_note(MICBAND_BUZZ_IDEA_OFF, "idea-recording-stop");
#endif
    assert(written[0]==640 && written[1]==320 && micband::sent==3);
    assert(g_idea.source_samples==960 && !g_pcm_write_gap_samples);
    return 0;
  }
  if (argc > 1) {
    // A pause divides one VAD frame. Both halves keep their actual hour.
    g_pcm_ring_count=0;
    const uint64_t first=g_pcm_total_input_samples;
    wall=boundary-10;
    on_pcm(samples,160,nullptr);
    pcm_ring_inject_gap_ms(500);
    wall+=530; tick+=530;
    on_pcm(samples,160,nullptr);
    assert(append_samples_at(samples,320,first));
    assert(closed==1 && written[0]==160 && g_segment.frame_samples==160);

    // Roll back with old pre-roll. Eviction alone must release the old name.
    g_vad_preroll_first_index=first+160;
    g_vad_preroll_count=160;
    wall-=kSf32SegmentMs;
    queue_segment_reschedule_after_clock_sync(wall);
    assert(apply_pending_clock_segment_reschedule());
    vad_hour_tick();
    assert(g_segment.open && closed==1);
    wall+=20; tick+=20;
    on_pcm(samples,320,nullptr);
    g_vad_preroll_first_index+=160;
    vad_hour_tick(); vad_hour_tick();
    assert(!g_segment.open && closed==2 && written[1]==160);

    // The second interval still covers the earlier hour, even if the first does not.
    g_vad_preroll_first_index=first+160;
    g_vad_preroll_count=480;
    g_vad_gate_enabled=true;
    wall=boundary+100; tick+=60;
    on_pcm(samples,960,nullptr);
    vad_hour_tick();
    assert(g_last_seen_slot_ms==hour);
    return 0;
  }
  queue_segment_reschedule_after_clock_sync(boundary);
  assert(apply_pending_clock_segment_reschedule());
  assert(append_samples_at(samples, 320, 0));
  assert(g_segment.open && g_segment.start_ts==hour);
  g_pcm_ring_first_sample_index=320;
  g_pcm_ring_count-=320;
  vad_hour_tick();
  assert(!closed);
  g_vad2_confirm_count=1;
  g_vad2_confirm_idx[0]=320;
  g_pcm_ring_count=0;
  vad_hour_tick();
  assert(!closed);
  g_vad2_confirm_count=0;
  assert(append_samples_at(samples+320, 2240, 320));
  assert(closed==1 && written[0]==944);
  assert(written[1]+g_segment.frame_samples==1616);

  close_segment();

  // A full rolling pre-roll plus 10 ms in the next frame is still live at the hour.
  g_vad_gate_enabled=true;
  g_vad_preroll_first_index=g_pcm_total_input_samples;
  g_vad_preroll_count=kVadPrerollSamples;
  for (unsigned i=1; i<=251; ++i) {
    tick=i*10;
    wall=boundary-2501+tick;
    on_pcm(samples,160,nullptr);
  }
  g_vad_frame_fill=160;
  g_vad_frame_first_index=g_pcm_total_input_samples-160;
  vad_hour_tick();
  assert(g_last_seen_slot_ms==hour);

  // One real jump followed by repeated same-track updates must keep the old clock.
  wall+=kSf32SegmentMs;
  for (unsigned i=0; i<12; ++i) {
    wall+=10; tick+=10;
    queue_segment_reschedule_after_clock_sync(wall);
    on_pcm(samples,160,nullptr);
  }
  assert(apply_pending_clock_segment_reschedule());
  assert(append_samples_at(samples,320,g_vad_preroll_first_index));
  assert(g_segment.start_ts==hour && written[0]==1264);
}
'''
with tempfile.TemporaryDirectory() as folder:
    exe = Path(folder) / "hour"
    compiler = [os.getenv("CXX", "c++"), "-std=c++17", "-I", str(src)]
    header, flags = runpy.run_path(str(src.parent / "tests/test_buzzer_production.py"))["recording_buzzer"](folder, compiler)
    subprocess.run([*compiler, *flags, "-o", exe],
                   input=header + probe, text=True, check=True, timeout=30)
    subprocess.run([exe], check=True, timeout=5)
    subprocess.run([exe, "boundaries"], check=True, timeout=5)
    subprocess.run([exe, "boundaries", "note"], check=True, timeout=5)
    subprocess.run([exe, "loss"], check=True, timeout=5)
    subprocess.run([exe, "part"], check=True, timeout=5)
