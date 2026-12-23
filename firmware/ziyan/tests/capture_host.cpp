// Compile the real app and audio port. Drive thread entry points at deterministic boundaries.
#include <cassert>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <map>
#include <set>
#include <string>
#include "micband_sf32_platform.h"

using rt_tick_t = uint32_t;
struct Thread { const char *name; };
using rt_thread_t = Thread *;
constexpr int RT_NAME_MAX = 12;
constexpr int RT_CONSOLEBUF_SIZE = 256;
using rt_sem_t = const char *;
using rt_device_t = const char *;
using rt_err_t = int;
using rt_base_t = int;
using rt_size_t = size_t;
#define RT_NULL nullptr
#define LOG_E(...) ((void)0)
#define LOG_I(...) ((void)0)
#define L2_RET_BSS_SECT(name)
enum { RT_EOK, RT_IPC_FLAG_FIFO, RT_IPC_FLAG_PRIO, RT_WAITING_FOREVER = -1 };
static uint32_t clock_ms = 100;
static unsigned opens, starts, reads, closes;
static std::set<std::string> devices, streaming;
static bool stop_fault;
static void (*on_start)();
static bool key_wait_timeout;
static int frame_budget, vad_budget;
static void wake_audio();
struct Yield {};
struct rt_mutex { bool taken; };
static rt_mutex audio_mutex, *g_audio_lock = &audio_mutex;
int rt_mutex_take(rt_mutex *m, int timeout) {
  if (key_wait_timeout && m->taken) {
    assert(m == g_audio_lock && timeout > 0);
    clock_ms += timeout;
    return -1;
  }
  assert(!m->taken);
  m->taken = true;
  return RT_EOK;
}
int rt_mutex_release(rt_mutex *m) { assert(m->taken); m->taken = false; return RT_EOK; }
void rt_scheduler_sethook(void (*)(rt_thread_t, rt_thread_t)) {}
void rt_kprintf(const char *, ...) {}
void rt_enter_critical() {}
void rt_exit_critical() {}
int rt_hw_interrupt_disable() { return 0; }
void rt_hw_interrupt_enable(int) {}
uint32_t rt_tick_from_millisecond(uint32_t ms) { return ms; }
uint32_t rt_tick_get_millisecond() { return clock_ms; }
rt_tick_t rt_tick_get() { return clock_ms; }
void rt_thread_mdelay(uint32_t ms) { clock_ms += ms; }
rt_thread_t rt_thread_create(const char *name, void (*)(void *), void *, int, int, int) { static Thread t{name}; return &t; }
int rt_thread_startup(rt_thread_t) { return RT_EOK; }
rt_sem_t rt_sem_create(const char *name, int, int) { return name; }
int rt_thread_delete(rt_thread_t) { return RT_EOK; }
int rt_sem_release(rt_sem_t sem) {
  if (!strcmp(sem, "mbaud")) wake_audio();
  return RT_EOK;
}
int rt_sem_delete(rt_sem_t) { return RT_EOK; }
int rt_sem_take(rt_sem_t sem, int) {
  if (!strcmp(sem, "mbv2") && vad_budget) { --vad_budget; return RT_EOK; }
  if (strcmp(sem, "mbaud") || !frame_budget) throw Yield{};
  --frame_budget;
  return RT_EOK;
}
enum { RT_DEVICE_FLAG_RDONLY, RT_DEVICE_FLAG_WRONLY, RT_DEVICE_FLAG_RDWR,
       AUDIO_TYPE_INPUT, AUDIO_DSP_PARAM, AUDIO_CTL_CONFIGURE, AUDIO_CTL_SETVOLUME,
       AUDIO_CTL_SETINPUT, AUDIO_STREAM_RECORD, AUDIO_CTL_START, AUDIO_CTL_STOP,
       AUDPRC_RX_FROM_CODEC, HAL_AUDCODEC_ADC_CH0 = 0, HAL_AUDPRC_RX_CH0 = 0 };
struct rt_audio_caps {
  int main_type, sub_type;
  struct { struct { int channels, samplerate, samplefmt; } config; } udata;
};
rt_device_t rt_device_find(const char *name) { return name; }
int rt_device_open(rt_device_t device, int) {
  ++opens;
  assert(devices.insert(device).second);
  return RT_EOK;
}
int rt_device_control(rt_device_t device, int op, void *) {
  if (op == AUDIO_CTL_START) {
    assert(devices.count(device));
    streaming.insert(device);
    ++starts;
    if (on_start) on_start();
  } else if (op == AUDIO_CTL_STOP) {
    if (stop_fault) return -1;
    streaming.erase(device);
  }
  return RT_EOK;
}
void rt_device_set_rx_indicate(rt_device_t, rt_err_t (*)(rt_device_t, rt_size_t)) {}
int rt_device_close(rt_device_t device) {
  assert(!streaming.count(device));
  ++closes;
  assert(devices.erase(device));
  return RT_EOK;
}
size_t rt_device_read(rt_device_t device, int, void *out, size_t size) {
  ++reads;
  assert(streaming.count(device));
  memset(out, 0x31, size);
  return size;
}
int g_adc_volume;
void micband_audio_pll_apply() {}
void micband_audio_adc2_apply() {}
#include "audio.inc"
static void wake_audio() { if (!g_audio.running) micband_audio_thread(nullptr); }

struct VadInst {};
int WebRtcVad_Create(VadInst **p) { static VadInst v; *p = &v; return 0; }
int WebRtcVad_Init(VadInst *) { return 0; }
int WebRtcVad_set_mode(VadInst *, int) { return 0; }
int WebRtcVad_ValidRateAndFrameLength(int, size_t) { return 0; }
int WebRtcVad_Process(VadInst *, int, const int16_t *, size_t) { return 0; }
void WebRtcVad_Free(VadInst *) {}
#include "app.inc"
#include "token.inc"

// A fake card with one previously committed recording. Unknown operations fail closed.
using std::string;
const char history[] = "/micband/20261222_100000.opus";
static std::map<string, string> files{{history, "previous recording"}};
static bool fail_write, fail_notify, fail_unlink, fail_commit, fail_pending;
static bool fail_read, fail_status, usb, full;
enum class ResetAtCommit { None, BeforeRemove, AfterRemove };
static ResetAtCommit reset_at = ResetAtCommit::None;
static MicbandSf32BleStatus link_state{};
static uint32_t presented;
struct Reader { string bytes; size_t pos; };
bool micband_sf32_storage_mount(const char *) { return true; }
bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *f) {
  if (fail_read && !strcmp(path, kPairTokenPath)) return false;
  if (!files.count(path)) return false;
  f->impl = new Reader{files.at(path), 0};
  return true;
}
int32_t micband_sf32_storage_read(MicbandSf32File *f, void *data, size_t len) {
  auto &reader = *static_cast<Reader *>(f->impl);
  size_t n = reader.bytes.copy(static_cast<char *>(data), len, reader.pos);
  reader.pos += n;
  return n;
}
bool micband_sf32_storage_close(MicbandSf32File *f) {
  delete static_cast<Reader *>(f->impl);
  f->impl = nullptr;
  return true;
}
bool micband_sf32_storage_remove(const char *path) {
  assert(strcmp(path, history));
  if (fail_commit && !strcmp(path, kPairPendingPath)) return false;
  if (fail_unlink && !strcmp(path, kPairTokenPath)) return false;
  if (reset_at != ResetAtCommit::None && !strcmp(path, kPairPendingPath)) {
    // The key worker may run either side of unlink, before pairing publishes to RAM.
    const auto at = reset_at;
    reset_at = ResetAtCommit::None;
    if (at == ResetAtCommit::BeforeRemove) pair_reset_request_handler();
    const bool removed = files.erase(path);
    if (at == ResetAtCommit::AfterRemove) pair_reset_request_handler();
    return removed;
  }
  return files.erase(path);
}
bool micband_sf32_storage_exists(const char *path) { return files.count(path); }
int micband_sf32_storage_path_status(const char *path) {
  if (fail_status && !strcmp(path, kPairTokenPath)) return -1;
  return files.count(path);
}
int micband_sf32_storage_path_size(const char *path, uint32_t *size) {
  if (!files.count(path)) return 0;
  if (size) *size = files.at(path).size();
  return 1;
}
bool micband_sf32_storage_write_text(const char *path, const char *text) {
  if (fail_pending && !strcmp(path, kPairPendingPath)) return false;
  if (fail_write && !strcmp(path, kPairTokenPath)) return false;
  if (!strcmp(path, kPairTokenPath)) assert(!g_audio.running && !capture_allowed());
  files[path] = text;
  return true;
}
bool micband_sf32_storage_open_write(const char *, MicbandSf32File *) { return false; }
bool micband_sf32_storage_write(MicbandSf32File *, const void *, size_t) { return false; }
bool micband_sf32_storage_seek(MicbandSf32File *, uint32_t) { return false; }
bool micband_sf32_storage_sync(MicbandSf32File *) { return false; }
bool micband_sf32_storage_mark_acked(const char *) { return false; }
int micband_sf32_storage_acked_name_status(const char *, const char *) { return 0; }
bool micband_sf32_storage_next_recording_mark(const char *, uint64_t *, uint64_t *) { return false; }
bool micband_sf32_storage_get_info(const char *, const char *, MicbandSf32StorageInfo *) { return false; }
bool micband_sf32_storage_clear_recordings(const char *, uint32_t, bool (*)(uint32_t),
                                           MicbandSf32StorageClearResult *) { abort(); }
bool micband_sf32_storage_open_recording(const char *, uint32_t, MicbandSf32File *) { abort(); }
MicbandSf32PublishResult micband_sf32_storage_publish_recording(const char *, uint32_t, uint32_t) { abort(); }
bool micband_sf32_storage_finish_recording_publication(const char *, uint32_t, uint32_t) { abort(); }
bool micband_sf32_storage_ensure_free_ex(const char *, uint32_t, const MicbandSf32PrunePolicy *) { return true; }
int micband_sf32_storage_space_status(const char *, uint32_t) { return 1; }
int micband_sf32_storage_next_recording_wip(const char *, const char *, char *, size_t) { return 0; }
MicbandSf32AudioScanResult micband_sf32_storage_scan_pending_audio(
    const char *, const char *, const char *, MicbandSf32FileSkipCallback, void *,
    MicbandSf32FileInfo *) { return MICBAND_SF32_AUDIO_EMPTY; }

extern "C" void drv_reboot() { abort(); }
extern "C" int micband_dfu_install_task_active() { return 0; }
int opus_encode(OpusEncoder *, const int16_t *, int, unsigned char *, opus_int32) { abort(); }
OpusEncoder *opus_encoder_create(opus_int32, int, int, int *) { abort(); }
int opus_encoder_ctl(OpusEncoder *, int, ...) { abort(); }
void opus_encoder_destroy(OpusEncoder *) { abort(); }
void micband_vad2_reset() {}
bool micband_vad2_setup() { return true; }
float micband_vad2_feed_20ms(const int16_t *) { return 0; }
void micband_sf32_idle_wfi_setup() {}
bool micband_sf32_power_orderly_shutdown_in_progress() { return false; }
void micband_sf32_power_shutdown() { abort(); }
void micband_sf32_power_shutdown_rewake(uint32_t) { abort(); }
bool micband_sf32_power_vbus_present() { return usb; }
bool micband_sf32_power_charge_full() { return full; }
void micband_sf32_dvfs_request(bool) {}
uint32_t micband_sf32_millis() { return clock_ms; }
uint64_t micband_sf32_clock_epoch_ms() { return 1797958800000ULL + clock_ms; }
uint64_t micband_sf32_clock_sample_ms(uint32_t *sample) {
  if (sample) *sample = clock_ms;
  return micband_sf32_clock_epoch_ms();
}
bool micband_sf32_clock_set_epoch_ms(uint64_t) { return true; }
bool micband_auth_serial_trusted() { return false; }
bool micband_auth_random_bytes(uint8_t *p, size_t n) { memset(p, 0x42, n); return true; }
void micband_sf32_ble_get_status(MicbandSf32BleStatus *state) { *state = link_state; }
bool micband_sf32_ble_is_connected() { return link_state.connected; }
size_t micband_sf32_ble_payload_max() { return 244; }
void micband_sf32_ble_clear_bonds() {}
void micband_sf32_ble_recover_after_pair_reset() {}
bool micband_sf32_ble_pair_reset_ready() { return true; }
void micband_sf32_ble_set_link_profile(uint32_t, bool) {}
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify(const uint8_t *, size_t) {
  return MICBAND_SF32_BLE_NOTIFY_OK;
}
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify_generation(
    const uint8_t *data, size_t size, uint32_t generation) {
  if (string(reinterpret_cast<const char *>(data), size).find("\"token\"") != string::npos) {
    assert(files.count(kPairTokenPath) && files.count(kPairPendingPath));
    assert(!capture_allowed() && !g_audio.running);
  }
  return fail_notify || generation != link_state.conn_generation
      ? MICBAND_SF32_BLE_NOTIFY_ERROR : MICBAND_SF32_BLE_NOTIFY_OK;
}
void micband_sf32_display_update_recording(const MicbandSf32RecordingStatus *) {}
void micband_sf32_display_set_bound_connection(bool) {}
static bool reset_during_prompt;
void micband_sf32_display_set_pairing_code(const char *code) {
  presented = code ? clock_ms : 0;
  if (reset_during_prompt && code && !strcmp(code, "Click once")) {
    reset_during_prompt = false;
    PairFileTransaction busy;
    assert(busy.acquired);
    pair_reset_request_handler();
  }
}
uint32_t micband_sf32_display_pairing_presented_at_ms(const char *) { return presented; }
void micband_sf32_display_kick() {}
void micband_sf32_display_show_pairable_id() {}
bool micband_sf32_display_hide_pairable_id() { return false; }
static unsigned repair_notices;
void check_repair_notice() {
  // The physical acknowledgement must not precede the stop or its durable veto.
  assert(!capture_allowed() && !g_recording_ready && !g_audio.running);
  assert(streaming.empty() && devices.empty());
  assert(!files.count(kPairTokenPath));
  ++repair_notices;
}
void micband_sf32_display_show_repair_notice() { check_repair_notice(); }
void micband_sf32_display_resume_after_ota() {}
void micband_sf32_power_key_set_click_handler(void (*)(void)) {}
uint32_t micband_sf32_power_key_last_single_click_ms() { return clock_ms; }
bool micband_sf32_power_key_single_press_ms(uint32_t *ms) { *ms = clock_ms - 1; return true; }

#ifdef MICBAND_HW_V2
bool micband_sf32_buzzer_init() { return true; }
bool micband_sf32_buzzer_set_level(uint8_t) { return true; }
uint8_t micband_sf32_buzzer_level() { return 1; }
void micband_sf32_buzzer_play_tagged(MicbandBuzzPattern pattern, const char *) {
  if (pattern == MICBAND_BUZZ_REPAIR) check_repair_notice();
}
void micband_sf32_buzzer_play_blocking_tagged(MicbandBuzzPattern, const char *) {}
bool micband_sf32_power_v2_plug_poll_marker_store(uint32_t) { abort(); }
uint32_t micband_sf32_power_v2_plug_poll_ms() { abort(); }
#endif

void feed_audio() {
  frame_budget = 1;
  try { micband_audio_thread(nullptr); } catch (Yield &) {}
}

// Let a production worker run until its next blocking wait.
void worker_step() {
  try { micband_recorder_worker(nullptr); } catch (Yield &) {}
}
void reset_step() {
  vad_budget = 1;
  try { micband_vad2_worker(nullptr); } catch (Yield &) {}
  assert(!g_vad2_reset_pending);
}
void connect_phone() {
  ++link_state.conn_generation;
  link_state.mtu = 247;
  link_state.connected = link_state.notify_enabled = true;
  sync_auth_connection_lifecycle();
}
void disconnect_phone() {
  link_state.connected = link_state.notify_enabled = false;
  sync_auth_connection_lifecycle();
  assert(!g_auth_session_ok);
}

#ifdef MICBAND_HW_V2
constexpr unsigned inputs = 1;
#else
constexpr unsigned inputs = 2;
#endif
#ifdef TEST_CODE_PAIRING
const char begin_pair[] = R"({"request_id":"12345678-1234-1234-1234-123456789abc"})";
const char cancel_pair[] = R"({"request_id":"12345678-1234-1234-1234-123456789abc","method":"code"})";
#else
const char begin_pair[] = R"({"request_id":"12345678-1234-1234-1234-123456789abc","method":"button_confirm"})";
const char cancel_pair[] = R"({"request_id":"12345678-1234-1234-1234-123456789abc","method":"button_confirm"})";
#endif

void begin() {
  clock_ms += 500;
  handle_pair_begin(begin_pair);
#ifdef TEST_CODE_PAIRING
  assert(strlen(g_pair_code) == 6);
#else
  poll_button_pairing();
  assert(g_button_pairing.active);
#ifndef MICBAND_HW_V2
  assert(g_button_pairing.ready_sent);
#endif
#endif
}
void confirm() {
  clock_ms += 500;
#ifdef TEST_CODE_PAIRING
  const string command = string("{\"code\":\"") + g_pair_code + "\"}";
  handle_pair_commit(command.c_str());
#else
  power_key_single_click_handler();
  poll_button_pairing();
#endif
}
void assert_closed() {
  assert(!g_recording_ready && !g_audio.running && devices.empty() && streaming.empty());
  for (auto sample : g_audio.read_buf) assert(sample == 0);
  assert(!g_idea_toggle_requested && !g_recording_mark_open);
  assert(opens == closes);
  assert(!g_pcm_ring_count && !g_vad_frame_fill && !g_vad_preroll_count && !g_vad2_confirm_count);
  assert(files.at(history) == "previous recording");
}
void exercise_closed() {
  const unsigned old_reads = reads, old_opens = opens, old_starts = starts;
  for (int mode : {0, 1, 2}) {
    usb = mode != 0;
    full = mode == 2;
    clock_ms += 1000000;
    power_key_single_click_handler();
    listen_tier_tick(clock_ms, link_profile_tick(clock_ms));
    worker_step();
    assert_closed();
    // Simulate delayed PCM from the previous generation and a stale resume.
    const int16_t late[2] = {42, 43};
    on_pcm(late, 2, nullptr);
    micband_sf32_app_on_pcm_samples(late, 2);
    assert(!micband_sf32_audio_resume());
    assert(!micband_sf32_audio_start(micband::kSampleRate, 1, on_pcm, nullptr));
    feed_audio();
    assert_closed();
    assert(opens == old_opens && starts == old_starts && reads == old_reads);
  }
}
void expect_audio(unsigned streams) {
  worker_step();
  assert(g_recording_ready && g_audio.running && capture_allowed());
  assert(files.count(kPairTokenPath) && !files.count(kPairPendingPath));
  assert(opens == streams * inputs && starts == opens);
#ifdef MICBAND_HW_V2
  assert(devices == std::set<string>{"pdm1"});
#else
  assert(devices.size() == 2 && devices.count("audcodec") && devices.count("audprc"));
#endif
  const auto before = reads;
  feed_audio();
  assert(reads == before + 1 && g_pcm_ring_count == MICBAND_AUDIO_READ_SAMPLES);
}
void revoke(bool physical) {
  int16_t samples[kVadFrameSamples] = {1};
  vad_preroll_push(samples, 20, 0);
  assert(vad2_confirm_push(samples, 0));
  g_vad_frame_fill = 12;
  g_idea_toggle_requested = true;
  assert(g_pcm_ring_count && g_vad2_confirm_count && g_vad_preroll_count);
  if (physical) {
    const unsigned notices = repair_notices;
    {
      PairFileTransaction busy;
      assert(busy.acquired);
      pair_reset_request_handler();
      assert(!g_audio.running && streaming.empty() && devices.empty());
      assert(repair_notices == notices && files.count(kPairPendingPath));
      poll_recovery_gesture();
      assert(g_pair_reset_requested && files.count(kPairTokenPath));
    }
    assert(!capture_allowed());
    const auto before = reads;
    feed_audio();
    assert(before == reads);
    poll_recovery_gesture();
    assert(repair_notices == notices + 1);
    assert(pair_reset_allows_pairing());
  } else {
    {
      PairFileTransaction busy;
      assert(busy.acquired);
      handle_unpair();
      assert(files.count(kPairTokenPath) && g_auth_token_valid);
    }
    handle_unpair();
  }
  assert(!g_audio.running && devices.empty() && !g_recording_ready);
  assert(!micband_sf32_audio_resume());
  worker_step();
  reset_step();
  assert_closed();
  exercise_closed();
}

// The runner starts a fresh process with only the simulated card contents.
// No global flags, pending callbacks, or pre-seeded binding survive the restart.
void restart_from_card(bool paired) {
  files.clear();
  string path, data;
  while (std::cin >> std::quoted(path) >> std::quoted(data)) files[path] = data;
  assert(files.at(history) == "previous recording");
  assert(!link_state.connected && start_recording_pipeline());
  if (paired) {
    expect_audio(1);
  } else {
    exercise_closed();
    assert(!opens && !starts && !reads);
  }
}

void save_card() {
  assert(files.at(history) == "previous recording");
  for (const auto &f : files) std::cout << std::quoted(f.first) << ' ' << std::quoted(f.second) << '\n';
}

void repair_then_restart(const string &scenario) {
  if (scenario == "repair-start" || scenario == "repair-resume") {
    const bool resume = scenario == "repair-resume";
    if (resume) {
      expect_audio(1);
      assert(micband_sf32_audio_pause() && streaming.empty());
    }
    // Stall the first START while the key worker times out waiting for its lock.
    const auto previous = starts;
    on_start = [] {
      on_start = nullptr;
      key_wait_timeout = true;
      pair_reset_request_handler();
      key_wait_timeout = false;
    };
    const bool ok = resume ? micband_sf32_audio_resume() :
        micband_sf32_audio_start(micband::kSampleRate, 1, on_pcm, nullptr);
    assert(!on_start && !ok && !capture_allowed() && !g_recording_ready);
    assert(!repair_notices && streaming.empty() && starts == previous + 1);
    return save_card();
  }
  expect_audio(1);
  connect_phone();
  const unsigned before = reads;
  const auto samples = g_pcm_ring_count;
  if (scenario == "repair-busy") {
    PairFileTransaction busy;
    assert(busy.acquired);
    pair_reset_request_handler();
    assert(!repair_notices && !capture_allowed() && !g_audio.running);
    assert(devices.empty() && streaming.empty());
    assert(files.count(kPairTokenPath) && files.count(kPairPendingPath));
    return save_card();
  }
  if (scenario == "repair-stop-error") {
    stop_fault = true;
    pair_reset_request_handler();
    assert(!repair_notices && !capture_allowed() && !g_audio.running);
    assert(!devices.empty() && !micband_sf32_audio_resume());
    feed_audio();
    assert(before == reads && files.count(kPairPendingPath));
    return save_card();
  }
  fail_unlink = scenario == "repair-unlink-error" || scenario == "repair-readonly";
  fail_pending = scenario == "repair-marker-error" || scenario == "repair-readonly";
  pair_reset_request_handler();
  assert(!capture_allowed() && !g_recording_ready && !g_audio.running);
  assert(streaming.empty() && devices.empty());
  const int16_t late[] = {14, 8};
  on_pcm(late, 2, nullptr);
  micband_sf32_app_on_pcm_samples(late, 2);
  assert(g_pcm_ring_count == samples && reads == before);
  assert(repair_notices == (fail_unlink ? 0u : 1u));
  if (scenario == "repair-immediate" || scenario == "repair-marker-error") return save_card();
  poll_recovery_gesture();
  assert(repair_notices == (fail_unlink ? 0u : 1u));
  worker_step();
  reset_step();
  exercise_closed();
  // When neither a marker nor deletion was possible, only this boot can be verified.
  if (scenario == "repair-readonly") return;
  if (fail_unlink) {
    assert(files.count(kPairPendingPath) && files.count(kPairTokenPath));
    return save_card();
  }
  assert(pair_reset_allows_pairing() && !files.count(kPairTokenPath));
  disconnect_phone();
  connect_phone();
  begin();
  if (scenario == "repair-cancel") {
    handle_pair_cancel(cancel_pair);
    assert(!g_button_pairing.active && !g_pair_code[0]);
  } else if (scenario == "repair-disconnect") {
    disconnect_phone();
  } else if (scenario == "repair-timeout") {
    clock_ms += 360001;
    poll_auth_lifecycle();
    poll_button_pairing();
    assert(!g_button_pairing.active && !g_pair_code[0]);
  } else {
    fail_write = scenario == "repair-write-error";
    fail_commit = scenario == "repair-commit-error";
    fail_notify = scenario == "repair-notify-error";
    assert(fail_write || fail_commit || fail_notify || scenario == "repair-success");
    confirm();
  }
  if (scenario == "repair-success") {
    expect_audio(2);
    disconnect_phone();
    expect_audio(2);
  } else {
    exercise_closed();
  }
  save_card();
}

int main(int argc, char **argv) {
  assert(string(MICBAND_FW_VERSION) == TEST_EXPECTED_VERSION);
  assert(argc == 2);
  const string scenario = argv[1];
  if (scenario == "restart-paired" || scenario == "restart-closed") {
    restart_from_card(scenario == "restart-paired");
    return 0;
  }
  fail_read = scenario == "read-error";
  fail_status = scenario == "status-error";
  fail_pending = scenario == "pending-error";
  fail_commit = scenario == "commit-error";
  const bool interrupt = scenario == "reset-before-commit" || scenario == "reset-after-commit";
  if (scenario != "unbound" && scenario != "reset-during-prompt" &&
      !interrupt && !fail_pending && !fail_commit)
    files[kPairTokenPath] = string(32, 'a');
  if (scenario == "pending") files[kPairPendingPath] = "";
  if (scenario == "invalid") files[kPairTokenPath] = string(32, 'x');
  if (scenario == "malformed") files[kPairTokenPath] += "bad";
  if (scenario == "short") files[kPairTokenPath].resize(31);
  usb = full = true;
  if (scenario == "reset-before-mount" || scenario == "reset-before-mount-readonly") {
    assert(!g_storage_ready && files.count(kPairTokenPath));
    pair_reset_request_handler();
    poll_recovery_gesture();
    assert(!repair_notices && !capture_allowed());
    assert(start_recording_pipeline());
    exercise_closed();
    assert(!repair_notices && !opens && !starts && !reads);
    if (scenario == "reset-before-mount-readonly") {
      fail_pending = fail_unlink = true;
      poll_recovery_gesture();
      auth_load_token();
      assert(!repair_notices && g_auth_token_valid && !capture_allowed());
      exercise_closed();
      fail_pending = fail_unlink = false;
      pair_reset_request_handler();
    }
    poll_recovery_gesture();
    assert(repair_notices == 1 && !files.count(kPairTokenPath) && pair_reset_allows_pairing());
    exercise_closed();
    connect_phone();
    begin();
    confirm();
    expect_audio(1);
    return 0;
  }
  assert(start_recording_pipeline());
  assert(g_recorder_running);
  if (scenario == "reset-during-prompt") {
    connect_phone();
    reset_during_prompt = true;
    handle_pair_begin(begin_pair);
    assert(!reset_during_prompt && !repair_notices && !g_button_pairing.active);
    poll_recovery_gesture();
    assert(repair_notices == 1 && pair_reset_allows_pairing());
    exercise_closed();
    return 0;
  }
  if (interrupt) {
    connect_phone();
    begin();
    reset_at = scenario == "reset-before-commit" ? ResetAtCommit::BeforeRemove : ResetAtCommit::AfterRemove;
    confirm();
    assert(reset_at == ResetAtCommit::None && !repair_notices);
    assert(!capture_allowed() && !opens && !starts && !reads);
    save_card();
    return 0;
  }
  if (scenario.find("repair-") == 0) {
    repair_then_restart(scenario);
    return 0;
  }
  if (scenario == "stop-error") {
    expect_audio(1);
    stop_fault = true;
    handle_unpair();
    assert(!capture_allowed() && !g_audio.running && !devices.empty());
    assert(g_auth_token_valid && files.count(kPairTokenPath) && files.count(kPairPendingPath));
    assert(!micband_sf32_audio_resume());
    stop_fault = false;
    worker_step();
    reset_step();
    assert_closed();
    return 0;
  }
  if (scenario == "bound" || scenario == "unlink-error") {
    assert(!link_state.connected);
    expect_audio(1);
    fail_unlink = scenario == "unlink-error";
    revoke(!fail_unlink);
    if (fail_unlink) assert(g_auth_token_valid && files.count(kPairPendingPath));
    return 0;
  }
  exercise_closed();
  assert(!opens && !starts && !reads);
  if (fail_pending || fail_commit) {
    connect_phone();
    begin();
    confirm();
    if (fail_pending) assert(!files.count(kPairTokenPath));
    if (fail_commit) assert(files.count(kPairTokenPath) && files.count(kPairPendingPath));
    exercise_closed();
    assert(!opens && !starts && !reads);
    return 0;
  }
  if (scenario != "unbound") {
    assert(auth_enforced());
    const string original = files.at(kPairTokenPath);
    connect_phone();
    handle_pair_begin(begin_pair);
    assert(!g_button_pairing.active && !g_pair_code[0]);
    assert(files.at(kPairTokenPath) == original);
    assert_closed();
    return 0;
  }

  connect_phone();
  begin();
  handle_pair_cancel(cancel_pair);
  assert(!g_button_pairing.active && !g_pair_code[0]);
  exercise_closed();

  begin();
  worker_step();
  assert_closed();
  fail_write = true;
  confirm();
  fail_write = false;
  // A failed write leaves an empty veto marker. A fresh pair can reuse it.
  assert(!g_auth_token_valid && !files.count(kPairTokenPath) && files.count(kPairPendingPath));
  exercise_closed();

  begin();
  fail_notify = true;
  confirm();
  fail_notify = false;
  assert(!g_auth_token_valid && !files.count(kPairTokenPath) && !files.count(kPairPendingPath));
  exercise_closed();
  assert(!opens && !starts && !reads);

  begin();
  confirm();
  assert(g_auth_token_valid && g_auth_session_ok);
  expect_audio(1);
  revoke(false);
  assert(!files.count(kPairTokenPath));

  disconnect_phone();
  connect_phone();
  begin();
  confirm();
  expect_audio(2);
  disconnect_phone();
  expect_audio(2);
  revoke(true);
  assert(!files.count(kPairTokenPath));
}
