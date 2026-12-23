#include "micband_sf32_platform.h"
#include "micband_epd_cleanup_policy.h"
#include "micband_charge_diag.h"
#include "micband_button_pairing_policy.h"
#include "micband_control_reply_protocol.h"
#include "micband_night_wake.h"
#include "micband_recorder_core.h"
#include "micband_sf32_auth.h"
#include "micband_status_protocol.h"
#include "micband_buzzer_config.h"
#include "micband_ota_session.h"
#include "micband_storage_clear_policy.h"
#include "micband_vad2.h"
#include "micband_version.h"

#include <rtthread.h>
#include <rthw.h>
#ifdef RT_USING_PM
/* light-sleep 支持:rt_pm_request/release。pm.h 无 extern "C" 声明,
 * 在 C++ 中需显式包 extern "C" 才能正确链接。 */
extern "C" {
#include <drivers/pm.h>
}
#endif

#include "mem_section.h"

#include <opus.h>

#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* Link fails against an SDK missing the accepted-write/session hooks. */
extern "C" int micband_dfu_session_hooks_version(void);
extern "C" int micband_dfu_transport_hooks_version(void);
extern "C" int micband_dfu_install_task_active(void);

// 设备端 VAD 门控:WebRTC GMM VAD 与 ANS 同包(SConscript 无条件编译
// common_audio/vad),不受 WEBRTC_ANS 政策开关影响。
extern "C" {
#include "webrtc_vad.h"
}

namespace {

constexpr const char *kStorageRoot = "/micband";
constexpr const char *kStorageSchemaMarker = "/micband/.opus24_ready_v2";
constexpr const char *kClockStatePath = "/micband/.clock";
constexpr uint32_t kMaxPath = 128;
constexpr uint32_t kSf32SegmentSeconds = 60 * 60;
constexpr uint64_t kSf32SegmentMs = static_cast<uint64_t>(kSf32SegmentSeconds) * 1000ULL;
constexpr uint64_t kLocalTimezoneOffsetMs = 8ULL * 60ULL * 60ULL * 1000ULL;
constexpr uint32_t kSf32MinFreeBytes = 24 * 1024 * 1024;
constexpr int kOpusBitrateBps = 24000;
constexpr uint32_t kOpusFrameMs = 20;
constexpr uint32_t kOpusFrameSamples =
    static_cast<uint32_t>(micband::kSampleRate) * kOpusFrameMs / 1000;
constexpr uint32_t kOpusGranuleRate = 48000;
constexpr uint32_t kOpusMaxPacketBytes = 1275;
constexpr uint32_t kOggBodyCapacity = 8192;
constexpr uint32_t kOggBodyFlushBytes = 4096;
constexpr uint32_t kOggMaxSegments = 255;
// PCM 环缓冲大小。背压阈值为 1 秒,传输卡顿会暂时挤占排空,
// 增大缓冲可吸收突发写入;缓冲位于 L2 保留区,与传输预读(见 TransferState:read_ahead)互补。
constexpr uint32_t kPcmRingSeconds = 8;
constexpr uint32_t kPcmRingSamples = micband::kSampleRate * kPcmRingSeconds;
// 小时录音默认用 VAD 减少静音编码. 预录, 语音间停顿和速记仍可能写入静音.
// 速记副本打开时的判决见 vad_gate_feed 和 vad_route_frame.
// 判决帧 20ms(与 Opus 帧同宽,WebRtcVad 16k 支持 160/320/480);
// pre-roll 2.5s:起声回灌,防切字头(吃独立暂存环,PCM 主环不受影响);
// merge gap(现值见 kVadMergeGapMs):门开后连续静音满 gap 才关门封 span,
//   gap 内的对话停顿全部保留,保说话人上下文与段内时间轴连续;
// 跨到相邻小时且上一小时没有对应文件时, vad_hour_tick 在门控开启,
//   录音就绪且采集未暂停的情况下补发仅含头部的 Opus 文件.
constexpr uint32_t kVadFrameSamples = kOpusFrameSamples;  // 320 = 20ms @16k
constexpr uint32_t kVadPrerollSamples = micband::kSampleRate * 5U / 2U;  // 2.5s
// VAD 参数:兼顾语音确认与静音裁剪。
// mode 2/3:收紧话音判定;开门去抖要求近 10 帧(200ms)内至少 5 帧为话音,
// 以抑制键盘等瞬态声音。
// merge gap 5s:短于该间隔的语音段合并;spans 保留墙钟时间轴,
// 确认后落盘可避免静音尾巴。
constexpr uint32_t kVadMergeGapMs = 5U * 1000U;
// 提高判定强度,减少误开门;2.5s pre-roll 可避免漏掉字头。
constexpr int kVadAggressiveness = 3;
// 开窗 16 帧、至少 10 帧话音:短促碰撞/敲击通常只有零散几帧,
// 连续 200ms 以上的人声可通过;延迟由 2.5s pre-roll 覆盖,不丢字头。
constexpr uint32_t kVadOpenWindowFrames = 16;
constexpr uint32_t kVadOpenVoicedMin = 10;
// 不自适应抬高开门门槛:连续否决一旦抬门槛且无时间衰减,会在边际信号上自锁,
// 导致中等音量人声长期被拒;省功耗不应牺牲不漏话。
// VAD 判定通路一阶 RC 高通,fc≈180Hz @16k(alpha=RC/(RC+dt))。
// 充电时的电源嗡声集中在低频,高通后判定更干净;仅用于判定,落盘音频不变。
constexpr float kVadHpfAlpha = 0.934f;
constexpr uint32_t kVadMaxSpans = 128;
// .start 边车 JSON 缓冲(写/读/转发三处同尺寸):128 span 最坏 ~2450B,
// 由 2560 提到 3072——给文件名年份等字段增长留余量,
// 防 vsnprintf 静默截断产出半截 JSON。
constexpr uint32_t kStartJsonCapacity = 3072;
constexpr char kVadConfigPath[] = "/micband/.vadcfg";
/* 定时关机默认开启, 23:00-07:00 按手机当地时间计算. night_shutdown 可改
 * 开关及起止分钟, 写入 .nightcfg.a/.b 并读回校验后生效. 下方旧路径仅供迁移.
 * 设计保留桌面使用场景, 不依赖 IMU 佩戴检测. */
constexpr char kNightConfigPath[] = "/micband/.nightcfg";
constexpr uint16_t kNightDefaultStartMinute = 23u * 60u;
constexpr uint16_t kNightDefaultEndMinute = 7u * 60u;
/* 时钟必须像 2026 年之后才可信(RTC 丢失/未对时的设备不做夜间判定) */
constexpr uint64_t kNightClockSanityMs = 1767225600000ull; /* minimum trusted UTC timestamp */
// RNNoise 二级 VAD(改连续帧判据):只在短窗口跑,日均算力≈0。
// 开门确认窗最多 50 帧(1s). 连续 kVad2HitMin 帧(当前 7 帧, 140ms)
//   概率达到阈值即通过, 窗满仍未达到则否决.
// 持续复核:门连续开 20s 起同规格复核窗,不过线强制关门。
constexpr uint32_t kVad2ConfirmFrames = 50;
// 连续 7 帧(140ms)话音才确认:冲击和混响尾音通常撑不到 140ms,人声起句可轻松达到。
constexpr uint32_t kVad2HitMin = 7;
constexpr float kVad2ProbThreshold = 0.5f;
constexpr uint32_t kVad2ReattestIntervalMs = 20U * 1000U;
// 异步二级 VAD:RNNoise 运行速度低于实时,同步执行会阻塞录音线程并挤爆 PCM 环。
// mbrec 只把帧拷入 SPSC 队列,mbvad2 低优先级线程慢速裁决;确认窗期间音频暂存在内存,
// RNNoise 确认后才连同 pre-roll 一起落盘,span 槽只记录确认的人声。
// mbvad2 线程栈按 RNNoise 峰值使用保留余量。
constexpr uint32_t kVad2WorkerStack = 48 * 1024;
// 排在 mbdisp(27)之后:确认窗 RNNoise 连转数秒,若压住屏显表盘会肉眼卡顿;
// mbvad2 只需碎片 CPU,饿到极端有确认缓冲 8s fail-open 与复核 15s 超时兜底。
constexpr uint32_t kVad2WorkerPriority = 28;
constexpr uint32_t kVad2QueueFrames = 64;     // 2 的幂,≥ 单窗 50 帧(每窗最多送 50 帧)
constexpr uint32_t kVad2ConfirmBufFrames = 400;  // 确认缓冲 8s 上限,满即 fail-open 落盘
constexpr uint32_t kVad2ReattestVerdictTimeoutMs = 15U * 1000U;  // 裁决超时弃窗(fail-open)
// mbvad2 线程栈为 40KB,相对峰值使用保留约 9KB 余量。
constexpr uint32_t kRecorderWorkerStack = 40 * 1024;
constexpr uint32_t kRecorderWorkerPriority = 19;
constexpr uint32_t kRecorderWorkerTick = 10;
constexpr uint32_t kRecordingInitWorkerStack = 4 * 1024;
constexpr uint32_t kRecordingInitWorkerPriority = 23;
constexpr uint32_t kRecordingInitWorkerTick = 10;
constexpr uint32_t kRecordingInitRetryMs = 5 * 1000;
// 应用存活哨兵:
// 硬件 IWDG 的喂狗挂在 RT-Thread idle 线程钩子上(SDK watchdog.c:
// rt_hw_watchdog_hook -> rt_thread_idle_sethook(rt_hw_watchdog_pet)),
// 只能检测"某线程霸占 CPU 把 idle 饿死"的情况;应用线程阻塞在信号量/IO 时,
// idle 仍在运行并喂狗,系统可能无响应但不会触发硬件看门狗。
// 本哨兵独立计时,在心跳超过阈值未更新时主动复位。
// 只在心跳"曾经跳过"之后才布防——开机低电充电保持最长 20 分钟,那时主循环还没起。
constexpr uint32_t kAppStallResetMs = 120 * 1000;  // 宽到容得下最慢的合法阻塞(大段落盘)
constexpr uint32_t kAppStallCheckMs = 5 * 1000;
constexpr uint32_t kAppWatchdogWorkerStack = 2 * 1024;
constexpr uint32_t kAppWatchdogWorkerPriority = 20;  // 高于 mbinit(23),低于录音(19)
constexpr uint32_t kAppWatchdogWorkerTick = 10;
constexpr uint32_t kRecorderDrainSamples = kOpusFrameSamples * 8;
constexpr uint32_t kRecorderStatsIntervalMs = 30 * 1000;
constexpr uint32_t kDisplayStatusUpdateMs = 3000;
// 3s→10s——说话期每 3s 一次 storage_sync+边车重写是门控后最频繁的
// TF 写入源;放宽后崩溃恢复损失 ≤10s(IWDG 30s 兜底),TF 同步降 3 倍。
constexpr uint32_t kProgressPersistMs = 10000;
constexpr uint32_t kPostCloseTransferDelayMs = 2 * 1000;
constexpr uint32_t kBinaryFrameHeaderBytes = 15;
constexpr uint32_t kBleAckWindowBytes = 16 * 1024;
constexpr uint32_t kBleControlRetryMs = 1000;
/* start 未 ack 的重试指数退避封顶。死锁态从 2Hz 永动机降到
 * 30s 一组(file_start+spans 两帧),配合 want_fast 剔除握手期,快档不再被钉死 */
constexpr uint32_t kBleControlRetryMaxMs = 30 * 1000;
constexpr uint32_t kBleEndAckTimeoutMs = 30 * 1000;
constexpr uint32_t kBatteryCapacityMah = 450;
constexpr uint32_t kEstimatedAverageCurrentMa = 18;
// 低压电源策略(根治"没电后插电半小时才能开机"):
// 软关机不让电池掉进保护板硬截止,深放开机先充电再启动。
constexpr uint16_t kLowBattShutdownMv = MICBAND_LOW_BATT_SHUTDOWN_MV;  // 软关机线(与屏显虚拟电量共用)
/* 两板充电通路有效时忽略高于 3200 mV 的低压读数. 等于或低于这条线时
 * 仍执行三次确认, 因为充电状态不能保证电池正在净充入. */
constexpr uint16_t kLowBattChargingCriticalMv = 3200;
// 开机门槛须 >= 软关机线,否则落在 [开机门槛, 软关机线) 的电压不插电开机
// 后,poll_low_battery 判 batt<软关机线 → 约 90s 自动关机,反复按键唤醒成"开机→
// 90s→关机"耗电环。耦合到软关机线(不再各写死),两阈值方向永远自洽。
constexpr uint16_t kLowBattBootMinMv = kLowBattShutdownMv;  // 开机门槛:低于此只充电,不起录音/BLE
constexpr uint16_t kLowBattBootResumeMv = 3500;  // 充电保持恢复到此电压才继续启动
// 保持满 20 分钟时重新测量. 达到开机门槛才继续启动, 否则休眠.
// 早期超时后直接启动的策略可能导致低压复位循环, 见 low_battery_boot_gate.
constexpr uint32_t kLowBattBootHoldMaxMs = 20 * 60 * 1000;
// 点屏安全线:低于此电压不点屏 —— 深放电池扛不住屏幕上电的浪涌,
// 会被拉垮成复位循环(低压门本就是为此存在);越过即亮屏,让保持期可见"在充电"。
// 保持期间 3450 mV 可点屏, 低于开机门槛 3460 mV 和正常恢复线 3500 mV.
constexpr uint16_t kDisplaySafeMv = 3450;
constexpr uint32_t kLowBattCheckIntervalMs = 30 * 1000;
// 保持超时后仍低电且未判定充电无效时, 休眠 10 分钟再检查开机条件.
constexpr uint32_t kChargeRewakeMs = 10 * 60 * 1000;
constexpr uint32_t kLowBattConfirmCount = 3;     // 连续 3 次采样(约 90 秒)确认,防负载瞬态误判
constexpr uint32_t kLowBattWorkerCloseTimeoutMs = 15 * 1000;
// BLE 认证 v1:配对码绑定 + 每连接挑战-响应。
// 无绑定令牌 = 开放模式(兼容旧 App);完成配对后强制认证。
constexpr uint32_t kPairWindowMs = 5 * 60 * 1000;  // 配对码有效窗口
constexpr uint32_t kPairMaxFails = 3;              // 错码次数上限,防 6 位码爆破
constexpr char kPairTokenPath[] = "/micband/pair.token";
constexpr char kPairPendingPath[] = "/micband/pair.pending";
// 电源键双击清配对, 长按重启. 单击先确认配对或隐藏 V2 设备号,
// 未消费的单击才交给录音标记逻辑. 见 power_key_single_click_handler.
#ifndef MICBAND_HW_V2
constexpr uint32_t kRecoveryNoticeMs = 4000;  // JDI 屏幕"Re-pair"提示时长
#endif
// 壁纸 MBWP 帧协议(App 侧 MicbandBleSyncManager 同步)
constexpr uint32_t kWallpaperMaxImageBytes = 512 * 512 * 2;
constexpr uint32_t kWallpaperStaticImageBytes = 240 * 240 * 2;
constexpr uint32_t kWallpaperStartFrameBytes = 21;
constexpr uint32_t kWallpaperChunkHeaderBytes = 15;
constexpr uint32_t kWallpaperEndFrameBytes = 17;

// 与 App 萌宠 pet-2 同源的 240x240 RGB565 出厂壁纸。像素常量只占 Flash；
// BLE 下发仍使用原有双缓冲 RAM，不会因此再增加 115KB 运行时内存。
#ifdef MICBAND_HW_V2
// v2 墨水屏专用出厂壁纸:白底合成+增饱和+平滑的预处理版(见 .inc 头注释)。
// v1 的版本带 JDI 反射屏 gamma 压暗,直接上墨水屏会偏暗且加重抖动噪点。
#include "micband_factory_wallpaper_v2.inc"
#else
#include "micband_factory_wallpaper.inc"
#endif

struct SegmentState {
  bool open;
  bool eos_written;
  bool progress_in_work;
  MicbandSf32File file;
  char name[64];
  char audio_path[kMaxPath];
  char start_path[kMaxPath];
  uint64_t start_ts;
  uint64_t first_sample_ts;
  char start_ts_source[24];
  uint32_t data_bytes;
  uint32_t packets;
  uint32_t crc;
  uint32_t sequence;
  uint64_t end_ts;
  uint32_t frame_samples;
  uint32_t pre_skip_48k;
  uint32_t ogg_serial;
  uint32_t ogg_page_sequence;
  uint32_t ogg_pending_body_bytes;
  uint32_t ogg_pending_segments;
  uint64_t hour_base_samples;
  uint64_t source_samples;
  uint32_t dropped_samples_base;
  uint32_t rec_gap_samples_base;
  uint32_t dropped_counter_start;
  uint32_t rec_gap_counter_start;
  uint64_t quality_samples;
  uint64_t limiter_samples;
  uint32_t peak_abs;
  uint32_t restored_p95_abs;
  uint32_t quality_histogram[64];
  int64_t ogg_pending_granulepos;
  OpusEncoder *encoder;
  int16_t pcm_frame[kOpusFrameSamples];
  uint8_t pcm_limited[kOpusFrameSamples];
  uint8_t opus_packet[kOpusMaxPacketBytes];
  uint8_t ogg_pending_body[kOggBodyCapacity];
  uint8_t ogg_pending_lacing[kOggMaxSegments];
};

/* 传输预读块大小:一次 storage_read 供多帧使用,摊薄存储锁竞争(见 read_ahead)。 */
constexpr uint32_t kTransferReadAheadBytes = 4096;

struct TransferState {
  bool active;
  bool start_sent;
  bool start_acked;
  bool data_done;
  bool chunk_pending;
  uint32_t generation;
  SegmentState segment;
  MicbandSf32File file;
  uint32_t offset;
  uint32_t seq;
  uint32_t start_sent_ms;
  uint32_t end_sent_ms;
  uint32_t start_retry_count;
  uint32_t pending_offset;
  uint32_t pending_seq;
  uint16_t pending_len;
  uint8_t pending_payload[micband::kBlePayloadMax - kBinaryFrameHeaderBytes];
  /* 传输预读:一次读 4KB 供约 17 帧,减少与录音排空争用 g_storage_mutex
   * 的频率,避免录音环缓冲溢出。 */
  uint8_t read_ahead[kTransferReadAheadBytes];
  uint16_t read_ahead_len;   /* 缓冲内有效字节数 */
  uint16_t read_ahead_pos;   /* 已消费到的位置 */
  // VAD spans 转发:begin_next_transfer 从 .start 边车重读 spans 串,
  // file_start(声明 spans_parts)后按 ≤244B 分帧发 file_spans;App 收齐才回
  // ready ack——复用既有 1s start 重试环,超时重发 file_start+全部分帧。
  char spans_text[kVadMaxSpans * 16 + 8];  // "src:dur,src:dur,..."(十进制 ms 对)
  uint32_t spans_parts_total;
  uint32_t spans_parts_sent;
  uint32_t spans_offset;
};

SegmentState g_segment;
// 保留短标记的独立录音，超过一分钟后继续标记普通小时录音。
SegmentState g_idea;
constexpr uint32_t kShortMarkMs = 60000;
volatile bool g_recording_mark_open = false;
uint32_t g_recording_mark_started_ms = 0;
// Retain clicks during SD I/O on both boards. Only V1 renders a ring.
constexpr uint32_t kIdeaPendingLimit = 32;
volatile uint32_t g_idea_toggle_requested = 0;
volatile bool g_idea_toggle_in_progress = false;
/* 停摆诊断:worker 主循环上一轮起点与最近进入的阶段号 */
volatile uint32_t g_rec_loop_beat_ms = 0;
volatile uint32_t g_rec_loop_stage = 0;

/*
 * CPU 记账:调度钩子按线程累计 tick,mbrec 每轮心跳清零;
 * 停摆(>500ms)时打印各线程占用分布。钩子运行在调度器上下文,
 * 只做指针比对与加法,禁止打印或加锁。tick=1000Hz,1ms 粒度足够定性。
 */
#define MICBAND_CPU_ACCT_SLOTS 14
struct CpuAcctSlot {
  rt_thread_t th;
  uint32_t ticks;
  char name[RT_NAME_MAX + 1];
};
CpuAcctSlot g_cpu_acct[MICBAND_CPU_ACCT_SLOTS];
rt_thread_t g_cpu_acct_prev = 0;
rt_tick_t g_cpu_acct_prev_tick = 0;

void micband_cpu_acct_hook(rt_thread_t from, rt_thread_t to) {
  (void)from;
  const rt_tick_t now = rt_tick_get();
  rt_thread_t prev = g_cpu_acct_prev;
  const rt_tick_t delta = now - g_cpu_acct_prev_tick;
  g_cpu_acct_prev = to;
  g_cpu_acct_prev_tick = now;
  if (!prev || delta == 0) return;
  for (int i = 0; i < MICBAND_CPU_ACCT_SLOTS; ++i) {
    if (g_cpu_acct[i].th == prev) {
      g_cpu_acct[i].ticks += (uint32_t)delta;
      return;
    }
    if (g_cpu_acct[i].th == 0) {
      g_cpu_acct[i].th = prev;
      for (int c = 0; c < RT_NAME_MAX; ++c) {
        g_cpu_acct[i].name[c] = prev->name[c];
        if (!prev->name[c]) break;
      }
      g_cpu_acct[i].name[RT_NAME_MAX] = 0;
      g_cpu_acct[i].ticks = (uint32_t)delta;
      return;
    }
  }
}

void micband_cpu_acct_reset(void) {
  for (int i = 0; i < MICBAND_CPU_ACCT_SLOTS; ++i) g_cpu_acct[i].ticks = 0;
}

/* 停摆时打印占用 ≥2% 窗口的线程(mbrec 上下文,可以 kprintf) */
void micband_cpu_acct_dump(uint32_t window_ms) {
  if (window_ms == 0) return;
  for (int i = 0; i < MICBAND_CPU_ACCT_SLOTS; ++i) {
    if (!g_cpu_acct[i].th || g_cpu_acct[i].ticks == 0) continue;
    const uint32_t pct = (uint32_t)((uint64_t)g_cpu_acct[i].ticks * 100u / window_ms);
    if (pct < 2) continue;
    rt_kprintf("[micband]   cpu %-8s %lums (%lu%%)\n",
               g_cpu_acct[i].name,
               (unsigned long)g_cpu_acct[i].ticks,
               (unsigned long)pct);
  }
}
volatile bool g_idea_display_on = false;
static void idea_publish_display(bool on);
// App-authenticated, peer/package-scoped lease. Only committed DFU progress renews it.
micband_ota::Session g_ota_session = {};
extern "C" int micband_ota_session_active(void);
enum OtaSealState { OTA_SEAL_IDLE, OTA_SEAL_REQUESTED, OTA_SEAL_READY, OTA_SEAL_FAILED };
volatile OtaSealState g_ota_seal_state = OTA_SEAL_IDLE;
volatile bool g_ota_seal_cancelled = false;
volatile bool g_ota_install_committed = false;
bool g_ota_capture_paused = false; // recorder worker owns pause/resume and files
TransferState g_transfer_state;
// 双缓冲:接收进备用 buffer,end 校验过 CRC 才切换,传输中断不脏当前壁纸
alignas(32) uint8_t g_wallpaper_static_buffers[2][kWallpaperStaticImageBytes]
    L2_RET_BSS_SECT(micband_wallpaper_image);
uint8_t *g_wallpaper_buffers[2] = {
    g_wallpaper_static_buffers[0],
    g_wallpaper_static_buffers[1],
};
uint32_t g_wallpaper_buffer_capacity[2] = {
    kWallpaperStaticImageBytes,
    kWallpaperStaticImageBytes,
};
uint8_t g_wallpaper_active_buffer = 0;
bool g_wallpaper_buffer_ready = false;
micband::Crc32 g_crc32;
volatile bool g_recording_ready = false;
volatile bool g_capture_paused = false;
volatile bool g_transfer_requested = false;
volatile bool g_transfer_start_ack_seen = false;
volatile uint32_t g_transfer_ack_offset = 0;
// 控制回调(BLE 栈线程)不得直接 seek/close 传输文件句柄或改多字段
// 传输状态——与 worker 泵传输并发无锁会 chunk 错位 / use-after-close。retry/error
// 降级为 volatile 标志,由 worker 在 pump_transfer_once 开头统一消费执行。
volatile bool g_transfer_retry_requested = false;
volatile uint32_t g_transfer_retry_offset = 0;
volatile bool g_transfer_abort_requested = false;
volatile bool g_transfer_abort_no_requeue = false;
/* 物理双击 repair 是高于录音同步的恢复操作。按键 worker 置位后，
 * 传输 worker 必须立即停止发新块；原始录音和 ack 标记均不删，重新绑定后
 * 仍由既有扫描逻辑续传。 */
volatile bool g_pair_reset_in_progress = false;
static volatile bool g_pair_reset_prepared = false;
/* 按键 worker 先关门；主线程完成 token/bond 清理并启动 BLE 恢复后才置 true。
 * 两阶段可区分“尚未开始恢复”与“平台已确认新广播 ready”。 */
volatile bool g_pair_reset_cleanup_started = false;
uint64_t g_next_segment_start_ms = 0;
struct PendingSyncNow {
  char request_id[37];
  uint32_t generation;
  bool batch;
};
PendingSyncNow g_pending_sync_now = {};
struct SyncNowBatch {
  PendingSyncNow request;
  uint32_t acknowledged_files;
  bool checkpoint_blocked;
};
SyncNowBatch g_sync_now_batch = {};
struct RecordingMarkNotice {
  uint64_t start, end;
  uint32_t generation, sent_ms;
  bool acknowledged;
};
RecordingMarkNotice g_recording_mark_notice = {};
volatile uint32_t g_recording_mark_peer = 0;
char g_sync_priority_recording[64] = {};
uint64_t g_pending_clock_segment_start_ms = 0;
char g_last_transfer_name[64] = {0};
uint32_t g_last_transfer_done_wait_ms = 0;
uint32_t g_last_transfer_size = 0;
uint32_t g_last_transfer_crc32 = 0;

constexpr uint32_t kTransferSkipCapacity = 32;
struct TransferSkipEntry {
  bool used;
  bool local_failure;
  char name[64];
  uint32_t size;
  uint32_t crc32;
};
TransferSkipEntry g_transfer_skips[kTransferSkipCapacity] = {};

// Only retention looks back at the last complete host replay. Transfers and
// recovery keep using the current exact identities, including local failures.
struct RecordingRetention {
  char names[kTransferSkipCapacity][sizeof(TransferSkipEntry::name)];
  uint32_t count;
  uint32_t replay_generation;
  const char *claimed;  // Borrowed until release, before the next directory read.
  bool changed;
};
RecordingRetention g_retention = {};

// Recorder worker only. Stalls are temporary and never enter the storage quarantine.
struct TransferProgress {
  struct File {
    char name[64];
    uint32_t size, crc32;
    bool matches(const MicbandSf32FileInfo &info) const {
      return micband_policy::file_identity_matches(name, size, crc32, info.name, info.size, info.crc32);
    }
  } current, deferred[3];
  uint32_t since_ms, high, ota_since_ms;
  uint8_t count;
  bool ready, paused, legacy_used;
  char last_request_id[sizeof(PendingSyncNow::request_id)];

  bool full() const { return count >= sizeof(deferred) / sizeof(deferred[0]); }

  void begin(const MicbandSf32FileInfo &info, uint32_t now) {
    if (current.matches(info)) return;  // Lost done, reopened the same file.
    memcpy(current.name, info.name, sizeof(current.name));
    current.size = info.size;
    current.crc32 = info.crc32;
    since_ms = now;
    high = 0;
    ready = paused = false;
  }

  bool stalled(uint32_t now, bool ota, bool have_ready, uint32_t offset) {
    if (ota) {
      if (!paused) ota_since_ms = now;
      paused = true;
      return false;
    }
    if (paused) since_ms += now - ota_since_ms;
    paused = false;
    if (have_ready && (!ready || offset > high)) {
      ready = true;
      high = offset;
      since_ms = now;
    }
    // Allow Android's 90s file timeout and 15s check interval before retiring.
    return now - since_ms >= 120000u;
  }
};
TransferProgress g_transfer_progress = {};
volatile bool g_legacy_retry_requested = false;

struct PendingAckPersist {
  bool pending;
  bool in_progress;
  char name[64];
  uint32_t size;
  uint32_t crc32;
  uint8_t attempts;
  uint32_t retry_at_ms;
};
PendingAckPersist g_pending_ack = {};
bool g_ack_persist_blocked = false;

enum StorageOperationType {
  STORAGE_OP_NONE = 0,
  STORAGE_OP_INFO,
  STORAGE_OP_CLEAR,
};
struct PendingStorageOperation {
  volatile uint8_t type;
  uint32_t conn_generation;
  char request_id[37];
  uint32_t expected_files;
  uint32_t expected_unsynced;
  uint64_t expected_bytes;
};
PendingStorageOperation g_storage_operation = {};
volatile bool g_storage_operation_in_progress = false;
bool g_storage_resume_retry_pending = false;
uint32_t g_storage_resume_retry_at_ms = 0;
MicbandSf32StorageInfo g_last_storage_info = {};
uint32_t g_last_storage_info_generation = 0;
uint32_t g_last_storage_segment_sequence = 0;
bool g_last_storage_info_valid = false;
char g_last_storage_info_request_id[37] = {0};
char g_last_storage_clear_request_id[37] = {0};
char g_last_storage_clear_result[micband_reply::kBufferSize] = {0};
uint32_t g_last_storage_clear_generation = 0;

struct PendingNightOperation {
  volatile bool pending;
  volatile bool in_progress;
  uint32_t conn_generation;
  bool reply_requested;
  bool enabled;
  uint16_t start_minute;
  uint16_t end_minute;
  char request_id[37];
};
PendingNightOperation g_night_operation = {};

#ifdef MICBAND_HW_V2
struct PendingBuzzerOperation {
  volatile bool pending;
  volatile bool in_progress;
  uint32_t conn_generation;
  uint8_t level;
  char request_id[37];
};
PendingBuzzerOperation g_buzzer_operation = {};
bool g_buzzer_config_ready = false;
#endif

constexpr uint8_t kPendingProtocolEventCapacity = 4;
struct PendingProtocolEvent {
  char json[256];
  micband_reply::PendingDelivery delivery;
  uint32_t sequence;
};
struct PendingProtocolQueue {
  PendingProtocolEvent events[kPendingProtocolEventCapacity];
  volatile uint8_t head;
  volatile uint8_t count;
  uint32_t next_sequence;
};
PendingProtocolQueue g_pending_protocol_events = {};
/* Authentication/pairing must not wait behind an authenticated storage/ACK
 * reply. Both queues are bounded and connection-scoped; only app_tick retries. */
PendingProtocolQueue g_pending_preauth_events = {};

/* iOS commonly negotiates ATT MTU 185, leaving 182 bytes for one notification.
 * Status is therefore a connection-scoped bundle of independently valid JSON
 * frames, never one growing/truncated object. The BLE callback only publishes a
 * request; app_tick formats and sends at most one non-blocking frame per pass. */
constexpr size_t kStatusFramePayloadMax = micband_status::kPayloadMax;
constexpr size_t kStatusFrameBufferSize = micband_status::kBufferSize;
constexpr uint8_t kStatusFrameCapacity = 4;
constexpr uint8_t kStatusFrameRetryMax = 12;
constexpr uint32_t kStatusBundleDeadlineMs = 3000;
constexpr uint32_t kStatusFrameRetryMs = 25;
struct PendingStatusBundle {
  volatile bool request_pending;
  volatile uint32_t requested_generation;
  volatile bool active;
  uint32_t generation;
  uint32_t deadline_ms;
  uint32_t next_try_ms;
  uint8_t count;
  uint8_t index;
  uint8_t attempts;
  char frames[kStatusFrameCapacity][kStatusFrameBufferSize];
};
PendingStatusBundle g_status_bundle = {};

alignas(32) int16_t g_pcm_ring[kPcmRingSamples] L2_RET_BSS_SECT(micband_pcm_ring);
uint32_t g_pcm_ring_read = 0;
uint32_t g_pcm_ring_write = 0;
uint32_t g_pcm_ring_count = 0;
uint32_t g_pcm_ring_dropped = 0;
// 写盘失败缺口:pcm_ring_pop 已破坏性取出后 encode/write 失败,
// 该段 PCM 不可恢复。累计并记"音频缺口事件"——串口日志 + rec stats +
// device_status 上报,让 App 知道这段时间没有可靠录音。
uint32_t g_pcm_write_gap_samples = 0;
// ---- VAD 门控状态(全部只在录音 worker 上下文读写,无并发) ----
VadInst *g_vad_inst = RT_NULL;
bool g_vad_gate_enabled = true;   // App vad_config 命令可关(kill-switch),持久化 .vadcfg
bool g_night_shutdown_enabled = true;  // 首次使用默认开启, 恢复时优先读取有效配置槽.
volatile bool g_night_config_ready = false;
uint16_t g_night_start_minute = kNightDefaultStartMinute;
uint16_t g_night_end_minute = kNightDefaultEndMinute;
/* 定时关机记录到窗口结束的剩余时间, 收尾后再按 UTC 截止时间校准.
 * drill_night 使用相对延时 120s. 低电保护不设置此值. */
volatile uint32_t g_shutdown_rewake_ms = 0;
/* 夜间关机测试截止点(mbctl 置位,night_shutdown_tick 消费;仅存 RAM)。
 * 0=未武装;否则为 tick 毫秒时间戳,到点即关(加 delay_s 倒计时)。 */
volatile uint32_t g_night_drill_at_ms = 0;
/* light-sleep 仅在编入 RT_USING_PM 时可用.
 * true 表示本次启动已释放 PM_SLEEP_MODE_NONE 请求. */
bool g_pm_experiment_on = false;
/* 低电软关机测试钩子:>0 时 poll_low_battery 用它顶替真实电压,
 * 让阈值比较+90s 确认+处置分流走真实路径。仅存 RAM,不进持久化;
 * mbctl/App 控制通道 {"type":"drill_low_battery","mv":3300} 设置,mv=0 取消。 */
volatile uint16_t g_batt_drill_mv = 0;
/* 功耗优化 电力账单快照(定义在 app_tick 前,mbctl 解析在其上,前向声明) */
static void power_ledger_print(const char *tag, uint32_t now_ms);
bool g_vad_voiced = false;        // 门态:true=编码中
uint32_t g_vad_silence_ms = 0;    // 门开时连续静音累计(满 merge gap 关门)
/* 功耗集成:VAD1 能量预门 + 聆听档位机 ---- */
bool g_vad1_energy_gate = true;        // mbctl {"type":"vad1_gate","enabled":0} 可关
uint32_t g_vad1_quiet_run = 0;         // 连续静默帧计数(每 6 帧留 1 帧全量跑 GMM)
/* 原始域 VAD 门槛:正常人声原始峰值约在 10-100(链路含 30dB 数字增益),
 * 门槛取 8 ≈ 原始 -72dBFS ≈ 增益后 -42dBFS,只挡底噪地板,
 * 耳语等微弱人声也进入 GMM 判决。 */
constexpr int16_t kVad1GatePeakRaw = 8;
uint32_t g_listen_last_voice_ms = 0;  // 广义活跃时戳(VAD1 hit/传输/配对/速记)
bool g_sniff_enabled = true;           // mbctl {"type":"sniff","enabled":0} 可关
uint8_t g_listen_tier = 0;             // 0=全采 1=Q1(500ms/1s) 2=Q2(200ms/1s)
bool g_sniff_paused = false;           // 嗅探当前处于关窗(音频流已 STOP)
uint32_t g_sniff_phase_start_ms = 0;   // 当前嗅探相位起点
uint32_t g_sniff_pause_started_ms = 0; // 关窗起点(恢复时标记采集断点)
bool g_sd_rail_off = false;            // 测量模式(mbctl sd_gate)
/* VAD 钩子(mbrec 线程)→档位机(main 线程)的升档请求旗。时钟切换
 * 只允许 main 线程执行,避免双线程并发调用 ConfigHCLK。 */
volatile bool g_dvfs_want_high_asap = false;
/* LCPU 睡眠采样默认关闭(mbctl lcpu_probe 可开启) */
bool g_lcpu_probe_enabled = false;
int16_t g_vad_frame[kVadFrameSamples];        // 20ms 判决帧攒帧缓冲
uint32_t g_vad_frame_fill = 0;
// 判定通路高通状态(仅 mbrec 读写;帧间连续,ring 丢样处的瞬态无害)
float g_vad_hpf_prev_in = 0.0f;
float g_vad_hpf_prev_out = 0.0f;
uint64_t g_vad_frame_first_index = 0;         // 判决帧首样本全局索引
// 一级开门去抖:近 kVadOpenWindowFrames 帧判决位图(bit0=最新帧)
uint16_t g_vad_open_history = 0;
// RNNoise 二级状态机(setup 失败恒 IDLE = 纯一级 fail-open)
bool g_vad2_ready = false;
enum MicbandVad2Phase { VAD2_IDLE = 0, VAD2_CONFIRM, VAD2_REATTEST };
MicbandVad2Phase g_vad2_phase = VAD2_IDLE;
volatile uint32_t g_vad2_window_start_ms = 0;  // 观测:窗口壁钟耗时(mbvad2 打日志读)
uint32_t g_vad2_open_elapsed_ms = 0;   // 距上次(确认/复核)通过后的连续开门时长
uint32_t g_vad2_confirm_vetoes = 0;    // 观测:开门确认否决次数
uint32_t g_vad2_reattest_vetoes = 0;   // 观测:持续复核否决次数
// ---- 异步 VAD2 管道(mbrec 生产 / mbvad2 消费,SPSC) ----
// gen 代号机制:每开一个窗口 gen+1;帧任务带 gen 入队,裁决带 gen 回传。
// 关门/取消只需 gen+1,在途任务与迟到裁决自然作废,无需清队列。
struct Vad2Job {
  uint32_t gen;
  int16_t pcm[kVadFrameSamples];
};
alignas(32) Vad2Job g_vad2_queue[kVad2QueueFrames] L2_RET_BSS_SECT(micband_vad2_queue);
volatile uint32_t g_vad2_q_write = 0;  // 只 mbrec 写(自由递增,幂大小取模)
volatile uint32_t g_vad2_q_read = 0;   // 只 mbvad2 写
rt_sem_t g_vad2_sem = RT_NULL;
rt_thread_t g_vad2_thread = RT_NULL;
uint32_t g_vad2_gen = 0;                   // 当前窗口代号(仅 mbrec 写)
volatile uint32_t g_vad2_verdict_gen = 0;  // mbvad2 写:裁决所属代号
volatile int g_vad2_verdict = 0;           // 1=pass 2=veto(先写 verdict 再写 gen)
uint32_t g_vad2_submitted = 0;             // 本窗已入队帧数(≤kVad2ConfirmFrames)
// 确认缓冲:确认窗期间的帧暂存于此,pass 才落盘,veto 回收进 pre-roll。
// 每帧记独立首样本索引(PCM 环溢出丢样时索引会跳,不能只存基址)。
alignas(32) int16_t g_vad2_confirm_buf[kVad2ConfirmBufFrames][kVadFrameSamples]
    L2_RET_BSS_SECT(micband_vad2_confirm);
uint64_t g_vad2_confirm_idx[kVad2ConfirmBufFrames];
uint32_t g_vad2_confirm_count = 0;
/* 分片补录状态(声明须先于 vad2_window_begin 等使用点) */
uint32_t g_vad2_confirm_head = 0;   // FIFO 头(补录读位置)
uint32_t g_vad2_confirm_mark = 0;   // 本确认窗起点(veto 只回收本窗的帧)
bool g_vad2_backfill_active = false;
constexpr uint32_t kVad2BackfillFramesPerFeed = 2;
// pre-roll 暂存环:静音期最近 2.5s,起声时按原始索引回灌(epoch 经 anchor 回推,
// 与实时样本同一时间学)。溢出即永久丢弃(即 VAD 判静音被省掉的部分)。
alignas(32) int16_t g_vad_preroll[kVadPrerollSamples] L2_RET_BSS_SECT(micband_vad_preroll);
uint32_t g_vad_preroll_write = 0;
uint32_t g_vad_preroll_count = 0;
uint64_t g_vad_preroll_first_index = 0;
uint64_t g_vad_dropped_samples = 0;  // 策略性丢弃累计(仅串口 stats 观测;App 由 spans 推导缺口)
// span 表(绑定 g_segment 生命周期):span = 文件里实际编码音频对应的源时间区间
// (含 merge-gap 内被一并编码的短静音)。open_segment 重置,restore 从 .start 恢复,
// close_segment 截断收尾;App 据此把文件轴时间戳映射回墙钟轴。
uint32_t g_span_count = 0;
uint32_t g_span_src_ms[kVadMaxSpans];   // 相对小时 slot 起点(g_segment.start_ts)
uint32_t g_span_dur_ms[kVadMaxSpans];
bool g_span_open = false;
uint64_t g_span_open_base_samples = 0;  // span 开时 hour_recorded_samples 基线
// 空小时通告:时钟跨 slot 时,上一 slot 若无文件(全静音被门控)补 header-only 空 opus
uint64_t g_last_seen_slot_ms = 0;
uint64_t g_pcm_ring_first_sample_index = 0;
uint64_t g_pcm_total_input_samples = 0;
uint64_t g_pcm_time_anchor_sample = 0;
uint64_t g_pcm_time_anchor_epoch_ms = 0;
uint32_t g_recorder_stats_last_ms = 0;
uint32_t g_progress_persist_last_ms = 0;
rt_sem_t g_pcm_sem = RT_NULL;
rt_thread_t g_recorder_thread = RT_NULL;
rt_thread_t g_recording_init_thread = RT_NULL;
rt_thread_t g_app_watchdog_thread = RT_NULL;
// 主循环心跳:app_tick 每轮跑完盖一次戳。0 = 主循环尚未跑过,哨兵不布防。
volatile uint32_t g_app_heartbeat_ms = 0;
volatile bool g_recorder_running = false;
// 低电软关机请求:tick 线程置位,由段文件属主(录音 worker)排空缓冲、
// 封段后断电,避免跨线程抢 g_segment
extern "C" void drv_reboot(void);  // SDK 复位入口(电源键长按也走这条)

// 本次开机在低电充电保持中停留的秒数,经 device_diag.hold_s 回传.
// 保持期不启动 BLE,手机端事后通过该值确认设备曾处于充电保持.
uint32_t g_boot_hold_s = 0;

volatile bool g_shutdown_requested = false;
// 运行期确认低电且可能插电时, 封段后重启进入低电开机检查.
// V1 已插电时无法再靠同一次插入唤醒, V2 没有插电唤醒源.
// 定时关机使用独立的 RTC 唤醒, 插电时也能休眠.
volatile bool g_shutdown_reboot_instead = false;

static void hibernate_awaiting_charger(void);  // 定义在 charger_maybe_present 旁

// 封段完成后的最终动作(低电处置的唯一出口,worker 与兜底路径共用)。
void low_battery_finalize(void) {
  if (g_shutdown_reboot_instead) {
    rt_kprintf("[micband] on charger but still draining -> reboot into charging gate\n");
    rt_thread_mdelay(50);  // 让日志出串口
    drv_reboot();
  }
  if (g_shutdown_rewake_ms > 0) {
    /* 定时关机按窗口截止时间唤醒, 测试延时 120s. 两者均跳过低电提示音. */
    rt_thread_mdelay(50);
    micband_sf32_power_shutdown_rewake(g_shutdown_rewake_ms);
  }
#ifdef MICBAND_HW_V2
  // 低电关机双长音(同步放完再睡;插电重启分支不响——它马上会亮充电界面)
  micband_sf32_buzzer_play_blocking_tagged(MICBAND_BUZZ_LOW_BATT,
                                           "low-battery-shutdown");
#endif
  hibernate_awaiting_charger();
}
// BLE 认证 v1 状态:令牌(持久)+ 会话认证(随连接生灭)+ 配对窗口
uint8_t g_auth_token[16];
volatile bool g_auth_token_valid = false;
volatile bool g_auth_token_checked = false;
static volatile bool g_auth_token_fault = false;
static volatile bool g_pair_file_busy = false;
bool g_auth_session_ok = false;
uint32_t g_auth_session_generation = 0;
uint8_t g_auth_nonce[16];
bool g_auth_nonce_valid = false;
uint32_t g_auth_nonce_generation = 0;
char g_pair_code[8] = {0};
char g_pair_code_request[37] = {0};
uint32_t g_pair_code_generation = 0;
uint32_t g_pair_deadline_ms = 0;
uint32_t g_pair_fails = 0;
micband_policy::ButtonPairingState g_button_pairing = {};
micband_policy::ButtonPairingState g_button_pair_click = {};
volatile bool g_button_pair_click_requested = false;
micband_policy::BusinessUsabilityState g_business_usability = {};
#ifndef MICBAND_HW_V2
uint32_t g_recovery_notice_until_ms = 0;
bool g_recovery_notice_pending = false;
#endif
// 双击 Re-pair 的临时提示截止时间。它只拥有 "Re-pair" 这条提示，
// 新的配对流程一旦开始，必须立即交出显示所有权，不能在旧定时器到期时
// 清掉新的配对提示.
bool g_ble_was_connected = false;
uint32_t g_ble_last_conn_generation = 0;  // 上次见到的连接代号(认证复位用)
bool g_ble_started = false;
volatile bool g_storage_ready = false;

// Persistent ownership is distinct from BLE authentication. In particular,
// auth_enforced returns true while storage is unavailable.
static volatile bool g_capture_committed = false;
// A double-click can precede the first successful card mount. Loading an
// old token later in this boot must never undo that request, even on error.
static volatile bool g_capture_boot_veto = false;
static volatile bool g_capture_cleanup_pending = false;
static volatile bool g_capture_stopping = false;
static volatile bool g_vad2_reset_pending = false;

static bool capture_allowed() {
  return g_capture_committed && g_storage_ready && g_auth_token_checked &&
         g_auth_token_valid && !g_pair_reset_in_progress && !g_capture_cleanup_pending;
}

extern "C" bool micband_sf32_capture_allowed(void) {
  return capture_allowed() && !g_capture_stopping && !g_shutdown_requested &&
         !micband_sf32_power_orderly_shutdown_in_progress();
}

static void capture_revoke() {
  // Close the gate before waiting for a reader, even during a sniff pause.
  const rt_base_t level = rt_hw_interrupt_disable();
  g_capture_boot_veto = true;
  g_capture_committed = false;
  g_recording_ready = false;
  g_capture_cleanup_pending = true;
  rt_hw_interrupt_enable(level);
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
}

static void capture_session_tick();
/* 方屏首帧必须在绑定态确定后再提交。低电充电门可能比正常 init 更早启动
 * 显示线程；用一次性标记让两条启动路径共用同一份预载结果，避免设备号/
 * Waiting 在首帧之后再补成第二次慢刷。 */
bool g_boot_display_auth_prepared = false;
uint32_t g_last_segment_closed_ms = 0;
uint32_t g_display_status_last_ms = 0;
uint32_t g_clock_persist_last_ms = 0;

/* 充电/电量变化使用独立的小事件上报,不再等待 App 的空闲 status_request。
 * 只保留最新状态(coalesce),BLE 忙时下个 tick 重试;断线时立即确保广播,
 * 让 Android 的 PendingIntent 扫描可以唤醒并重连。 */
struct PendingDeviceEvent {
  bool pending;
  bool battery_available;
  bool charging;
  bool full;
  uint8_t percent;
  uint32_t seq;
};
PendingDeviceEvent g_pending_device_event = {};

void install_factory_wallpaper() {
  MicbandSf32WallpaperStatus wallpaper;
  memset(&wallpaper, 0, sizeof(wallpaper));
  wallpaper.active = true;
  /* 标签与 App wallpaperCatalog 的 pet-1(出厂位)对齐,
   * 与当前像素对应的壁纸类型一致。 */
  snprintf(wallpaper.category, sizeof(wallpaper.category), "pet_1");
  snprintf(wallpaper.title, sizeof(wallpaper.title), "SLEEPY");
  snprintf(wallpaper.mark, sizeof(wallpaper.mark), "ZZZ");
  snprintf(wallpaper.subtitle, sizeof(wallpaper.subtitle), "Companion");
  wallpaper.image_pixels = kFactoryWallpaperPixels;
  wallpaper.image_width = kFactoryWallpaperWidth;
  wallpaper.image_height = kFactoryWallpaperHeight;
  wallpaper.image_bytes = sizeof(kFactoryWallpaperPixels);
  wallpaper.image_crc32 = kFactoryWallpaperCrc32;
  wallpaper.epoch_ms = 0;
  micband_sf32_display_set_wallpaper(&wallpaper);
}

uint32_t duration_ms_for_samples(uint64_t samples);
uint64_t hour_encoded_samples(const SegmentState &s);
uint64_t hour_recorded_samples(const SegmentState &s);
/* 通路诊断 pump_transfer_once 需要认证门,而定义在文件后半,此处前置声明。 */
bool auth_session_allowed(void);
/* 传输专用门(开放态也不放行,语义见定义处注释),同样定义在文件后半。 */
bool auth_transfer_allowed(void);
bool auth_session_matches_current(void);
bool pending_ack_busy(void);

void fmt(char *out, size_t out_len, const char *pattern, ...) {
  va_list ap;
  va_start(ap, pattern);
  vsnprintf(out, out_len, pattern, ap);
  va_end(ap);
  out[out_len - 1] = 0;
}

// Files and the ACK ledger are durable. This flag only schedules a live scan.
// An authenticated phone sends ready again after subscribing on each connection.
bool transfer_link_ready(uint32_t *generation = nullptr) {
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  if (generation) *generation = ble.conn_generation;
  return ble.connected && ble.notify_enabled && auth_transfer_allowed();
}

bool transfer_work_pending(void) {
  return (g_transfer_requested || g_transfer_state.active) &&
      !g_pair_reset_in_progress && !g_storage_operation_in_progress &&
      transfer_link_ready();
}

void request_transfer(void) {
  if (g_pair_reset_in_progress || g_storage_operation_in_progress) return;
  if (!micband_sf32_ble_is_connected()) return;
  g_transfer_requested = true;
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
}

void update_display_recording_status(bool force = false) {
  const uint32_t now_ms = micband_sf32_millis();
  if (!force && g_display_status_last_ms != 0 &&
      now_ms - g_display_status_last_ms < kDisplayStatusUpdateMs) {
    return;
  }
  g_display_status_last_ms = now_ms;

  MicbandSf32RecordingStatus status;
  memset(&status, 0, sizeof(status));
  status.ready = g_recording_ready;
  status.recording = g_segment.open && !g_capture_paused;
  status.capture_paused = g_capture_paused;
  status.transfer_active = transfer_work_pending();
  status.hour_audio_ms = g_segment.open
      ? duration_ms_for_samples(hour_recorded_samples(g_segment))
      : 0;

  rt_enter_critical();
  status.dropped_samples = g_pcm_ring_dropped;
  rt_exit_critical();

  snprintf(status.current_file,
           sizeof(status.current_file),
           "%s",
           g_segment.open ? g_segment.name : "");
  snprintf(status.transfer_file,
           sizeof(status.transfer_file),
           "%s",
           g_transfer_state.active ? g_transfer_state.segment.name : "");
  micband_sf32_display_update_recording(&status);
}

struct LocalDateTime {
  int year;
  unsigned month;
  unsigned day;
  unsigned hour;
  unsigned minute;
};

void civil_from_days(int64_t days, int *year, unsigned *month, unsigned *day) {
  days += 719468;
  const int64_t era = (days >= 0 ? days : days - 146096) / 146097;
  const unsigned doe = static_cast<unsigned>(days - era * 146097);
  const unsigned yoe = (doe - doe / 1460 + doe / 36524 - doe / 146096) / 365;
  int y = static_cast<int>(yoe) + static_cast<int>(era) * 400;
  const unsigned doy = doe - (365 * yoe + yoe / 4 - yoe / 100);
  const unsigned mp = (5 * doy + 2) / 153;
  const unsigned d = doy - (153 * mp + 2) / 5 + 1;
  const unsigned m = mp + (mp < 10 ? 3 : -9);
  y += m <= 2 ? 1 : 0;
  *year = y;
  *month = m;
  *day = d;
}

LocalDateTime local_time_from_epoch_ms(uint64_t epoch_ms) {
  const uint64_t local_ms = epoch_ms + kLocalTimezoneOffsetMs;
  const uint64_t day_ms = 24ULL * 60ULL * 60ULL * 1000ULL;
  const int64_t days = static_cast<int64_t>(local_ms / day_ms);
  const uint64_t ms_of_day = local_ms % day_ms;
  LocalDateTime out = {};
  civil_from_days(days, &out.year, &out.month, &out.day);
  out.hour = static_cast<unsigned>(ms_of_day / (60ULL * 60ULL * 1000ULL));
  out.minute = static_cast<unsigned>((ms_of_day / (60ULL * 1000ULL)) % 60ULL);
  return out;
}

uint64_t hour_floor_ms(uint64_t epoch_ms) {
  return (epoch_ms / kSf32SegmentMs) * kSf32SegmentMs;
}

void schedule_current_hour_from_clock(void) {
  const uint64_t now = micband_sf32_clock_epoch_ms();
  g_next_segment_start_ms = now > 0 ? hour_floor_ms(now) : 0;
}

void make_segment_paths(SegmentState &s) {
  const LocalDateTime start = local_time_from_epoch_ms(s.start_ts);
  fmt(s.name, sizeof(s.name), "%u.%u.%02u.opus", start.month, start.day, start.hour);
  fmt(s.audio_path, sizeof(s.audio_path), "%s/%s", kStorageRoot, s.name);
  fmt(s.start_path, sizeof(s.start_path), "%s/%s.start", kStorageRoot, s.name);
}

void make_idea_paths(SegmentState &s, uint64_t now_ms) {
  const LocalDateTime now = local_time_from_epoch_ms(now_ms);
  const unsigned sec = static_cast<unsigned>((now_ms / 1000ULL) % 60ULL);
  fmt(s.name, sizeof(s.name), "%u.%u.%02u_idea%02u%02u.opus",
      now.month, now.day, now.hour, now.minute, sec);
  fmt(s.audio_path, sizeof(s.audio_path), "%s/%s", kStorageRoot, s.name);
  fmt(s.start_path, sizeof(s.start_path), "%s/%s.start", kStorageRoot, s.name);
}

bool write_all(MicbandSf32File &file, const void *data, size_t len) {
  return len == 0 || micband_sf32_storage_write(&file, data, len);
}

MicbandSf32BleNotifyResult try_notify_json(const char *json);
MicbandSf32BleNotifyResult try_notify_json_scoped(const char *json,
                                                   uint32_t generation);

bool queue_control_event(PendingProtocolQueue &queue, const char *json,
                         uint32_t generation, bool requires_auth) {
  if (!json || !json[0] || strlen(json) >= sizeof(queue.events[0].json)) return false;
  if (generation == 0u) return false;
  const uint32_t now = micband_sf32_millis();
  const rt_base_t level = rt_hw_interrupt_disable();
  if (queue.count >= kPendingProtocolEventCapacity) {
    rt_hw_interrupt_enable(level);
    return false;
  }
  const uint8_t slot = (uint8_t)((queue.head + queue.count) %
                                kPendingProtocolEventCapacity);
  PendingProtocolEvent &event = queue.events[slot];
  snprintf(event.json, sizeof(event.json), "%s", json);
  event.delivery = micband_reply::delivery_begin(generation, now, requires_auth);
  queue.next_sequence += 1u;
  if (queue.next_sequence == 0u) queue.next_sequence = 1u;
  event.sequence = queue.next_sequence;
  queue.count += 1u;  // Complete tuple is published last.
  rt_hw_interrupt_enable(level);
  return true;
}

bool queue_protocol_event_scoped(const char *json, uint32_t generation,
                                 bool requires_auth) {
  return queue_control_event(requires_auth ? g_pending_protocol_events
                                           : g_pending_preauth_events,
                             json, generation, requires_auth);
}

void clear_pending_preauth_events(void) {
  const rt_base_t level = rt_hw_interrupt_disable();
  g_pending_preauth_events.head = 0u;
  g_pending_preauth_events.count = 0u;
  /* Preserve sequence monotonicity so a preempted flush cannot consume a
   * same-text event published after this reset (ABA). */
  rt_hw_interrupt_enable(level);
}

void drop_pending_control_event(PendingProtocolQueue &queue,
                                uint8_t expected_slot,
                                uint32_t expected_sequence) {
  const rt_base_t level = rt_hw_interrupt_disable();
  if (queue.count > 0u && queue.head == expected_slot &&
      queue.events[expected_slot].sequence == expected_sequence) {
    memset(&queue.events[expected_slot], 0, sizeof(queue.events[expected_slot]));
    queue.head = (uint8_t)((expected_slot + 1u) % kPendingProtocolEventCapacity);
    queue.count -= 1u;
  }
  rt_hw_interrupt_enable(level);
}

void flush_pending_control_event(PendingProtocolQueue &queue) {
  PendingProtocolEvent event = {};
  const rt_base_t level = rt_hw_interrupt_disable();
  if (queue.count == 0u) {
    rt_hw_interrupt_enable(level);
    return;
  }
  const uint8_t slot = queue.head;
  event = queue.events[slot];
  rt_hw_interrupt_enable(level);
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  const micband_reply::DeliveryAction action = micband_reply::delivery_action(
      event.delivery, micband_sf32_millis(), ble.connected, ble.conn_generation,
      auth_transfer_allowed());
  if (action == micband_reply::DeliveryAction::kDrop) {
    drop_pending_control_event(queue, slot, event.sequence);
    return;
  }
  if (action == micband_reply::DeliveryAction::kWait) return;
  const MicbandSf32BleNotifyResult sent =
      try_notify_json_scoped(event.json, event.delivery.generation);
  if (sent == MICBAND_SF32_BLE_NOTIFY_BUSY) {
    const uint32_t now = micband_sf32_millis();
    const rt_base_t busy_level = rt_hw_interrupt_disable();
    if (queue.count > 0u && queue.head == slot &&
        queue.events[slot].sequence == event.sequence) {
      micband_reply::delivery_note_busy(
          &queue.events[slot].delivery, now);
    }
    rt_hw_interrupt_enable(busy_level);
    return;
  }
  /* Both success and permanent transport error consume this bounded event.
   * BUSY is the only retryable result. */
  drop_pending_control_event(queue, slot, event.sequence);
}

void flush_pending_protocol_event(void) {
  /* At most one nonblocking attempt per queue/pass; preauth always goes first. */
  flush_pending_control_event(g_pending_preauth_events);
  flush_pending_control_event(g_pending_protocol_events);
}

/*
 * 控制帧长度上限:运行期值(通路诊断)。
 * MTU 协商后真实 ATT 载荷上限为 MTU-3;未协商时约 20 字节。
 * 运行期拿不到有效值时退回编译期常量 kBlePayloadMax,不改变既有行为。
 */
// 控制帧 JSON 缓冲上限:各处临时 JSON 的最大尺寸。状态上报另有严格的
// 182-byte 单帧预算，不能因为这个上限较大就跨过实际 ATT 载荷。
// 与二进制分片的 244(编译期 pending_payload/frame 缓冲)是两件事,不可混用。
constexpr size_t kControlJsonBufferMax = 512;

size_t control_payload_limit(void) {
  /*
   * 不使用 micband_sf32_ble_payload_max:该 helper 的 244 字节上限
   * 是二进制分片路径的编译期缓冲尺寸(pending_payload[] / frame[]),
   * JSON 控制帧应使用 ATT 载荷上限。控制帧缓冲上限取各处 json[] 的尺寸(≤320)。
   */
  MicbandSf32BleStatus st;
  micband_sf32_ble_get_status(&st);
  size_t limit = st.mtu > 3 ? (size_t)st.mtu - 3 : 20;
  if (limit > kControlJsonBufferMax) limit = kControlJsonBufferMax;
  if (limit < 20) limit = 20;
  return limit;
}

MicbandSf32BleNotifyResult try_notify_json(const char *json) {
  if (!json) return MICBAND_SF32_BLE_NOTIFY_ERROR;
  const size_t len = strlen(json);
  const size_t limit = control_payload_limit();
  if (len == 0 || len > limit) {
    rt_kprintf("[micband] control json too large len=%lu max=%lu\n",
               static_cast<unsigned long>(len),
               static_cast<unsigned long>(limit));
    return MICBAND_SF32_BLE_NOTIFY_ERROR;
  }
  return micband_sf32_ble_try_notify(reinterpret_cast<const uint8_t *>(json), len);
}

MicbandSf32BleNotifyResult try_notify_json_scoped(const char *json,
                                                   uint32_t generation) {
  if (!json || generation == 0u) return MICBAND_SF32_BLE_NOTIFY_ERROR;
  const size_t len = strlen(json);
  const size_t limit = control_payload_limit();
  if (len == 0u || len > limit) return MICBAND_SF32_BLE_NOTIFY_ERROR;
  return micband_sf32_ble_try_notify_generation(
      reinterpret_cast<const uint8_t *>(json), len, generation);
}

bool send_or_queue_control_reply(const char *json, uint32_t generation,
                                 bool requires_auth) {
  const MicbandSf32BleNotifyResult result =
      try_notify_json_scoped(json, generation);
  if (result == MICBAND_SF32_BLE_NOTIFY_OK) return true;
  if (result != MICBAND_SF32_BLE_NOTIFY_BUSY) return false;
  return queue_protocol_event_scoped(json, generation, requires_auth);
}

bool send_or_queue_current_control_reply(const char *json,
                                         bool requires_auth) {
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation == 0u) return false;
  return send_or_queue_control_reply(json, ble.conn_generation,
                                     requires_auth);
}

uint32_t estimate_battery_runtime_hours(uint8_t percent) {
  if (percent == 0 || kEstimatedAverageCurrentMa == 0) return 0;
  const uint32_t remaining_mah =
      (static_cast<uint32_t>(percent) * kBatteryCapacityMah + 50) / 100;
  return (remaining_mah + kEstimatedAverageCurrentMa / 2) / kEstimatedAverageCurrentMa;
}

bool status_bundle_accept_frame(bool formatted) {
  if (!formatted || g_status_bundle.count >= kStatusFrameCapacity) {
    rt_kprintf("[micband] status frame rejected slot=%u max=%lu\n",
               (unsigned)g_status_bundle.count,
               (unsigned long)kStatusFramePayloadMax);
    return false;
  }
  g_status_bundle.count += 1u;
  return true;
}

bool build_status_bundle(uint32_t generation) {
  MicbandSf32BatteryStatus battery = {};
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation != generation) return false;
#ifdef MICBAND_HW_V2
  const char *caps = "[\"button_pair\",\"night_schedule\",\"storage_clear\",\"transfer_skip\",\"wallpaper_persist\",\"buzzer_level\",\"ota_session\",\"sync_now\"]";
#else
  const char *caps = micband_policy::v1_button_pairing(MICBAND_FW_VERSION)
      ? "[\"button_pair\",\"night_schedule\",\"storage_clear\",\"transfer_skip\",\"wallpaper_persist\",\"ota_session\",\"sync_now\"]"
      : "[\"night_schedule\",\"storage_clear\",\"transfer_skip\",\"wallpaper_persist\",\"ota_session\",\"sync_now\"]";
#endif
  g_status_bundle.count = 0;
  g_status_bundle.index = 0;
  g_status_bundle.attempts = 0;
  const bool full = auth_session_matches_current() || micband_auth_serial_trusted();
  // 录音写盘缺口累计毫秒:App 据此可显示"这段时间无可靠录音"。
  const uint32_t rec_gap_ms = duration_ms_for_samples(g_pcm_write_gap_samples);
  bool ok = true;
  if (!full) {
    /* Pre-auth identity remains compatible with old Apps. Capabilities follow
     * in their own frame so pairing can choose button confirmation safely. */
    ok = status_bundle_accept_frame(micband_status::format_status_identity(
        g_status_bundle.frames[g_status_bundle.count], kStatusFrameBufferSize,
        MICBAND_FW_VERSION, MICBAND_HW_REV));
  } else if (micband_sf32_power_read_battery(&battery) && battery.available) {
    // hw 硬件版:1=v1(JDI屏/模拟麦/片内充电) 2=v2(墨水屏/PDM双麦/外部充电)。
    // App 端 OTA 按此分发对应板的镜像,防 v1 包刷进 v2(屏和麦会全哑)。
    ok = status_bundle_accept_frame(micband_status::format_status_battery(
        g_status_bundle.frames[g_status_bundle.count], kStatusFrameBufferSize,
        MICBAND_FW_VERSION, MICBAND_HW_REV, battery.percent, battery.millivolt,
        estimate_battery_runtime_hours(battery.percent), battery.charging,
        rec_gap_ms));
  } else {
    ok = status_bundle_accept_frame(micband_status::format_status_unavailable(
        g_status_bundle.frames[g_status_bundle.count], kStatusFrameBufferSize,
        MICBAND_FW_VERSION, MICBAND_HW_REV, rec_gap_ms));
  }
  ok = ok && status_bundle_accept_frame(micband_status::format_features(
      g_status_bundle.frames[g_status_bundle.count], kStatusFrameBufferSize,
      caps));
  if (full) {
    /* Settings and diagnostics are authenticated but separate: each frame is
     * independently parseable by old/new Apps and <=182 bytes at all values. */
    int buzzer_level = -1;
#ifdef MICBAND_HW_V2
    if (g_buzzer_config_ready) buzzer_level = micband_sf32_buzzer_level();
#endif
    ok = ok && status_bundle_accept_frame(micband_status::format_settings(
        g_status_bundle.frames[g_status_bundle.count], kStatusFrameBufferSize,
        g_night_shutdown_enabled, g_night_start_minute, g_night_end_minute,
        g_vad_gate_enabled, kShortMarkMs / 1000u, buzzer_level, true));
    ok = ok && status_bundle_accept_frame(micband_status::format_diag(
        g_status_bundle.frames[g_status_bundle.count], kStatusFrameBufferSize,
        micband_sf32_power_charge_hw_state_name(micband_sf32_power_charge_hw_state()),
        micband_sf32_power_charge_cc_applied_ma(),
        micband_sf32_power_charge_ovp_latched(), g_boot_hold_s,
        micband_sf32_millis() / 1000u, ble.connected && ble.notify_enabled,
        auth_session_matches_current(), ble.conn_generation));
  }
  if (!ok || g_status_bundle.count == 0u) {
    g_status_bundle.count = 0;
    return false;
  }
  const uint32_t now = micband_sf32_millis();
  g_status_bundle.generation = generation;
  g_status_bundle.deadline_ms = now + kStatusBundleDeadlineMs;
  g_status_bundle.next_try_ms = 0;
  g_status_bundle.active = true;
  return true;
}

bool send_device_status(void) {
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation == 0u) return false;
  const rt_base_t level = rt_hw_interrupt_disable();
  g_status_bundle.requested_generation = ble.conn_generation;
  g_status_bundle.request_pending = true;
  rt_hw_interrupt_enable(level);
  return true;
}

void status_bundle_tick(void) {
  bool requested = false;
  uint32_t requested_generation = 0;
  const rt_base_t level = rt_hw_interrupt_disable();
  if (g_status_bundle.request_pending) {
    requested = true;
    requested_generation = g_status_bundle.requested_generation;
    g_status_bundle.request_pending = false;
  }
  rt_hw_interrupt_enable(level);

  if (requested) {
    g_status_bundle.active = false;
    if (!build_status_bundle(requested_generation)) {
      rt_kprintf("[micband] status bundle build dropped gen=%lu\n",
                 (unsigned long)requested_generation);
    }
  }
  if (!g_status_bundle.active) return;

  const uint32_t now = micband_sf32_millis();
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation != g_status_bundle.generation ||
      static_cast<int32_t>(now - g_status_bundle.deadline_ms) >= 0) {
    rt_kprintf("[micband] status bundle dropped index=%u/%u gen=%lu current=%lu\n",
               (unsigned)g_status_bundle.index, (unsigned)g_status_bundle.count,
               (unsigned long)g_status_bundle.generation,
               (unsigned long)ble.conn_generation);
    g_status_bundle.active = false;
    return;
  }
  /* Physical input/repair and orderly shutdown always win. This function never
   * waits, touches storage/display, or runs on the recording worker. */
  if (g_pair_reset_in_progress || g_idea_toggle_requested || g_shutdown_requested ||
      micband_sf32_power_orderly_shutdown_in_progress()) {
    return;
  }
  if (g_status_bundle.next_try_ms != 0 &&
      static_cast<int32_t>(now - g_status_bundle.next_try_ms) < 0) return;
  if (g_status_bundle.index >= g_status_bundle.count) {
    g_status_bundle.active = false;
    return;
  }
  const char *frame = g_status_bundle.frames[g_status_bundle.index];
  const size_t len = strlen(frame);
  if (len == 0u || len > kStatusFramePayloadMax) {
    g_status_bundle.active = false;
    return;
  }
  /* MTU may still be 23 briefly after CCCD. Wait within the same fixed bundle
   * deadline rather than consuming retry budget on a frame that cannot fit yet. */
  if (control_payload_limit() < len) {
    g_status_bundle.next_try_ms = now + kStatusFrameRetryMs;
    return;
  }
  const MicbandSf32BleNotifyResult result = try_notify_json(frame);
  if (result == MICBAND_SF32_BLE_NOTIFY_OK) {
    g_status_bundle.index += 1u;
    g_status_bundle.attempts = 0;
    g_status_bundle.next_try_ms = now + kStatusFrameRetryMs;
    if (g_status_bundle.index >= g_status_bundle.count) {
      g_status_bundle.active = false;
    }
    return;
  }
  g_status_bundle.attempts += 1u;
  if (g_status_bundle.attempts >= kStatusFrameRetryMax) {
    rt_kprintf("[micband] status bundle retry exhausted index=%u result=%d\n",
               (unsigned)g_status_bundle.index, (int)result);
    g_status_bundle.active = false;
    return;
  }
  g_status_bundle.next_try_ms = now + kStatusFrameRetryMs;
}

void queue_device_event(bool battery_available,
                        bool charging,
                        uint8_t percent,
                        bool full) {
  uint32_t next_seq = g_pending_device_event.seq + 1u;
  if (next_seq == 0) next_seq = 1;
  g_pending_device_event.pending = true;
  g_pending_device_event.battery_available = battery_available;
  g_pending_device_event.charging = charging;
  g_pending_device_event.full = full;
  g_pending_device_event.percent = percent > 100 ? 100 : percent;
  g_pending_device_event.seq = next_seq;
  /* 状态事件只负责排队；广播启停由 BLE 状态机唯一管理。充电采样若在
   * repair 的 stop/start 窗口直接 start，会与 SDK 自动恢复竞争并让设备隐身。 */
}

void flush_device_event(void) {
  if (!g_pending_device_event.pending || !auth_transfer_allowed()) return;
  char json[128];
  if (g_pending_device_event.battery_available) {
    fmt(json,
        sizeof(json),
        "{\"type\":\"device_event\",\"seq\":%lu,\"charging\":%s,"
        "\"battery_percent\":%u,\"full\":%s}",
        (unsigned long)g_pending_device_event.seq,
        g_pending_device_event.charging ? "true" : "false",
        (unsigned)g_pending_device_event.percent,
        g_pending_device_event.full ? "true" : "false");
  } else {
    fmt(json,
        sizeof(json),
        "{\"type\":\"device_event\",\"seq\":%lu,\"charging\":%s}",
        (unsigned long)g_pending_device_event.seq,
        g_pending_device_event.charging ? "true" : "false");
  }
  if (try_notify_json(json) == MICBAND_SF32_BLE_NOTIFY_OK) {
    g_pending_device_event.pending = false;
  }
}

uint32_t duration_ms_for_samples(uint64_t samples) {
  return static_cast<uint32_t>((samples * 1000ULL) / micband::kSampleRate);
}

uint32_t segment_dropped_samples(const SegmentState &s) {
  return s.dropped_samples_base +
      (s.open ? (g_pcm_ring_dropped - s.dropped_counter_start) : 0U);
}

uint32_t segment_rec_gap_samples(const SegmentState &s) {
  return s.rec_gap_samples_base +
      (s.open ? (g_pcm_write_gap_samples - s.rec_gap_counter_start) : 0U);
}

uint32_t segment_peak_q15(const SegmentState &s) {
  return s.peak_abs > 32767U ? 32767U : s.peak_abs;
}

uint32_t segment_p95_q15(const SegmentState &s) {
  uint64_t histogram_samples = 0;
  for (uint32_t bin = 0; bin < 64; ++bin) histogram_samples += s.quality_histogram[bin];
  uint32_t current_p95 = 0;
  if (histogram_samples > 0) {
    const uint64_t target = (histogram_samples * 95ULL + 99ULL) / 100ULL;
    uint64_t cumulative = 0;
    for (uint32_t bin = 0; bin < 64; ++bin) {
      cumulative += s.quality_histogram[bin];
      if (cumulative >= target) {
        current_p95 = ((bin + 1U) * 32768U / 64U) - 1U;
        break;
      }
    }
  }
  const uint32_t combined = current_p95 > s.restored_p95_abs
      ? current_p95 : s.restored_p95_abs;
  return combined > 32767U ? 32767U : combined;
}

uint32_t segment_clipping_ppm(const SegmentState &s) {
  if (s.quality_samples == 0) return 0;
  return static_cast<uint32_t>((s.limiter_samples * 1000000ULL) / s.quality_samples);
}

void record_segment_quality(SegmentState &s, int16_t sample, bool limited) {
  const int32_t value = static_cast<int32_t>(sample);
  const uint32_t magnitude = static_cast<uint32_t>(value < 0 ? -value : value);
  const uint32_t bin = (magnitude >= 32768U) ? 63U : (magnitude * 64U / 32768U);
  s.quality_histogram[bin] += 1U;
  s.quality_samples += 1ULL;
  if (limited) s.limiter_samples += 1ULL;
  if (magnitude > s.peak_abs) s.peak_abs = magnitude;
}

uint64_t hour_encoded_samples(const SegmentState &s) {
  return s.hour_base_samples + s.source_samples;
}

uint64_t hour_recorded_samples(const SegmentState &s) {
  return hour_encoded_samples(s) + s.frame_samples;
}

uint64_t capture_start_ts(const SegmentState &s) {
  return s.first_sample_ts > 0 ? s.first_sample_ts : s.start_ts;
}

// ---- VAD span 记账(仅 g_segment;生命周期绑定段:开段重置/恢复,关段截断) ----

// Optional cuts grow backwards in the unused span slots. Normal VAD spans always win.
static uint32_t g_pause_tail = 0;
constexpr uint32_t kMaxPauseCuts = 8;
static uint64_t g_expected_sample = 0;

void span_begin(uint64_t now) {
  if (g_span_open || g_span_count >= kVadMaxSpans) return;
  const uint64_t src = now > g_segment.start_ts ? now - g_segment.start_ts : 0;
  g_span_src_ms[g_span_count] =
      src > 0xffffffffULL ? 0xffffffffUL : static_cast<uint32_t>(src);
  g_span_dur_ms[g_span_count] = 0;
  g_span_open_base_samples = hour_recorded_samples(g_segment);
  g_span_open = true;
}

void span_end(void) {
  if (!g_span_open) return;
  const uint64_t fed = hour_recorded_samples(g_segment);
  const uint64_t dur = fed > g_span_open_base_samples
      ? duration_ms_for_samples(fed - g_span_open_base_samples) : 0;
  if (dur > 0 && g_span_count < kVadMaxSpans) {
    g_span_dur_ms[g_span_count] = static_cast<uint32_t>(dur);
    g_span_count += 1;
  }
  g_span_open = false;
}

// spans 文本 "src:dur,src:dur,..."(十进制 ms 对)。out_len 不足时截尾整对丢弃
// (宁可少报尾部 span,不可输出半对脏数据)。返回写入长度。
size_t build_spans_text(char *out, size_t out_len) {
  if (!out || out_len == 0) return 0;
  size_t n = 0;
  out[0] = 0;
  for (uint32_t i = 0; i < g_span_count; ++i) {
    char pair[32];
    fmt(pair, sizeof(pair), "%s%lu:%lu",
        i > 0 ? "," : "",
        (unsigned long)g_span_src_ms[i],
        (unsigned long)g_span_dur_ms[i]);
    const size_t pair_len = strlen(pair);
    if (n + pair_len + 1 > out_len) {
      rt_kprintf("[micband] spans text truncated at %lu/%lu\n",
                 (unsigned long)i, (unsigned long)g_span_count);
      break;
    }
    memcpy(out + n, pair, pair_len + 1);
    n += pair_len;
  }
  return n;
}

// 从 .start JSON 解析 "spans":"a:b,c:d" 回填 span 表(重启续录恢复)。
// parse_json_string_value 以逗号为终止符不可用,这里逐字符扫到闭引号。
void parse_spans_from_start_json(const char *text) {
  g_span_count = 0;
  if (!text) return;
  const char *p = strstr(text, "\"spans\":\"");
  if (!p) return;
  p += 9;
  while (*p && *p != '"' && g_span_count < kVadMaxSpans) {
    uint64_t src = 0;
    uint64_t dur = 0;
    bool saw = false;
    while (*p >= '0' && *p <= '9') { saw = true; src = src * 10 + (*p - '0'); p++; }
    if (!saw || *p != ':') break;
    p++;
    saw = false;
    while (*p >= '0' && *p <= '9') { saw = true; dur = dur * 10 + (*p - '0'); p++; }
    if (!saw) break;
    g_span_src_ms[g_span_count] = static_cast<uint32_t>(src);
    g_span_dur_ms[g_span_count] = static_cast<uint32_t>(dur);
    g_span_count += 1;
    if (*p == ',') p++;
  }
}

bool read_storage_text(const char *path, char *out, size_t out_len, bool require_close = false) {
  if (!path || !out || out_len == 0) return false;
  MicbandSf32File file;
  if (!micband_sf32_storage_open_read(path, &file)) return false;
  const int32_t n = micband_sf32_storage_read(&file, out, out_len - 1);
  const bool closed = micband_sf32_storage_close(&file);
  if (n < 0 || (require_close && !closed)) return false;
  out[n] = 0;
  return !require_close || (strlen(out) == size_t(n) && size_t(n) < out_len - 1);
}

bool parse_json_u64_value(const char *text, const char *key, uint64_t *value) {
  if (!text || !key || !value) return false;
  const char *p = strstr(text, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == '"' || *p == ':' || *p == '=') p++;
  uint64_t parsed = 0;
  bool saw_digit = false;
  while (*p >= '0' && *p <= '9') {
    saw_digit = true;
    parsed = parsed * 10ULL + static_cast<uint64_t>(*p - '0');
    p++;
  }
  if (!saw_digit) return false;
  *value = parsed;
  return true;
}

bool parse_json_string_value(const char *text, const char *key, char *out, size_t out_len) {
  if (!text || !key || !out || out_len == 0) return false;
  const char *p = strstr(text, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == ':' || *p == '=' || *p == '"') p++;
  size_t n = 0;
  while (*p && *p != '"' && *p != ',' && *p != '}' && n + 1 < out_len) {
    out[n++] = *p++;
  }
  out[n] = 0;
  return n > 0;
}

bool valid_epoch_ms(uint64_t epoch_ms) {
  return epoch_ms >= 1704067200000ULL && epoch_ms <= 4102444800000ULL;
}

bool persist_clock_state(bool force = false) {
  if (!g_storage_ready) return false;
  const uint64_t epoch_ms = micband_sf32_clock_epoch_ms();
  if (!valid_epoch_ms(epoch_ms)) return false;

  const uint32_t now_ms = micband_sf32_millis();
  if (!force && g_clock_persist_last_ms != 0 &&
      now_ms - g_clock_persist_last_ms < kProgressPersistMs) {
    return true;
  }
  g_clock_persist_last_ms = now_ms;

  char text[96];
  fmt(text,
      sizeof(text),
      "{\"epoch_ms\":%llu,\"source\":\"app_epoch_ms\"}\n",
      static_cast<unsigned long long>(epoch_ms));
  return micband_sf32_storage_write_text(kClockStatePath, text);
}

bool restore_clock_from_storage(void) {
  if (valid_epoch_ms(micband_sf32_clock_epoch_ms())) return true;
  char text[128];
  if (!read_storage_text(kClockStatePath, text, sizeof(text))) return false;

  uint64_t epoch_ms = 0;
  if (!parse_json_u64_value(text, "epoch_ms", &epoch_ms) || !valid_epoch_ms(epoch_ms)) {
    return false;
  }
  micband_sf32_clock_set_epoch_ms(epoch_ms);
  rt_kprintf("[micband] restored clock from TF epoch_s=%lu ms=%lu\n",
             static_cast<unsigned long>(epoch_ms / 1000ULL),
             static_cast<unsigned long>(epoch_ms % 1000ULL));
  return true;
}

uint32_t ogg_crc_update(uint32_t crc, const uint8_t *data, size_t len);

bool recording_read_busy() {
  const rt_base_t level = rt_hw_interrupt_disable();
  const bool busy = g_pcm_ring_count > micband::kSampleRate / 8u || g_idea_toggle_requested ||
      g_pair_reset_in_progress || g_pending_sync_now.generation || g_shutdown_requested ||
      g_storage_operation_in_progress || g_ota_seal_state != OTA_SEAL_IDLE;
  rt_hw_interrupt_enable(level);
  return busy;
}

// Existing recordings are read sequentially. Verify framing in the same pass.
struct RecordingRead {
  MicbandSf32File file;
  uint32_t bytes, crc, page_crc, serial, next;
  uint8_t header[27 + kOggMaxSegments];
  uint32_t used, remaining;
  uint32_t audio_packets;
  bool eos;

  uint32_t field(unsigned at) const {
    return uint32_t(header[at]) | (uint32_t(header[at + 1]) << 8) |
        (uint32_t(header[at + 2]) << 16) | (uint32_t(header[at + 3]) << 24);
  }

  // 1 I/O failure, 0 incomplete, 1 more, 2 clean EOF.
  int step() {
    uint8_t buf[4096];
    const int32_t n = micband_sf32_storage_read(&file, buf, sizeof(buf));
    if (n < 0) return -1;
    if (n == 0) return !remaining && !used && (audio_packets || eos) ? 2 : 0;
    if (uint32_t(n) > UINT32_MAX - bytes) return 0;
    crc = g_crc32.update(crc, buf, n);
    bytes += n;
    for (int32_t i = 0; i < n;) {
      if (remaining) {
        const uint32_t take = remaining < uint32_t(n - i) ? remaining : uint32_t(n - i);
        page_crc = ogg_crc_update(page_crc, buf + i, take);
        remaining -= take;
        i += take;
      } else {
        header[used++] = buf[i++];
        if (used < 27 || used < 27u + header[26]) continue;
        if (memcmp(header, "OggS", 4) || header[4] || (header[5] & ~6u) ||
            (header[26] && header[used - 1] == 255)) return 0;
        if (header[5] & 2) {
          serial = field(14);
          next = 0;
        } else if (!next || eos || field(14) != serial) return 0;
        if (field(18) != next++) return 0;
        eos = header[5] & 4;
        for (uint32_t j = 27; j < used; ++j) {
          remaining += header[j];
          if (next > 2 && header[j] < 255) ++audio_packets;
        }
        const uint8_t zero[4] = {};
        page_crc = ogg_crc_update(0, header, 22);
        page_crc = ogg_crc_update(page_crc, zero, sizeof(zero));
        page_crc = ogg_crc_update(page_crc, header + 26, used - 26);
        used = 0;
      }
      if (!remaining && field(22) != page_crc) return 0;
    }
    return 1;
  }
};
bool seed_existing_audio_file(SegmentState &s, const char *legacy, bool for_sync) {
  RecordingRead read = {};
  if (!micband_sf32_storage_open_read(s.audio_path, &read.file)) return false;
  int status;
  do {
    status = read.step();
    // A large prefix cannot hold up newly captured audio. Continue in a new part.
    if (status == 1 && recording_read_busy()) status = 0;
  } while (status == 1);
  if (!micband_sf32_storage_close(&read.file) || status != 2) return false;
  if (!legacy && !for_sync && read.eos) return false;
  if (legacy) {
    // Without a progress marker, stale sidecars can describe buffered packets
    // that never reached storage. Only resume a matching run of full frames.
    uint64_t duration, first, quality;
    const uint64_t samples = uint64_t(read.audio_packets) * kOpusFrameSamples;
    if (!samples || !strstr(legacy, "}") ||
        !parse_json_u64_value(legacy, "\"start_ts\"", &first) || first < s.start_ts ||
        first - s.start_ts >= kSf32SegmentMs ||
        !parse_json_u64_value(legacy, "\"duration_ms\"", &duration) ||
        duration > kSf32SegmentMs || duration != duration_ms_for_samples(samples) ||
        (parse_json_u64_value(legacy, "\"quality_samples\"", &quality) && quality != samples)) return false;
  }
  s.data_bytes = read.bytes;
  s.crc = read.crc;
  return true;
}

struct RecordingRecovery {
  RecordingRead read;
  char cursor[64];
  bool reading;
  uint64_t slot;
  bool done;

  bool stop() {
    if (!reading) return true;
    reading = false;
    return micband_sf32_storage_close(&read.file);
  }
};
RecordingRecovery g_recovery = {};

bool recording_name_busy(const char *name) {
  const rt_base_t level = rt_hw_interrupt_disable();
  bool busy = (g_transfer_state.active && !strcmp(name, g_transfer_state.segment.name)) ||
      !strcmp(name, g_last_transfer_name) ||
      ((g_pending_ack.pending || g_pending_ack.in_progress) && !strcmp(name, g_pending_ack.name));
  for (const auto &entry : g_transfer_skips) {
    if (entry.used && !strcmp(entry.name, name)) busy = true;
  }
  rt_hw_interrupt_enable(level);
  return busy;
}

bool protected_recording(const char *name) {
  return !strcmp(name, g_segment.name) || (g_idea.open && !strcmp(name, g_idea.name)) ||
      (g_recovery.reading && !strcmp(name, g_recovery.cursor)) ||
      (g_ack_persist_blocked && !strcmp(name, g_pending_ack.name)) || recording_name_busy(name);
}

const MicbandSf32PrunePolicy recording_prune_policy = {
  []() {
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool changed = g_retention.changed;
    g_retention.changed = false;
    rt_hw_interrupt_enable(level);
    return changed;
  },
  [](const char *name) {
    const rt_base_t level = rt_hw_interrupt_disable();
    auto order = protected_recording(name) ? MICBAND_PRUNE_KEEP : MICBAND_PRUNE_NORMAL;
    for (uint32_t i = 0; order == MICBAND_PRUNE_NORMAL && i < g_retention.count; ++i) {
      if (!strcmp(name, g_retention.names[i])) order = MICBAND_PRUNE_DEFER;
    }
    rt_hw_interrupt_enable(level);
    return order;
  },
  [](const char *name) {
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool ok = !g_retention.changed && !protected_recording(name);
    if (ok) g_retention.claimed = name;
    rt_hw_interrupt_enable(level);
    return ok;
  },
  []() {
    const rt_base_t level = rt_hw_interrupt_disable();
    g_retention.claimed = nullptr;
    rt_hw_interrupt_enable(level);
  }
};

// Unpublished slots. Each carries its own complete mapping. The filesystem
// can commit the audio directory entry independently of either sidecar.
struct RecordingProof {
  static constexpr size_t header = 30;
  char text[header + kStartJsonCapacity + 1];
  bool in_start, formal;
  char *json() { return text + header; }

  uint32_t checksum() {
    const uint32_t prefix = g_crc32.update(0, (const uint8_t *)text, 21);
    return g_crc32.update(prefix, (const uint8_t *)json(), strlen(json()));
  }

  void stamp(uint32_t bytes, uint32_t crc) {
    char part[22];
    fmt(part, sizeof(part), "P2:%08lx:%08lx:", (unsigned long)bytes, (unsigned long)crc);
    memcpy(text, part, 21);
    char tail[10];
    fmt(tail, sizeof(tail), "%08lx\n", (unsigned long)checksum());
    memcpy(text + 21, tail, 9);
  }

  bool valid(uint32_t size) {
    const size_t n = strlen(text);
    if (n <= header + 2 || n >= header + kStartJsonCapacity ||
        text[header] != '{' || text[n-2] != '}' || text[n-1] != '\n') return false;
    char head[13], tail[10];
    fmt(head, sizeof(head), "P2:%08lx:", (unsigned long)size);
    fmt(tail, sizeof(tail), "%08lx\n", (unsigned long)checksum());
    return !memcmp(head, text, 12) && text[20] == ':' && !memcmp(text+21, tail, 9);
  }

  bool matches(uint32_t crc) const {
    char value[9];
    fmt(value, sizeof(value), "%08lx", (unsigned long)crc);
    return !memcmp(text+12, value, 8);
  }

  bool identifies(const char *name, uint64_t &slot) {
    char stored[64];
    return parse_json_string_value(json(), "\"name\"", stored, sizeof(stored)) &&
        !strcmp(stored, name) && parse_json_u64_value(json(), "slot_start_ts", &slot) &&
        valid_epoch_ms(slot);
  }

  bool slot_matches(const char *name, uint64_t slot) {
    uint64_t first;
    if (!parse_json_u64_value(json(), "\"start_ts\"", &first) ||
        first < slot || first - slot >= kSf32SegmentMs) return false;
    const LocalDateTime dt = local_time_from_epoch_ms(slot);
    char stem[32];
    fmt(stem, sizeof(stem), "%u.%u.%02u", dt.month, dt.day, dt.hour);
    const size_t len = strlen(stem);
    if (strncmp(name, stem, len)) return false;
    const char *part = name + len;
    if (!strncmp(part, "_idea", 5)) {
      char suffix[24];
      fmt(suffix, sizeof(suffix), "_idea%02u%02u.opus", dt.minute, unsigned(slot / 1000 % 60));
      return first == slot && !strcmp(part, suffix);
    }
    if (slot != hour_floor_ms(slot)) return false;
    return !strcmp(part, ".opus") || (strlen(part) == 9 && *part == '_' &&
        strspn(part+1, "0123456789") == 3 && strncmp(part+1, "000", 3) &&
        !strcmp(part+4, ".opus"));
  }

  // Keep a matching proof throughout conversion to the public JSON format.
  bool formalize(const char *work, const char *start) {
    return formal || ((!in_start || micband_sf32_storage_write_text(work, text)) &&
                  micband_sf32_storage_write_text(start, json()));
  }

  // Both slots, if applicable, must agree on a single exact identity.
  bool load(const char *work, const char *start, uint32_t size) {
    if (!read_storage_text(work, text, sizeof(text), true)) return false;
    RecordingProof other = {};
    const int present = micband_sf32_storage_path_status(start);
    if (present < 0 || (present && !read_storage_text(start, other.text, sizeof(other.text), true)))
      return false;
    if (valid(size)) {
      formal = !strcmp(other.text, json());
      return !other.valid(size) || !strcmp(text, other.text);
    }
    if (!other.valid(size)) return false;
    *this = other;
    in_start = true;
    return true;
  }
};

// One failed progress write may have reached disk. Only the same verified
// audio and mapping can settle it before another recording takes over.
struct RecordingGap {
  uint64_t slot;
  char name[64];
  uint32_t bytes, crc, through, proof_crc;

  bool matches(uint64_t start, const char *file, uint32_t size, uint32_t audio_crc,
               RecordingProof &proof) const {
    return bytes && slot == start && bytes == size && crc == audio_crc &&
        !strcmp(name, file) && proof_crc == proof.checksum();
  }
} g_recording_gap = {};

// Worker only. A clock rollback must not make a previously exposed part active again.
static uint64_t g_last_closed_hour_ms = 0;
// Worker only. Keep observation coverage separate from the exact hour of a reused recording.
static uint64_t g_silence_from_ms = 0;
static uint64_t g_recorded_slot_ms = 0;

// Public and checkpointed names are immutable. An unpublished progress
// marker can be resumed only after its audio and timestamps are checked.
bool select_open_recording_part(uint64_t slot, char *name, size_t name_size,
                                bool fresh_part, unsigned &stat_errors, unsigned *next = nullptr,
                                bool *verify_gap = nullptr) {
  const LocalDateTime start = local_time_from_epoch_ms(slot);
  // Reclamation may have freed a lower number. Try the failed part once
  // before normal allocation, with the same CRC, ACK and existence checks.
  const char *preferred = !fresh_part && slot == g_recording_gap.slot &&
      g_recording_gap.bytes && strchr(g_recording_gap.name, '_') ? g_recording_gap.name : nullptr;
  for (unsigned index = next ? *next : 0; index <= 1000; ++index) {
    if (next) *next = index + 1;
    if (verify_gap) *verify_gap = index == 0;
    if (index == 0) {
      if (!preferred) continue;
      fmt(name, name_size, "%s", preferred);
    } else if (index == 1) {
      fmt(name, name_size, "%u.%u.%02u.opus", start.month, start.day, start.hour);
    } else {
      fmt(name, name_size, "%u.%u.%02u_%03u.opus", start.month, start.day, start.hour, index - 1);
      if (preferred && !strcmp(name, preferred)) continue;
    }
    char path[kMaxPath];
    // An already public file stays immutable, including legacy progress.
    fmt(path, sizeof(path), "%s/%s.crc", kStorageRoot, name);
    const int crc_status = micband_sf32_storage_path_status(path);
    if (crc_status < 0 && ++stat_errors > 1) return false;
    if (crc_status) continue;
    // Low-space pruning can remove the sidecar but leave the durable ACK.
    // Reusing that filename would make the new audio ineligible for transfer.
    const int ack_status = micband_sf32_storage_acked_name_status(kStorageRoot, name);
    if (ack_status < 0) return false;
    if (ack_status) continue;
    // A sidecar left without its audio still reserves the part. The lazy
    // sync path must keep looking instead of treating that gap as the end.
    fmt(path, sizeof(path), "%s/%s.start", kStorageRoot, name);
    const int side = micband_sf32_storage_path_status(path);
    if (fresh_part && side > 0) continue;
    if (index && !fresh_part && !side) return true;
    if (side >= 0) {
      fmt(path, sizeof(path), "%s/%s", kStorageRoot, name);
      const int audio = micband_sf32_storage_path_status(path);
      if (audio >= 0) {
        if (fresh_part ? !audio : audio) return true;
        continue;
      }
    }
    if (++stat_errors > 1) return false;
  }
  return false;
}

// A skipped name stays untouched. A failed write stops this attempt.
bool restore_current_hour_progress(SegmentState &s, bool &skip, bool for_sync,
                                   unsigned &stat_errors, bool &recovers_gap, bool retry_only,
                                   bool &seal_full_gap, RecordingProof &proof) {
  skip = true;
  if (recording_name_busy(s.name) ||
      (g_recovery.reading && !strcmp(g_recovery.cursor, s.name))) return true;
  char work[kMaxPath];
  fmt(work, sizeof(work), "%s/%s.wip", kStorageRoot, s.name);
  uint32_t size = 0, marker = 0;
  const int audio = micband_sf32_storage_path_size(s.audio_path, &size);
  const int growing = micband_sf32_storage_path_size(work, &marker);
  if (audio < 0 || growing < 0) return ++stat_errors <= 1;
  if (!audio) { skip = marker != 0; return true; }
  // After a full part, keep its verified proof while looking for an unused name.
  if (seal_full_gap || (retry_only && (!growing || strcmp(s.name, g_recording_gap.name)))) return true;
  proof = {};
  char *start_json = proof.json();
  if (growing) {
    // Large marked files belong to the cooperative recovery pass.
    if (!size || size > 64 * 1024 || !proof.load(work, s.start_path, size)) return true;
    // A sealed pair awaiting publication belongs to the recovery pass.
    if (proof.formal) return true;
  } else if (!read_storage_text(s.start_path, start_json, kStartJsonCapacity + 1, true) ||
             start_json[0] != '{') return true;
  uint64_t checkpoint, slot = 0;
  if (!for_sync && parse_json_u64_value(start_json, "checkpoint_slot", &checkpoint) &&
      checkpoint == s.start_ts) return true;
  if (!proof.identifies(s.name, slot) || slot != s.start_ts ||
      !seed_existing_audio_file(s, growing ? nullptr : start_json, for_sync) ||
      s.data_bytes != size || (growing && !proof.matches(s.crc))) return true;
  recovers_gap = growing && g_recording_gap.matches(slot, s.name, size, s.crc, proof);
  if (retry_only && !recovers_gap) return true;
  if (&s == &g_segment) parse_spans_from_start_json(start_json);
  if (growing && !for_sync && g_span_count == kVadMaxSpans) {
    // All mappings in a restored proof are closed. A new frame needs its own span.
    g_span_count = 0;
    seal_full_gap = recovers_gap;
    recovers_gap = false;
    return true;
  }
  skip = false;
  if (!growing) {
    proof.stamp(size, s.crc);
    if (!micband_sf32_storage_write_text(work, proof.text)) return false;
  } else if (for_sync) {
    if (!proof.formalize(work, s.start_path)) return false;
  } else if (proof.in_start) {
    if ((marker <= RecordingProof::header || marker >= sizeof(proof.text) - 1) &&
        !micband_sf32_storage_write_text(work, proof.text))
      return false;
  } else if (!micband_sf32_storage_write_text(s.start_path, proof.json())) {
    return false;
  }
  s.progress_in_work = !proof.in_start;

  uint64_t duration_ms = 0;
  if (parse_json_u64_value(start_json, "duration_ms", &duration_ms)) {
    const uint64_t max_ms = kSf32SegmentMs;
    if (duration_ms > max_ms) duration_ms = max_ms;
    s.hour_base_samples =
        (duration_ms * static_cast<uint64_t>(micband::kSampleRate)) / 1000ULL;
  }

  uint64_t first_sample_ts = 0;
  if (parse_json_u64_value(start_json, "start_ts", &first_sample_ts)) {
    s.first_sample_ts = first_sample_ts;
  }
  parse_json_string_value(start_json,
                          "start_ts_source",
                          s.start_ts_source,
                          sizeof(s.start_ts_source));

  uint64_t value = 0;
  if (parse_json_u64_value(start_json, "rec_gap_ms", &value)) {
    s.rec_gap_samples_base = static_cast<uint32_t>(
        (value * static_cast<uint64_t>(micband::kSampleRate)) / 1000ULL);
  }
  if (parse_json_u64_value(start_json, "dropped_samples", &value)) {
    s.dropped_samples_base = static_cast<uint32_t>(value);
  }
  if (parse_json_u64_value(start_json, "quality_samples", &value)) {
    s.quality_samples = value;
  }
  if (parse_json_u64_value(start_json, "limiter_samples", &value)) {
    s.limiter_samples = value;
  }
  if (parse_json_u64_value(start_json, "p95_q15", &value)) {
    s.restored_p95_abs = static_cast<uint32_t>(value > 32767ULL ? 32767ULL : value);
  }
  if (parse_json_u64_value(start_json, "peak_q15", &value)) {
    s.peak_abs = static_cast<uint32_t>(value > 32767ULL ? 32767ULL : value);
  }

  // VAD spans 恢复:重启续录不丢已有映射表。旧固件(或丢边车)的
  // 既有音频没有 spans——它是连续录制,合成单个 span 覆盖全部已恢复时长,
  // 保 App 侧文件轴→墙钟轴映射不断裂。
  if (&s == &g_segment) {
    if (g_span_count == 0 && s.hour_base_samples > 0) {
      const uint64_t src = s.first_sample_ts > s.start_ts
          ? s.first_sample_ts - s.start_ts : 0;
      g_span_src_ms[0] = src > 0xffffffffULL ? 0xffffffffUL : static_cast<uint32_t>(src);
      g_span_dur_ms[0] = duration_ms_for_samples(s.hour_base_samples);
      g_span_count = 1;
      rt_kprintf("[micband] synthesized continuity span for restored hour %s dur=%lu\n",
                 s.name, (unsigned long)g_span_dur_ms[0]);
    }
  }

  if (s.hour_base_samples > 0 || s.data_bytes) {
    rt_kprintf("[micband] restored hour progress %s duration_ms=%lu size=%lu\n",
               s.name,
               (unsigned long)duration_ms_for_samples(s.hour_base_samples),
               (unsigned long)s.data_bytes);
  }
  return true;
}

void write_le64(uint8_t *out, size_t offset, uint64_t value) {
  for (size_t i = 0; i < 8; ++i) {
    out[offset + i] = static_cast<uint8_t>((value >> (8 * i)) & 0xff);
  }
}

uint32_t ogg_crc_update(uint32_t crc, const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    crc ^= static_cast<uint32_t>(data[i]) << 24;
    for (uint32_t bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80000000UL) ? (crc << 1) ^ 0x04c11db7UL : (crc << 1);
    }
  }
  return crc;
}

uint32_t ogg_packet_segments(size_t len) {
  return static_cast<uint32_t>(len / 255) + 1;
}

bool write_ogg_page(SegmentState &s,
                    uint8_t header_type,
                    int64_t granulepos,
                    const uint8_t *body,
                    uint32_t body_len,
                    const uint8_t *lacing,
                    uint32_t segments) {
  if (segments > kOggMaxSegments) return false;

  uint8_t header[27 + kOggMaxSegments] = {0};
  memcpy(header, "OggS", 4);
  header[4] = 0;
  header[5] = header_type;
  write_le64(header, 6, static_cast<uint64_t>(granulepos));
  micband::writeLe32(header, 14, s.ogg_serial);
  micband::writeLe32(header, 18, s.ogg_page_sequence++);
  micband::writeLe32(header, 22, 0);
  header[26] = static_cast<uint8_t>(segments);
  if (segments > 0) memcpy(header + 27, lacing, segments);

  uint32_t checksum = 0;
  checksum = ogg_crc_update(checksum, header, 27 + segments);
  checksum = ogg_crc_update(checksum, body, body_len);
  micband::writeLe32(header, 22, checksum);

  if (!write_all(s.file, header, 27 + segments)) return false;
  if (body_len > 0 && !write_all(s.file, body, body_len)) return false;
  s.crc = g_crc32.update(s.crc, header, 27 + segments);
  if (body_len > 0) s.crc = g_crc32.update(s.crc, body, body_len);
  s.data_bytes += 27 + segments + body_len;
  return true;
}

bool write_ogg_single_packet_page(SegmentState &s,
                                  const uint8_t *data,
                                  uint32_t len,
                                  int64_t granulepos,
                                  uint8_t header_type) {
  const uint32_t segments = ogg_packet_segments(len);
  if (segments > kOggMaxSegments) return false;

  uint8_t lacing[kOggMaxSegments] = {0};
  uint32_t remaining = len;
  for (uint32_t i = 0; i < segments; ++i) {
    lacing[i] = remaining >= 255 ? 255 : static_cast<uint8_t>(remaining);
    remaining = remaining >= 255 ? remaining - 255 : 0;
  }

  s.packets += 1;
  return write_ogg_page(s, header_type, granulepos, data, len, lacing, segments);
}

int64_t current_granulepos_48k(const SegmentState &s) {
  return static_cast<int64_t>(
      s.pre_skip_48k + (s.source_samples * kOpusGranuleRate) / micband::kSampleRate);
}

bool flush_ogg_audio_page(SegmentState &s, bool eos) {
  if (s.ogg_pending_segments == 0) {
    if (!eos) return true;
    const bool ok = write_ogg_page(s, 0x04, current_granulepos_48k(s), 0, 0, 0, 0);
    if (ok) s.eos_written = true;
    return ok;
  }
  const uint8_t header_type = eos ? 0x04 : 0x00;
  const bool ok = write_ogg_page(s,
                                 header_type,
                                 s.ogg_pending_granulepos,
                                 s.ogg_pending_body,
                                 s.ogg_pending_body_bytes,
                                 s.ogg_pending_lacing,
                                 s.ogg_pending_segments);
  s.ogg_pending_body_bytes = 0;
  s.ogg_pending_segments = 0;
  s.ogg_pending_granulepos = -1;
  if (ok && eos) s.eos_written = true;
  return ok;
}

bool append_ogg_packet(SegmentState &s, const uint8_t *data, uint32_t len, int64_t granulepos) {
  const uint32_t segments = ogg_packet_segments(len);
  if (segments > kOggMaxSegments || len > kOggBodyCapacity) return false;

  if (s.ogg_pending_segments + segments > kOggMaxSegments ||
      s.ogg_pending_body_bytes + len > kOggBodyCapacity) {
    if (!flush_ogg_audio_page(s, false)) return false;
  }

  memcpy(s.ogg_pending_body + s.ogg_pending_body_bytes, data, len);
  s.ogg_pending_body_bytes += len;
  uint32_t remaining = len;
  for (uint32_t i = 0; i < segments; ++i) {
    const uint8_t lace = remaining >= 255 ? 255 : static_cast<uint8_t>(remaining);
    s.ogg_pending_lacing[s.ogg_pending_segments++] = lace;
    remaining = remaining >= 255 ? remaining - 255 : 0;
  }
  s.ogg_pending_granulepos = granulepos;
  s.packets += 1;

  if (s.ogg_pending_body_bytes >= kOggBodyFlushBytes) {
    return flush_ogg_audio_page(s, false);
  }
  return true;
}

bool write_ogg_packet(SegmentState &s,
                      const uint8_t *data,
                      uint32_t len,
                      int64_t granulepos,
                      bool bos,
                      bool eos) {
  if (bos || eos) {
    if (!flush_ogg_audio_page(s, false)) return false;
  }
  if (bos) {
    return write_ogg_single_packet_page(s, data, len, granulepos, 0x02);
  }
  if (eos) {
    if (!append_ogg_packet(s, data, len, granulepos)) return false;
    return flush_ogg_audio_page(s, true);
  }
  return append_ogg_packet(s, data, len, granulepos);
}

bool write_opus_headers(SegmentState &s) {
  uint8_t head[19] = {0};
  memcpy(head, "OpusHead", 8);
  head[8] = 1;
  head[9] = 1;
  micband::writeLe16(head, 10, static_cast<uint16_t>(s.pre_skip_48k));
  micband::writeLe32(head, 12, micband::kSampleRate);
  micband::writeLe16(head, 16, 0);
  head[18] = 0;

  if (!write_ogg_packet(s, head, sizeof(head), 0, true, false)) return false;

  const char *vendor = "Micband SF32LB52";
  const uint32_t vendor_len = static_cast<uint32_t>(strlen(vendor));
  uint8_t tags[64] = {0};
  const uint32_t tags_len = 8 + 4 + vendor_len + 4;
  if (tags_len > sizeof(tags)) return false;
  memcpy(tags, "OpusTags", 8);
  micband::writeLe32(tags, 8, vendor_len);
  memcpy(tags + 12, vendor, vendor_len);
  micband::writeLe32(tags, 12 + vendor_len, 0);

  return write_ogg_single_packet_page(s, tags, tags_len, 0, 0x00);
}

void cleanup_opus_stream(SegmentState &s) {
  if (s.encoder) {
    opus_encoder_destroy(s.encoder);
    s.encoder = 0;
  }
}

bool init_opus_stream(SegmentState &s) {
  int opus_error = OPUS_OK;
  s.encoder = opus_encoder_create(micband::kSampleRate, 1, OPUS_APPLICATION_VOIP, &opus_error);
  if (!s.encoder || opus_error != OPUS_OK) return false;

  if (opus_encoder_ctl(s.encoder, OPUS_SET_BITRATE(kOpusBitrateBps)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_VBR(0)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_COMPLEXITY(1)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_SIGNAL(OPUS_SIGNAL_VOICE)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_LSB_DEPTH(16)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_DTX(0)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_INBAND_FEC(0)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_PACKET_LOSS_PERC(0)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_MAX_BANDWIDTH(OPUS_BANDWIDTH_WIDEBAND)) != OPUS_OK) return false;
  if (opus_encoder_ctl(s.encoder, OPUS_SET_EXPERT_FRAME_DURATION(OPUS_FRAMESIZE_20_MS)) != OPUS_OK) return false;

  opus_int32 lookahead = 0;
  if (opus_encoder_ctl(s.encoder, OPUS_GET_LOOKAHEAD(&lookahead)) == OPUS_OK && lookahead > 0) {
    const uint32_t scaled = static_cast<uint32_t>(
        (static_cast<uint64_t>(lookahead) * kOpusGranuleRate) / micband::kSampleRate);
    s.pre_skip_48k = scaled > 65535 ? 65535 : scaled;
  }

  s.ogg_serial = 0x4d420000UL ^ s.sequence ^ static_cast<uint32_t>(s.start_ts) ^
                 (s.data_bytes * 2654435761UL);
  return write_opus_headers(s);
}

bool encode_current_frame(SegmentState &s, bool eos) {
  if (!s.encoder || s.frame_samples == 0) return false;
  const uint32_t valid_samples = s.frame_samples;
  for (uint32_t i = valid_samples; i < kOpusFrameSamples; ++i) {
    s.pcm_frame[i] = 0;
  }

  const opus_int32 encoded = opus_encode(s.encoder,
                                         s.pcm_frame,
                                         kOpusFrameSamples,
                                         s.opus_packet,
                                         sizeof(s.opus_packet));
  if (encoded <= 0) return false;

  const uint64_t next_source_samples = s.source_samples + valid_samples;
  const int64_t granulepos = static_cast<int64_t>(
      s.pre_skip_48k + (next_source_samples * kOpusGranuleRate) / micband::kSampleRate);
  if (!write_ogg_packet(s,
                        s.opus_packet,
                        static_cast<uint32_t>(encoded),
                        granulepos,
                        false,
                        eos)) {
    return false;
  }

  // Keep quality in RAM until the audio page and its progress are committed.
  for (uint32_t i = 0; i < valid_samples; ++i) {
    record_segment_quality(s, s.pcm_frame[i], s.pcm_limited[i] != 0);
  }

  // 灵感双写:同一 encoder 输出 packet 追加进独立灵感 ogg 流(仅主段触发;
  // granulepos 按灵感段自身样本数累计)。写失败只损灵感段,不碰主段。
  if (&s == &g_segment && g_idea.open) {
    const uint64_t idea_next = g_idea.source_samples + valid_samples;
    const int64_t idea_gp = static_cast<int64_t>(
        g_idea.pre_skip_48k + (idea_next * kOpusGranuleRate) / micband::kSampleRate);
    if (write_ogg_packet(g_idea, s.opus_packet, static_cast<uint32_t>(encoded),
                         idea_gp, false, false)) {
      for (uint32_t i = 0; i < valid_samples; ++i) {
        record_segment_quality(g_idea, s.pcm_frame[i], s.pcm_limited[i] != 0);
      }
      g_idea.source_samples = idea_next;
    } else {
      rt_kprintf("[micband] short mark copy failed; keeping hour recording\n");
      micband_sf32_storage_close(&g_idea.file);
      g_idea.open = false;
      // Preserve the unconfirmed copy. It has no published CRC.
    }
  }

  s.source_samples = next_source_samples;
  s.frame_samples = 0;
  memset(s.pcm_frame, 0, sizeof(s.pcm_frame));
  memset(s.pcm_limited, 0, sizeof(s.pcm_limited));
  return true;
}

MicbandSf32BleNotifyResult send_file_start(const SegmentState &s) {
  // spans_parts是协议关键字段:App 据此决定等收几帧 file_spans 才回
  // ready ack,三级降级梯都必须保留(丢了它 = App 把门控文件当连续时间轴)。
  const unsigned long spans_parts =
      (unsigned long)g_transfer_state.spans_parts_total;
  char json[384];
  fmt(json,
      sizeof(json),
      "{\"type\":\"file_start\",\"name\":\"%s\","
      "\"size\":%lu,\"crc32\":%lu,\"start_ts\":%llu,"
      "\"start_ts_source\":\"%s\",\"duration_ms\":%lu,"
      "\"spans_parts\":%lu,"
      "\"quality\":[%lu,%lu,%lu,%lu,%lu]}",
      s.name,
      static_cast<unsigned long>(s.data_bytes),
      static_cast<unsigned long>(s.crc),
      static_cast<unsigned long long>(capture_start_ts(s)),
      s.start_ts_source,
      static_cast<unsigned long>(duration_ms_for_samples(hour_encoded_samples(s))),
      spans_parts,
      static_cast<unsigned long>(duration_ms_for_samples(segment_rec_gap_samples(s))),
      static_cast<unsigned long>(segment_dropped_samples(s)),
      static_cast<unsigned long>(segment_clipping_ppm(s)),
      static_cast<unsigned long>(segment_p95_q15(s)),
      static_cast<unsigned long>(segment_peak_q15(s)));
  if (strlen(json) <= control_payload_limit()) return try_notify_json_scoped(json, g_transfer_state.generation);

  // 降级顺序:先保留 start_ts_source,再考虑 quality。
  // App 的 startTsSource 白名单校验失败会作废整个 start_ts,
  // 而 quality 缺失时 App 有零值兜底,因此优先保留时间戳来源。
  rt_kprintf("[micband] file_start compacting (drop quality) len=%lu\n",
             static_cast<unsigned long>(strlen(json)));
  fmt(json,
      sizeof(json),
      "{\"type\":\"file_start\",\"name\":\"%s\","
      "\"size\":%lu,\"crc32\":%lu,\"start_ts\":%llu,"
      "\"start_ts_source\":\"%s\",\"duration_ms\":%lu,\"spans_parts\":%lu}",
      s.name,
      static_cast<unsigned long>(s.data_bytes),
      static_cast<unsigned long>(s.crc),
      static_cast<unsigned long long>(capture_start_ts(s)),
      s.start_ts_source,
      static_cast<unsigned long>(duration_ms_for_samples(hour_encoded_samples(s))),
      spans_parts);
  if (strlen(json) <= control_payload_limit()) return try_notify_json_scoped(json, g_transfer_state.generation);

  // Last-resort integrity-only frame: never make an otherwise valid recording
  // permanently untransferable because optional telemetry expanded.
  fmt(json,
      sizeof(json),
      "{\"type\":\"file_start\",\"name\":\"%s\","
      "\"size\":%lu,\"crc32\":%lu,\"start_ts\":%llu,\"duration_ms\":%lu,"
      "\"spans_parts\":%lu}",
      s.name,
      static_cast<unsigned long>(s.data_bytes),
      static_cast<unsigned long>(s.crc),
      static_cast<unsigned long long>(capture_start_ts(s)),
      static_cast<unsigned long>(duration_ms_for_samples(hour_encoded_samples(s))),
      spans_parts);
  return try_notify_json_scoped(json, g_transfer_state.generation);
}

MicbandSf32BleNotifyResult send_file_end(const SegmentState &s) {
  char json[160];
  fmt(json,
      sizeof(json),
      "{\"type\":\"file_end\",\"name\":\"%s\",\"size\":%lu,\"crc32\":%lu,"
      "\"duration_ms\":%lu}",
      s.name,
      static_cast<unsigned long>(s.data_bytes),
      static_cast<unsigned long>(s.crc),
      static_cast<unsigned long>(duration_ms_for_samples(hour_encoded_samples(s))));
  return try_notify_json_scoped(json, g_transfer_state.generation);
}

MicbandSf32BleNotifyResult send_binary_chunk(uint32_t seq,
                                             uint32_t offset,
                                             const uint8_t *payload,
                                             uint16_t len) {
  if (!payload || len == 0) return MICBAND_SF32_BLE_NOTIFY_ERROR;
  uint8_t frame[micband::kBlePayloadMax] = {0};
  memcpy(frame, "MBF1", 4);
  frame[4] = 2;
  micband::writeLe32(frame, 5, seq);
  micband::writeLe32(frame, 9, offset);
  micband::writeLe16(frame, 13, len);
  memcpy(frame + kBinaryFrameHeaderBytes, payload, len);
  return micband_sf32_ble_try_notify_generation(frame, kBinaryFrameHeaderBytes + len,
                                                g_transfer_state.generation);
}
uint32_t g_reported_write_gap = 0;
uint64_t g_saved_source_samples = 0;

// Advance only the reporting baseline, preserving losses after the failed write.
void confirm_recording_gap() {
  g_reported_write_gap = g_recording_gap.through;
  g_recording_gap.bytes = 0;
}

bool write_sidecars(SegmentState &s, bool checkpoint = false, bool progress = false) {
  // VAD spans 只属主小时段(idea 段在录制窗内门恒开,天然连续,无需映射表);
  // 进行中的 span 也随进度持久化一份"截至目前"的时长,重启恢复不丢在途 span。
  char spans_text[kVadMaxSpans * 16 + 8];
  spans_text[0] = 0;
  uint32_t span_total = 0;
  if (&s == &g_segment) {
    const bool reopen = g_span_open;
    const uint32_t count_before = g_span_count;
    if (reopen) span_end();
    build_spans_text(spans_text, sizeof(spans_text));
    span_total = g_span_count;
    if (reopen) {
      // 恢复在途 span:span_end 若落了表则回退计数,基线保持(继续累计时长)
      if (g_span_count > count_before) g_span_count -= 1;
      g_span_open = true;
    }
  }

  char checkpoint_field[48] = {};
  if (checkpoint) fmt(checkpoint_field, sizeof(checkpoint_field),
                      "\"checkpoint_slot\":%llu,", (unsigned long long)s.start_ts);
  RecordingProof proof = {};
  const uint32_t dropped = segment_dropped_samples(s);
  const uint32_t gap = segment_rec_gap_samples(s);
  char *start_json = proof.json();
  fmt(start_json,
      kStartJsonCapacity,
      "{%s\"name\":\"%s\",\"codec\":\"opus\",\"container\":\"ogg\","
      "\"bitrate\":%d,\"sample_rate\":%d,\"start_ts\":%llu,"
      "\"slot_start_ts\":%llu,\"start_ts_source\":\"%s\",\"duration_ms\":%lu,"
      "\"rec_gap_ms\":%lu,\"dropped_samples\":%lu,"
      "\"clipping_ppm\":%lu,\"p95_q15\":%lu,\"peak_q15\":%lu,"
      "\"quality_samples\":%llu,\"limiter_samples\":%llu,",
      checkpoint_field,
      s.name,
      kOpusBitrateBps,
      micband::kSampleRate,
      static_cast<unsigned long long>(capture_start_ts(s)),
      static_cast<unsigned long long>(s.start_ts),
      s.start_ts_source,
      static_cast<unsigned long>(duration_ms_for_samples(hour_encoded_samples(s))),
      static_cast<unsigned long>(duration_ms_for_samples(gap)),
      static_cast<unsigned long>(dropped),
      static_cast<unsigned long>(segment_clipping_ppm(s)),
      static_cast<unsigned long>(segment_p95_q15(s)),
      static_cast<unsigned long>(segment_peak_q15(s)),
      static_cast<unsigned long long>(s.quality_samples),
      static_cast<unsigned long long>(s.limiter_samples));
  const size_t prefix = strlen(start_json);
  const auto finish_json = [&]() {
    fmt(start_json + prefix, kStartJsonCapacity - prefix,
        "\"span_count\":%lu,\"spans\":\"%s\"}\n", static_cast<unsigned long>(span_total), spans_text);
  };
  finish_json();

  // Only refine one continuous new span. Keep in one sector and file_start
  // at one part-count digit even when each mapping needs a separate packet.
  if (&s == &g_segment && !progress && s.eos_written && !s.hour_base_samples &&
      !dropped && !gap && span_total == 1 && g_pause_tail && g_pause_tail < kVadMaxSpans &&
      g_span_dur_ms[0] <= kSf32SegmentMs &&
      g_span_dur_ms[0] == duration_ms_for_samples(s.source_samples)) {
    const size_t bytes = RecordingProof::header + strlen(start_json);
    uint32_t src = g_span_src_ms[0], pos = 0;
    size_t used = 0;
    // One extra pair takes at most 16 bytes within the hour.
    while (span_total <= kMaxPauseCuts && kVadMaxSpans - span_total >= g_pause_tail &&
           bytes + 16 * span_total <= 512) {
      const uint32_t i = kVadMaxSpans - span_total;
      const uint32_t cut = g_span_dur_ms[i];
      if (cut <= pos || cut >= g_span_dur_ms[0] || g_span_src_ms[i] <= src + (cut - pos)) break;
      fmt(spans_text + used, sizeof(spans_text) - used, "%lu:%lu,",
          (unsigned long)src, (unsigned long)(cut - pos));
      used += strlen(spans_text + used);
      src = g_span_src_ms[i];
      pos = cut;
      ++span_total;
    }
    if (pos) {
      fmt(spans_text + used, sizeof(spans_text) - used, "%lu:%lu",
          (unsigned long)src, (unsigned long)(g_span_dur_ms[0] - pos));
      finish_json();
    }
  }

  char work[kMaxPath];
  fmt(work, sizeof(work), "%s/%s.wip", kStorageRoot, s.name);
  proof.in_start = s.progress_in_work;
  proof.stamp(s.data_bytes, s.crc);
  const size_t len = strlen(start_json);
  bool saved = len >= 2 && !strcmp(start_json + len - 2, "}\n") &&
      micband_sf32_storage_write_text(proof.in_start ? s.start_path : work, proof.text) &&
      micband_sf32_storage_sync(&s.file);
  if (!progress) {
    if (!micband_sf32_storage_close(&s.file)) saved = false;
    return saved && proof.formalize(work, s.start_path);
  }
  if (!saved) {
    if (s.source_samples > g_saved_source_samples) {
      fmt(g_recording_gap.name, sizeof(g_recording_gap.name), "%s", s.name);
      g_recording_gap.bytes = s.data_bytes;
      g_recording_gap.crc = s.crc;
      g_recording_gap.proof_crc = proof.checksum();
      g_recording_gap.through = g_pcm_write_gap_samples +
          static_cast<uint32_t>(s.source_samples - g_saved_source_samples);
    }
    return false;
  }
  s.progress_in_work = !proof.in_start;
  if (&s == &g_segment && s.open) {
    g_saved_source_samples = s.source_samples;
    g_reported_write_gap = g_pcm_write_gap_samples;
  }
  return true;
}

bool persist_current_hour_progress(bool force = false) {
  if (!g_segment.open) return true;
  const uint32_t now_ms = micband_sf32_millis();
  if (!force && g_progress_persist_last_ms != 0 &&
      now_ms - g_progress_persist_last_ms < kProgressPersistMs) {
    return true;
  }
  if (!flush_ogg_audio_page(g_segment, false) ||
      !write_sidecars(g_segment, false, true)) return false;
  g_progress_persist_last_ms = now_ms;
  if (!persist_clock_state(force)) rt_kprintf("[micband] clock save failed\n");
  return true;
}

void close_transfer_state(void) {
  if (g_transfer_state.active) {
    micband_sf32_storage_close(&g_transfer_state.file);
  }
  memset(&g_transfer_state, 0, sizeof(g_transfer_state));
  update_display_recording_status(true);
}

/* These scopes protect RAM tuples only. Never move filesystem, logging,
 * notification or other potentially yielding operations inside them. */
class CriticalSectionScope {
 public:
  CriticalSectionScope() : level_(rt_hw_interrupt_disable()) {}
  ~CriticalSectionScope() { rt_hw_interrupt_enable(level_); }
 private:
  CriticalSectionScope(const CriticalSectionScope &) = delete;
  CriticalSectionScope &operator=(const CriticalSectionScope &) = delete;
  rt_base_t level_;
};

bool transfer_identity_skipped(const char *name, uint32_t size, uint32_t crc32) {
  const CriticalSectionScope critical;
  for (uint32_t i = 0; i < kTransferSkipCapacity; ++i) {
    const TransferSkipEntry &entry = g_transfer_skips[i];
    if (entry.used && micband_policy::file_identity_matches(
                          entry.name, entry.size, entry.crc32,
                          name, size, crc32)) {
      return true;
    }
  }
  return false;
}

bool transfer_skip_matches(const MicbandSf32FileInfo *info, void *context) {
  if (!info) return false;
  if (context && strcmp(info->name, static_cast<const char *>(context)) != 0) return true;
  return transfer_identity_skipped(info->name, info->size, info->crc32);
}

// Keep priority and full scans on the same filter.
bool transfer_scan_skip(const MicbandSf32FileInfo *info, void *context) {
  if (transfer_skip_matches(info, context)) return true;
  const TransferProgress &progress = g_transfer_progress;
  for (uint8_t i = 0; i < progress.count; ++i) {
    if (progress.deferred[i].matches(*info)) return true;
  }
  return false;
}

bool transfer_skip_add(const char *name, uint32_t size, uint32_t crc32,
                       bool local_failure) {
  if (!name || !name[0] || strlen(name) >= sizeof(g_transfer_skips[0].name)) return false;
  const CriticalSectionScope critical;
  for (uint32_t i = 0; i < kTransferSkipCapacity; ++i) {
    TransferSkipEntry &entry = g_transfer_skips[i];
    if (entry.used && micband_policy::file_identity_matches(
                          entry.name, entry.size, entry.crc32,
                          name, size, crc32)) {
      entry.local_failure = entry.local_failure || local_failure;
      return true;
    }
  }
  for (uint32_t i = 0; i < kTransferSkipCapacity; ++i) {
    TransferSkipEntry &entry = g_transfer_skips[i];
    if (entry.used) continue;
    entry.local_failure = local_failure;
    entry.size = size;
    entry.crc32 = crc32;
    snprintf(entry.name, sizeof(entry.name), "%s", name);
    entry.used = true;  // Publish the complete identity last under the same lock.
    return true;
  }
  /* Host-provided and locally failed identities are equally quarantined.
   * Never evict one to admit another: the ACK worker's existing false/full
   * path stops discovery instead of retransmitting a previously skipped file. */
  return false;
}

bool transfer_skip_reset_host_entries(void) {
  bool removed = false;
  const CriticalSectionScope critical;
  for (uint32_t i = 0; i < kTransferSkipCapacity; ++i) {
    if (g_transfer_skips[i].used && !g_transfer_skips[i].local_failure) {
      memset(&g_transfer_skips[i], 0, sizeof(g_transfer_skips[i]));
      removed = true;
    }
  }
  return removed;
}

// Race done publication against re-offer or retirement under the same short lock.
bool release_unacked_file() {
  const CriticalSectionScope critical;
  if (g_pending_ack.pending || g_pending_ack.in_progress) return false;
  g_last_transfer_name[0] = 0;
  g_last_transfer_done_wait_ms = 0;
  g_last_transfer_size = 0;
  g_last_transfer_crc32 = 0;
  return true;
}

void retry_unacked_transfer_if_stale(void) {
  if (g_ack_persist_blocked) return;
  if (!g_last_transfer_name[0] || g_transfer_state.active) return;
  const uint32_t now = micband_sf32_millis();
  if (now - g_last_transfer_done_wait_ms < kBleEndAckTimeoutMs) return;
  rt_kprintf("[micband] transfer done ack timeout %s; retrying\n", g_last_transfer_name);
  // The request stays live through END. Releasing the name lets this pump
  // retry immediately, without recreating a request revoked by disconnect.
  release_unacked_file();
}

// ---- VAD spans 转发助手 ----

// Keep the original body cap on larger links. Reserve both counters at their
// widest possible values before announcing the count in file_start.
constexpr size_t kSpansPartBudget = 110;
constexpr char kFileSpansFormat[] =
    "{\"type\":\"file_spans\",\"name\":\"%s\",\"part\":%lu,\"parts\":%lu,\"s\":\"%s\"}";

bool prepare_file_spans(TransferState &t, char (&sidecar)[kStartJsonCapacity]) {
  t.spans_parts_total = 0;
  t.spans_parts_sent = 0;
  t.spans_offset = 0;
  constexpr char key[] = "\"spans\":\"";
  const char *text = strstr(sidecar, key);
  if (!text) return true;  // Older recordings have no mapping.
  text += sizeof(key) - 1;
  const char *end = strchr(text, '"');
  if (!end || static_cast<size_t>(end - text) >= sizeof(t.spans_text)) return false;
  if (text == end) return true;
  memcpy(t.spans_text, text, end - text);
  t.spans_text[end - text] = 0;

  // Reuse the sidecar buffer now that the mapping belongs to this transfer.
  const int overhead = snprintf(sidecar, sizeof(sidecar), kFileSpansFormat,
      t.segment.name, (unsigned long)(kVadMaxSpans - 1), (unsigned long)kVadMaxSpans, "");
  size_t limit = control_payload_limit();
  if (limit > micband::kBlePayloadMax) limit = micband::kBlePayloadMax;
  if (overhead <= 0 || static_cast<size_t>(overhead) >= limit) return false;
  const size_t room = limit - overhead;
  const size_t budget = room < kSpansPartBudget ? room : kSpansPartBudget;

  // Both receivers join non-empty parts with commas. Replace just those
  // separators in RAM once, so a retry can replay the identical parts.
  char *part = t.spans_text;
  uint32_t count = 0;
  for (;;) {
    char *cut = nullptr;
    for (size_t i = 0; i <= budget; ++i) {
      if (!part[i]) {
        cut = part + i;
        break;
      }
      if (part[i] == ',') {
        if (!i || !part[i + 1] || part[i + 1] == ',') return false;
        cut = part + i;
      }
    }
    if (!cut || count == kVadMaxSpans) return false;
    ++count;
    if (!*cut) break;
    *cut = 0;
    part = cut + 1;
  }
  t.spans_parts_total = count;
  return true;
}

MicbandSf32BleNotifyResult send_file_spans_part(TransferState &t, uint32_t part_idx) {
  // A repeated file_start resets spans_parts_sent. BUSY must keep the same cursor.
  const uint32_t offset = part_idx ? t.spans_offset : 0;
  if (part_idx != t.spans_parts_sent || part_idx >= t.spans_parts_total || offset >= sizeof(t.spans_text)) {
    return MICBAND_SF32_BLE_NOTIFY_ERROR;
  }
  const char *body = t.spans_text + offset;
  char json[micband::kBlePayloadMax + 1];
  const int n = snprintf(json, sizeof(json), kFileSpansFormat, t.segment.name,
      (unsigned long)part_idx, (unsigned long)t.spans_parts_total, body);
  if (n <= 0 || static_cast<size_t>(n) >= sizeof(json)) return MICBAND_SF32_BLE_NOTIFY_ERROR;
  const MicbandSf32BleNotifyResult result = try_notify_json_scoped(json, t.generation);
  if (result == MICBAND_SF32_BLE_NOTIFY_OK) t.spans_offset = offset + strlen(body) + 1;
  return result;
}

static void recording_mark_path(char *out, size_t size, uint64_t start, uint64_t end) {
  fmt(out, size, "%s/record-mark-%llu-%llu.end", kStorageRoot,
      (unsigned long long)start, (unsigned long long)end);
}

static bool remember_recording_mark(uint64_t start, uint64_t end) {
  if (!valid_epoch_ms(start) || end <= start) return false;
  char path[kMaxPath];
  recording_mark_path(path, sizeof(path), start, end);
  return micband_sf32_storage_write_text(path, "closed\n");
}

static void send_pending_recording_mark() {
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation == 0 ||
      ble.conn_generation != g_recording_mark_peer || !auth_transfer_allowed()) return;
  uint64_t start, end;
  if (!micband_sf32_storage_next_recording_mark(kStorageRoot, &start, &end)) return;
  const rt_base_t level = rt_hw_interrupt_disable();
  g_recording_mark_notice = {start, end, ble.conn_generation, micband_sf32_millis(), false};
  rt_hw_interrupt_enable(level);
  char json[micband_reply::kBufferSize];
  fmt(json, sizeof(json),
      "{\"type\":\"record_mark_end\",\"start_ts\":%llu,\"end_ts\":%llu}",
      (unsigned long long)start, (unsigned long long)end);
  (void)send_or_queue_control_reply(json, ble.conn_generation, true);
}

static void recording_mark_worker_tick() {
  const rt_base_t level = rt_hw_interrupt_disable();
  const RecordingMarkNotice pending = g_recording_mark_notice;
  rt_hw_interrupt_enable(level);
  if (pending.generation == 0) return;
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  const bool live = ble.connected && ble.conn_generation == pending.generation;
  if (!pending.acknowledged && live && micband_sf32_millis() - pending.sent_ms < 5000u) return;
  const rt_base_t clear_level = rt_hw_interrupt_disable();
  g_recording_mark_notice = {};
  rt_hw_interrupt_enable(clear_level);
  if (pending.acknowledged) {
    char path[kMaxPath];
    recording_mark_path(path, sizeof(path), pending.start, pending.end);
    if (!micband_sf32_storage_remove(path)) return;
  }
  if (live) request_transfer();
}

static void finish_sync_now_batch(const char *status) {
  const PendingSyncNow &request = g_sync_now_batch.request;
  if (request.generation == 0) return;
  char json[micband_reply::kBufferSize];
  if (micband_reply::format_sync_now_done(json, sizeof(json), request.request_id,
            status, g_sync_now_batch.acknowledged_files)) {
    (void)send_or_queue_control_reply(json, request.generation, true);
  }
  rt_kprintf("[micband] sync_now batch %s files=%lu\n", status,
             static_cast<unsigned long>(g_sync_now_batch.acknowledged_files));
  g_sync_now_batch = {};
}

// The old read or close may have yielded to a new connection's ready.
static void clear_transfer_request(uint32_t generation) {
  const CriticalSectionScope critical;
  if (!g_transfer_abort_requested && generation == g_ble_last_conn_generation)
    g_transfer_requested = false;
}

bool begin_next_transfer(uint32_t generation) {
  if (!micband_sf32_ble_is_connected()) return false;
  if (g_last_transfer_name[0]) return false;

  const auto finish_scan = [generation](MicbandSf32AudioScanResult scan) {
    clear_transfer_request(generation);
    // An empty queue cannot confirm a checkpoint we had to skip, even after backoff expires.
    const bool complete = scan == MICBAND_SF32_AUDIO_EMPTY && !g_sync_now_batch.checkpoint_blocked;
    finish_sync_now_batch(complete ? "ok" : "failed");
    if (scan != MICBAND_SF32_AUDIO_SCAN_ERROR) send_pending_recording_mark();
    return false;
  };
  // A full deferral table rules out both passes. Mark retries still need a reply.
  if (g_transfer_progress.full()) {
    g_sync_priority_recording[0] = 0;
    return finish_scan(MICBAND_SF32_AUDIO_SKIPPED);
  }

  MicbandSf32FileInfo info;
  // Public names are immutable. Unresolved closed files must be seen by the
  // scan so that an otherwise empty batch cannot acknowledge them as complete.
  if (!g_segment.open && !valid_epoch_ms(micband_sf32_clock_epoch_ms())) {
    clear_transfer_request(generation);
    return false;
  }
  const char *active_name = g_segment.open ? g_segment.name : "";
  const char *active_idea = g_idea.open ? g_idea.name : nullptr;
  MicbandSf32AudioScanResult scan = MICBAND_SF32_AUDIO_EMPTY;
  if (g_sync_priority_recording[0]) {
    scan = micband_sf32_storage_scan_pending_audio(
        kStorageRoot, active_name, active_idea, transfer_scan_skip, g_sync_priority_recording, &info);
    g_sync_priority_recording[0] = 0;
  }
  // Only the full pass can settle the batch. The priority pass filters other files.
  if (scan != MICBAND_SF32_AUDIO_FOUND) {
    scan = micband_sf32_storage_scan_pending_audio(
        kStorageRoot, active_name, active_idea, transfer_scan_skip, nullptr, &info);
  }
  if (scan != MICBAND_SF32_AUDIO_FOUND) return finish_scan(scan);

  close_transfer_state();
  g_transfer_state.generation = generation;
  SegmentState &pending = g_transfer_state.segment;
  snprintf(pending.name, sizeof(pending.name), "%s", info.name);
  fmt(pending.audio_path, sizeof(pending.audio_path), "%s/%s", kStorageRoot, info.name);
  fmt(pending.start_path, sizeof(pending.start_path), "%s/%s.start", kStorageRoot, info.name);
  pending.start_ts = info.start_ts;
  fmt(pending.start_ts_source,
      sizeof(pending.start_ts_source),
      "%s",
      info.start_ts_source[0] ? info.start_ts_source : "app_epoch_ms");
  pending.data_bytes = info.size;
  pending.crc = info.crc32;
  pending.source_samples =
      (static_cast<uint64_t>(info.duration_ms) * micband::kSampleRate) / 1000ULL;
  pending.dropped_samples_base = info.dropped_samples;
  pending.rec_gap_samples_base =
      (static_cast<uint64_t>(info.rec_gap_ms) * micband::kSampleRate) / 1000ULL;
  pending.quality_samples = info.quality_samples;
  pending.limiter_samples = info.limiter_samples;
  pending.peak_abs = info.peak_q15;
  pending.restored_p95_abs = info.p95_q15;
  memset(pending.quality_histogram, 0, sizeof(pending.quality_histogram));
  rt_enter_critical();
  pending.dropped_counter_start = g_pcm_ring_dropped;
  pending.rec_gap_counter_start = g_pcm_write_gap_samples;
  rt_exit_critical();

  // VAD spans:从 .start 边车重读映射表,file_start 后分帧转发。
  // 旧固件遗留文件/灵感速记无 spans → parts=0,App 走连续时间轴(向后兼容)。
  {
    char start_json[kStartJsonCapacity];
    if (!read_storage_text(pending.start_path, start_json, sizeof(start_json)) ||
        !prepare_file_spans(g_transfer_state, start_json)) {
      rt_kprintf("[micband] transfer cannot prepare file_spans %s\n", pending.name);
      clear_transfer_request(generation);
      return false;
    }
  }

  if (!micband_sf32_storage_open_read(pending.audio_path, &g_transfer_state.file)) {
    rt_kprintf("[micband] transfer open failed %s\n", pending.audio_path);
    clear_transfer_request(generation);
    return false;
  }

  g_transfer_progress.begin(info, micband_sf32_millis());
  g_transfer_state.start_sent = false;
  g_transfer_state.start_acked = false;
  g_transfer_state.data_done = false;
  g_transfer_state.chunk_pending = false;
  g_transfer_state.offset = 0;
  g_transfer_state.seq = 0;
  g_transfer_state.start_sent_ms = 0;
  g_transfer_state.end_sent_ms = 0;
  g_transfer_state.start_retry_count = 0;
  g_transfer_state.pending_offset = 0;
  g_transfer_state.pending_seq = 0;
  g_transfer_state.pending_len = 0;
  g_transfer_start_ack_seen = false;
  g_transfer_ack_offset = 0;
  g_transfer_retry_requested = false;
  g_transfer_state.active = true;
  rt_kprintf("[micband] transfer start %s size=%lu crc=%08lx\n",
             pending.name,
             (unsigned long)pending.data_bytes,
             (unsigned long)pending.crc);
  update_display_recording_status(true);
  return true;
}

/* 遇忙退避:通知队列满(BUSY)说明链路已饱和,~1ms 节奏的重试
 * 只产生纯空转(设备一次传输记录 572 次 BUSY)。退避 15ms 再试,吞吐由链路
 * 上限决定、不受影响;省下的是每秒近千次无效的协议栈进出。 */
uint32_t g_pump_busy_backoff_until_ms = 0;
bool pump_busy_backoff(void) {
  g_pump_busy_backoff_until_ms = micband_sf32_millis() + 15;
  return false;
}

bool transfer_window_full(void) {
  const uint32_t ack = g_transfer_ack_offset;
  const uint32_t sent = g_transfer_state.offset;
  return !g_transfer_state.chunk_pending && sent < g_transfer_state.segment.data_bytes &&
      sent > ack && sent - ack >= kBleAckWindowBytes;
}

// Backoff, peer ACKs and the post-close delay advance without a 1 ms poll.
// A new request or ACK signals g_pcm_sem directly.
uint32_t recorder_wait_ms(uint32_t now) {
  if (!transfer_work_pending() || micband_ota_session_active() ||
      g_status_bundle.request_pending || g_status_bundle.active) return 50;
  if (g_pump_busy_backoff_until_ms &&
      (int32_t)(g_pump_busy_backoff_until_ms - now) > 0)
    return g_pump_busy_backoff_until_ms - now;
  if (g_last_segment_closed_ms && now - g_last_segment_closed_ms < kPostCloseTransferDelayMs)
    return 50;
  if (!g_transfer_state.active) {
    if (g_last_transfer_name[0] || (g_idea.open && !g_sync_priority_recording[0] &&
        g_sync_now_batch.request.generation == 0)) return 50;
  } else if (g_transfer_state.start_acked) {
    if (transfer_window_full()) return 50;
  } else if (g_transfer_state.start_sent && !g_transfer_start_ack_seen &&
             g_transfer_state.spans_parts_sent >= g_transfer_state.spans_parts_total) {
    return 50;
  }
  return 1;
}

static void retire_stalled_transfer() {
  const uint32_t generation = g_ble_last_conn_generation;
  TransferProgress &progress = g_transfer_progress;
  if (!progress.full()) progress.deferred[progress.count++] = progress.current;
  progress.current.name[0] = 0;
  g_transfer_retry_requested = false;
  close_transfer_state();
  // Keep the existing request for one bounded pass over other queued files.
  if (progress.full()) clear_transfer_request(generation);
  finish_sync_now_batch("failed");
}

static bool fail_transfer_seek() {
  const uint32_t generation = g_transfer_state.generation;
  close_transfer_state();
  clear_transfer_request(generation);
  return false;
}

bool pump_transfer_once(void) {
  if (g_pump_busy_backoff_until_ms != 0) {
    if ((int32_t)(g_pump_busy_backoff_until_ms - micband_sf32_millis()) > 0) return false;
    g_pump_busy_backoff_until_ms = 0;
  }
  // 消费控制线程置的传输控制标志(seek/close 只在本 worker 线程执行)
  if (g_transfer_abort_requested) {
    const rt_base_t lock = rt_hw_interrupt_disable();
    if (g_pending_ack.pending || g_pending_ack.in_progress) {
      rt_hw_interrupt_enable(lock);
      return false;
    }
    g_last_transfer_name[0] = 0;
    g_last_transfer_done_wait_ms = 0;
    g_transfer_abort_requested = false;
    bool requeue = !g_transfer_abort_no_requeue;
    g_transfer_abort_no_requeue = false;
    g_transfer_retry_requested = false; // offsets belong to the retiring file
    rt_hw_interrupt_enable(lock);
    close_transfer_state();
    if (!requeue) {
      memset(&g_transfer_progress, 0, sizeof(g_transfer_progress));
      g_legacy_retry_requested = false;
    }
    /* 普通 host error 继续找下一个待传；repair 则先彻底停止数据面，
     * 否则 BLE 队列刚腾出来又会被新块填满，使解绑通知和断链继续延迟。 */
    // Lifecycle teardown already cleared the old request. A newer ready may
    // have arrived while the worker was closing the old file.
    {
      const CriticalSectionScope critical;
      if (g_transfer_abort_requested) requeue = false;
      if (requeue && !g_pair_reset_in_progress && micband_sf32_ble_is_connected())
        g_transfer_requested = true;
    }
    finish_sync_now_batch("failed");
  }
  if (g_pair_reset_in_progress) {
    g_transfer_requested = false;
    return false;
  }
  // OTA and audio sync share BLE/flash bandwidth, not the recording pipeline.
  // Preserve the transfer state/prefix; resume it after the bounded OTA lease.
  const bool ota = micband_ota_session_active();
  TransferProgress &progress = g_transfer_progress;
  if (g_legacy_retry_requested) {
    g_legacy_retry_requested = false;
    if (progress.count && !progress.legacy_used &&
        !g_transfer_state.active && !g_last_transfer_name[0]) {
      progress.count = 0;
      progress.legacy_used = true;
    }
  }
  bool ready_seen = false;
  if (g_transfer_state.active || g_last_transfer_name[0]) {
    if (g_ack_persist_blocked || (g_last_transfer_name[0] && pending_ack_busy())) return false;
    ready_seen = g_transfer_start_ack_seen;
    // A retry can acknowledge a new prefix before the worker performs the seek.
    const uint32_t retry = g_transfer_retry_requested ? g_transfer_retry_offset : 0;
    uint32_t confirmed = g_transfer_ack_offset;
    if (retry > confirmed && retry <= g_transfer_state.offset) confirmed = retry;
    if (progress.stalled(micband_sf32_millis(), ota, ready_seen, confirmed)) {
      if (release_unacked_file()) retire_stalled_transfer();
      return false;
    }
  }
  if (ota) return false;
  /* A requested status bundle is at most four small non-blocking frames. Let it
   * finish first so ready/status replies are not buried behind audio chunks; the
   * recorder itself remains fully active and the 3s bundle deadline is bounded. */
  if (g_status_bundle.request_pending || g_status_bundle.active) return false;
  if (g_transfer_retry_requested) {
    g_transfer_retry_requested = false;
    const uint32_t retry_offset = g_transfer_retry_offset;
    if (g_transfer_state.active && g_transfer_state.start_acked && !g_transfer_state.data_done &&
        retry_offset < g_transfer_state.segment.data_bytes) {
      rt_kprintf("[micband] host chunk retry offset=%lu\n", (unsigned long)retry_offset);
      if (!micband_sf32_storage_seek(&g_transfer_state.file, retry_offset)) return fail_transfer_seek();
      /* seek 后预读缓冲必然错位,必须作废——否则续传会把缓冲里的旧数据当
       * 新偏移发出去,静默产生错位内容(块读最容易踩的坑)。 */
      g_transfer_state.read_ahead_len = 0;
      g_transfer_state.read_ahead_pos = 0;
      g_transfer_state.offset = retry_offset;
      g_transfer_state.pending_offset = retry_offset;
      g_transfer_state.pending_len = 0;
      g_transfer_state.chunk_pending = false;
      g_transfer_ack_offset = retry_offset;
    }
  }
  retry_unacked_transfer_if_stale();
  if (!g_transfer_requested && !g_transfer_state.active) return false;
  /*
   * 认证门(通路诊断):文件传输路径必须要求当前连接已认证,
   * 与 ack 路径保持一致。未认证不开始/不推进传输;认证在传输中途失效时
   * 立即清理状态,避免半开会话与对端错位。
   */
  uint32_t generation = 0;
  if (!transfer_link_ready(&generation) || !generation || g_transfer_abort_requested ||
      (g_transfer_state.active && g_transfer_state.generation != generation)) {
    if (g_transfer_state.active) close_transfer_state();
    return false;
  }
  if (g_last_segment_closed_ms != 0 &&
      micband_sf32_millis() - g_last_segment_closed_ms < kPostCloseTransferDelayMs) {
    return false;
  }
  /* 速记副本打开时延后新文件传输, 已在传的文件可继续.
   * 优先录音和 sync_now 批次例外. 长标记删除副本后恢复常规调度. */
  if (!g_transfer_state.active && g_idea.open && !g_sync_priority_recording[0] &&
      g_sync_now_batch.request.generation == 0) return false;
  if (!g_transfer_state.active) {
    if (!begin_next_transfer(generation) || g_transfer_abort_requested) return false;
    // A peer may immediately reject each re-offer, before the next worker tick.
    if (progress.stalled(micband_sf32_millis(), false, false, 0)) {
      retire_stalled_transfer();
      return false;
    }
  }

  SegmentState &pending = g_transfer_state.segment;
  // A reconnect can replay skip_add after the scan. Only consume a ready
  // seen before this check. Leave the request for the next filtered scan.
  if (!g_transfer_state.start_acked &&
      transfer_identity_skipped(pending.name, pending.data_bytes, pending.crc)) {
    close_transfer_state();
    return false;
  }
  if (!g_transfer_state.start_sent) {
    const MicbandSf32BleNotifyResult result = send_file_start(pending);
    if (result == MICBAND_SF32_BLE_NOTIFY_OK) {
      g_transfer_state.start_sent = true;
      g_transfer_state.start_sent_ms = micband_sf32_millis();
      g_transfer_state.start_retry_count += 1;
      if (g_transfer_state.start_retry_count == 1 ||
          (g_transfer_state.start_retry_count % 10) == 0) {
        rt_kprintf("[micband] transfer file_start sent %s try=%lu\n",
                   pending.name,
                   (unsigned long)g_transfer_state.start_retry_count);
      }
      return true;
    }
    if (result == MICBAND_SF32_BLE_NOTIFY_BUSY) return pump_busy_backoff();

    rt_kprintf("[micband] transfer file_start failed\n");
    close_transfer_state();
    clear_transfer_request(generation);
    return false;
  }
  // VAD spans 分帧:file_start 后、ready ack 前送齐;App 收齐(对齐 file_start
  // 声明的 spans_parts)才回 ready。丢帧由既有 1s start 重试环兜底整组重发。
  if (!g_transfer_state.start_acked &&
      g_transfer_state.spans_parts_sent < g_transfer_state.spans_parts_total) {
    const MicbandSf32BleNotifyResult spans_result =
        send_file_spans_part(g_transfer_state, g_transfer_state.spans_parts_sent);
    if (spans_result == MICBAND_SF32_BLE_NOTIFY_BUSY) return pump_busy_backoff();
    if (spans_result == MICBAND_SF32_BLE_NOTIFY_ERROR) {
      rt_kprintf("[micband] transfer file_spans failed\n");
      close_transfer_state();
      clear_transfer_request(generation);
      return false;
    }
    g_transfer_state.spans_parts_sent += 1;
    return true;
  }
  if (!g_transfer_state.start_acked) {
    if (ready_seen) {
      // A chunk ACK can advance the shared offset while storage yields.
      const uint32_t ready_offset = g_transfer_ack_offset;
      rt_kprintf("[micband] transfer file_start acked %s offset=%lu\n",
                 pending.name,
                 (unsigned long)ready_offset);
      if (ready_offset >= pending.data_bytes) {
        g_transfer_state.offset = pending.data_bytes;
        g_transfer_state.chunk_pending = false;
      } else if (ready_offset > 0) {
        if (!micband_sf32_storage_seek(&g_transfer_state.file, ready_offset)) return fail_transfer_seek();
        /* seek 后预读缓冲必然错位,必须作废——否则续传会把缓冲里的旧数据当
         * 新偏移发出去,静默产生错位内容(块读最容易踩的坑)。 */
        g_transfer_state.read_ahead_len = 0;
        g_transfer_state.read_ahead_pos = 0;
        g_transfer_state.offset = ready_offset;
        g_transfer_state.chunk_pending = false;
      }
      g_transfer_state.start_acked = true;
    } else {
      const uint32_t now = micband_sf32_millis();
      /* 重试退避:App 未匹配 ready ack 时,固定 1s 重试会持续占用连接快档并耗电;
       * 改为指数退避:1s→2s→4s→8s→16s→30s 封顶,协议语义不变(App 按 name 幂等收)。
       * 断连时 close_transfer_state 清状态,重连后恢复 1s 节奏。 */
      uint32_t retry_delay_ms = kBleControlRetryMs;
      const uint32_t tries = g_transfer_state.start_retry_count;
      if (tries >= 6) {
        retry_delay_ms = kBleControlRetryMaxMs;
      } else if (tries >= 1) {
        retry_delay_ms = kBleControlRetryMs << (tries - 1);
        if (retry_delay_ms > kBleControlRetryMaxMs) {
          retry_delay_ms = kBleControlRetryMaxMs;
        }
      }
      if (now - g_transfer_state.start_sent_ms >= retry_delay_ms) {
        g_transfer_state.start_sent = false;
        g_transfer_state.start_sent_ms = 0;
        g_transfer_state.spans_parts_sent = 0;  // 整组重发(App 按 name 幂等收)
      }
      return false;
    }
  }

  uint8_t buf[micband::kBlePayloadMax - kBinaryFrameHeaderBytes];
  size_t payload = micband_sf32_ble_payload_max();
  if (payload <= kBinaryFrameHeaderBytes || payload > micband::kBlePayloadMax) {
    rt_kprintf("[micband] invalid BLE payload %lu\n", (unsigned long)payload);
    close_transfer_state();
    clear_transfer_request(generation);
    return false;
  }
  payload -= kBinaryFrameHeaderBytes;
  if (payload > sizeof(buf)) payload = sizeof(buf);

  const uint32_t remaining = pending.data_bytes > g_transfer_state.offset
      ? pending.data_bytes - g_transfer_state.offset
      : 0;
  if (remaining > 0 || g_transfer_state.chunk_pending) {
    if (transfer_window_full()) return false;
    if (!g_transfer_state.chunk_pending) {
      if (payload > remaining) payload = remaining;
      // 预读缓冲空了才真正读盘:一次 4KB 供 ~17 帧,把 storage_lock 的抢占次数降约
      // 17 倍(理由见 TransferState:read_ahead 注释——锁竞争才是丢音主因,不是线程调度)。
      if (g_transfer_state.read_ahead_pos >= g_transfer_state.read_ahead_len) {
        uint32_t want = kTransferReadAheadBytes;
        if (want > remaining) want = remaining;
        const int32_t got =
            micband_sf32_storage_read(&g_transfer_state.file, g_transfer_state.read_ahead, want);
        if (got <= 0) {
          rt_kprintf("[micband] transfer read failed %s\n", pending.name);
          close_transfer_state();
          clear_transfer_request(generation);
          return false;
        }
        g_transfer_state.read_ahead_len = static_cast<uint16_t>(got);
        g_transfer_state.read_ahead_pos = 0;
      }
      const uint32_t avail =
          static_cast<uint32_t>(g_transfer_state.read_ahead_len - g_transfer_state.read_ahead_pos);
      const uint32_t take = payload < avail ? payload : avail;
      memcpy(g_transfer_state.pending_payload,
             g_transfer_state.read_ahead + g_transfer_state.read_ahead_pos,
             static_cast<size_t>(take));
      g_transfer_state.read_ahead_pos =
          static_cast<uint16_t>(g_transfer_state.read_ahead_pos + take);
      g_transfer_state.pending_len = static_cast<uint16_t>(take);
      g_transfer_state.pending_offset = g_transfer_state.offset;
      g_transfer_state.pending_seq = g_transfer_state.seq;
      g_transfer_state.chunk_pending = true;
    }

    if (g_transfer_abort_requested) return false;
    const MicbandSf32BleNotifyResult result =
        send_binary_chunk(g_transfer_state.pending_seq,
                          g_transfer_state.pending_offset,
                          g_transfer_state.pending_payload,
                          g_transfer_state.pending_len);
    if (result == MICBAND_SF32_BLE_NOTIFY_BUSY) return pump_busy_backoff();
    if (result == MICBAND_SF32_BLE_NOTIFY_ERROR) {
      rt_kprintf("[micband] transfer chunk failed %s\n", pending.name);
      close_transfer_state();
      clear_transfer_request(generation);
      return false;
    }

    g_transfer_state.seq = g_transfer_state.pending_seq + 1;
    g_transfer_state.offset =
        g_transfer_state.pending_offset + static_cast<uint32_t>(g_transfer_state.pending_len);
    g_transfer_state.pending_len = 0;
    g_transfer_state.chunk_pending = false;
    return true;
  }

  if (!g_transfer_state.data_done) {
    micband_sf32_storage_close(&g_transfer_state.file);
    g_transfer_state.file.impl = 0;
    g_transfer_state.data_done = true;
  }
  {
    const CriticalSectionScope critical;
    if (g_transfer_abort_requested) return false;
    memcpy(g_last_transfer_name, pending.name, sizeof(g_last_transfer_name));
    g_last_transfer_size = pending.data_bytes;
    g_last_transfer_crc32 = pending.crc;
  }

  const MicbandSf32BleNotifyResult end_result = send_file_end(pending);
  if (end_result != MICBAND_SF32_BLE_NOTIFY_OK && release_unacked_file()) {
    if (end_result == MICBAND_SF32_BLE_NOTIFY_BUSY) return pump_busy_backoff();
    rt_kprintf("[micband] transfer file_end failed\n");
    retire_stalled_transfer();
    return false;
  }
  g_last_transfer_done_wait_ms = micband_sf32_millis();
  rt_kprintf("[micband] transfer done %s\n", pending.name);
  memset(&g_transfer_state, 0, sizeof(g_transfer_state));
  update_display_recording_status(true);
  return true;
}

bool seal_recording(SegmentState &s, bool ok, bool checkpoint = false, bool *deferred = nullptr) {
  if (!ok || !s.eos_written) {
    (void)micband_sf32_storage_close(&s.file);
    return false;
  }
  if (!write_sidecars(s, checkpoint)) return false;
  const auto result = micband_sf32_storage_publish_recording(s.audio_path, s.data_bytes, s.crc);
  if (deferred) *deferred = result == MICBAND_SF32_PUBLISH_DEFERRED;
  return result == MICBAND_SF32_PUBLISHED;
}

// A checked, synchronized prefix needs no second stream or tail to be readable.
bool publish_verified_progress(const char *path, uint32_t bytes, uint32_t crc,
                               bool *deferred = nullptr) {
  MicbandSf32File file;
  if (!micband_sf32_storage_open_recording(path, bytes, &file)) return false;
  const bool synced = micband_sf32_storage_sync(&file);
  if (!micband_sf32_storage_close(&file) || !synced) return false;
  const auto result = micband_sf32_storage_publish_recording(path, bytes, crc);
  if (deferred) *deferred = result == MICBAND_SF32_PUBLISH_DEFERRED;
  return result == MICBAND_SF32_PUBLISHED;
}

// Only a closed new header or a redundant short mark, never an existing prefix.
void discard_recording_copy(const SegmentState &s) {
  if (!micband_sf32_storage_remove(s.audio_path)) return;
  char work[kMaxPath];
  fmt(work, sizeof(work), "%s/%s.wip", kStorageRoot, s.name);
  (void)micband_sf32_storage_remove(work);
}

bool storage_backoff_active();
void note_write_failure();

void reset_frame(SegmentState &s) {
  s.frame_samples = 0;
  memset(s.pcm_frame, 0, sizeof(s.pcm_frame));
  memset(s.pcm_limited, 0, sizeof(s.pcm_limited));
}
bool finish_segment(bool ok, bool checkpoint, bool *deferred_out = nullptr) {
  if (ok) span_end();
  else g_span_open = false;
  bool deferred = false;
  ok = seal_recording(g_segment, ok, checkpoint, &deferred);
  cleanup_opus_stream(g_segment);
  g_segment.open = false;
  g_last_segment_closed_ms = micband_sf32_millis();
  g_progress_persist_last_ms = 0;
  const uint32_t unencoded = g_segment.frame_samples;
  reset_frame(g_segment);
  if (!ok && !deferred) {
    const uint32_t encoded = g_segment.source_samples > g_saved_source_samples
        ? static_cast<uint32_t>(g_segment.source_samples - g_saved_source_samples) : 0;
    g_pcm_write_gap_samples += encoded + unencoded;
    // A live short mark has accepted every encoded packet since it opened.
    // Only the unencoded frame and the caller's lost suffix affect it here.
    if (g_idea.open) g_idea.rec_gap_counter_start += encoded;
    note_write_failure();
    rt_kprintf("[micband] recording incomplete %s\n", g_segment.name);
    return false;
  }
  g_reported_write_gap = g_pcm_write_gap_samples;
  // A durable but unpublished segment can yield to capture, never to a success reply.
  if (deferred) {
    if (deferred_out) *deferred_out = true;
    return false;
  }
  if (g_segment.start_ts > g_last_closed_hour_ms) g_last_closed_hour_ms = g_segment.start_ts;
  g_next_segment_start_ms = g_segment.end_ts;
  request_transfer();
  return true;
}


struct CaptureAnchor {
  uint64_t sample;
  uint64_t epoch_ms;
};

// Keep pre-sync audio on its capture clock, including a correction inside one VAD frame.
// Q2 retains about 14 on/off bursts in 2.5 s of received PCM. Leave room for clock steps.
constexpr size_t kCaptureAnchorCount = 24;
static bool g_resume_anchor_pending = false;
static CaptureAnchor g_prior_anchors[kCaptureAnchorCount] = {};

static uint32_t g_pcm_anchor_tick_ms = 0;
static size_t g_prior_head = 0;

// Only a resume after the last clock change can provide a trustworthy pause.
static uint64_t g_clock_step_sample = 0;
static CaptureAnchor capture_anchor(uint64_t index, CaptureAnchor *edge = nullptr) {
  rt_enter_critical();
  CaptureAnchor anchor = {g_pcm_time_anchor_sample, g_pcm_time_anchor_epoch_ms};
  for (size_t i = 0; i < kCaptureAnchorCount; ++i) {
    const auto &old = g_prior_anchors[(g_prior_head + i) % kCaptureAnchorCount];
    if (index >= old.sample) {
      if (edge && index == old.sample) {
        edge->sample = index;
        // A zero timestamp rules out a cut across uncertain clock history.
        if (index > g_clock_step_sample) edge->epoch_ms = old.epoch_ms;
      }
      break;
    }
    if (edge && i + 1 == kCaptureAnchorCount) edge->sample = old.sample;  // History exhausted.
    anchor = old;
  }
  rt_exit_critical();
  return anchor;
}

uint64_t sample_epoch_ms_from_anchor(uint64_t sample_index,
                                     uint64_t anchor_sample,
                                     uint64_t anchor_epoch_ms);

// While input advances, only eviction or a verdict retires the oldest pre-roll.
static uint64_t pending_capture_ms(uint64_t slot = 0) {
  rt_enter_critical();
  const bool queued = g_pcm_ring_count != 0;
  const uint32_t last_input = g_pcm_anchor_tick_ms;
  const uint64_t end = g_pcm_time_anchor_sample;
  uint64_t first = queued ? g_pcm_ring_first_sample_index : UINT64_MAX;
  rt_exit_critical();
  if (g_vad2_confirm_count && g_vad2_confirm_idx[g_vad2_confirm_head] < first)
    first = g_vad2_confirm_idx[g_vad2_confirm_head];
  if (g_vad_frame_fill && g_vad_frame_first_index < first) first = g_vad_frame_first_index;
  if (g_vad_preroll_count && g_vad_preroll_first_index < first) first = g_vad_preroll_first_index;
  if (first == UINT64_MAX) return 0;
  if (!queued && !g_vad2_confirm_count && !g_vad_voiced &&
      micband_sf32_millis() - last_input > duration_ms_for_samples(kVadPrerollSamples)) return 0;
  // A rollback can put a later block in an earlier hour. Check all intervals
  // up to the input snapshot for an hour query, or just the first for a timestamp.
  for (;;) {
    const CaptureAnchor a = capture_anchor(first);
    const uint64_t at = sample_epoch_ms_from_anchor(first, a.sample, a.epoch_ms);
    if (!slot || (at < slot + kSf32SegmentMs && a.epoch_ms >= slot)) return at;
    if (a.sample >= end || a.sample <= first) return 0;
    first = a.sample;
  }
}

bool open_segment(uint64_t capture_ms = 0, bool *for_sync = nullptr, bool *deferred = nullptr) {
  if (g_segment.open) return true;
  if (storage_backoff_active()) return false;

  const uint64_t wall = micband_sf32_clock_epoch_ms();
  if (!capture_ms && g_idea_toggle_in_progress) capture_ms = pending_capture_ms();
  const uint64_t now = capture_ms ? capture_ms : wall;
  if (!now || (!capture_ms && now < g_next_segment_start_ms)) return false;
  if (!g_next_segment_start_ms || now < g_next_segment_start_ms ||
      now >= g_next_segment_start_ms + kSf32SegmentMs) {
    g_next_segment_start_ms = hour_floor_ms(now);
  }

  // A rollover and sync can reuse this object before the hour tick runs.
  if (g_segment.start_ts == g_last_seen_slot_ms && hour_recorded_samples(g_segment))
    g_recorded_slot_ms = g_segment.start_ts;
  cleanup_opus_stream(g_segment);
  g_segment.sequence += 1;
  g_segment.open = false;
  g_segment.eos_written = false;
  g_segment.progress_in_work = false;
  g_segment.data_bytes = 0;
  g_segment.packets = 0;
  g_segment.crc = 0;
  g_segment.source_samples = 0;
  g_segment.hour_base_samples = 0;
  g_segment.dropped_samples_base = 0;
  g_segment.rec_gap_samples_base = 0;
  g_segment.quality_samples = 0;
  g_segment.limiter_samples = 0;
  g_segment.peak_abs = 0;
  g_segment.restored_p95_abs = 0;
  memset(g_segment.quality_histogram, 0, sizeof(g_segment.quality_histogram));
  g_segment.end_ts = 0;
  g_segment.first_sample_ts = 0;
  g_segment.pre_skip_48k = 0;
  g_segment.ogg_serial = 0;
  g_segment.ogg_page_sequence = 0;
  g_segment.ogg_pending_body_bytes = 0;
  g_segment.ogg_pending_segments = 0;
  g_segment.ogg_pending_granulepos = -1;
  g_segment.start_ts = g_next_segment_start_ms;
  g_segment.end_ts = g_segment.start_ts + kSf32SegmentMs;
  fmt(g_segment.start_ts_source, sizeof(g_segment.start_ts_source), "app_epoch_ms");
  reset_frame(g_segment);
  g_span_count = 0;
  g_span_open = false;
  g_saved_source_samples = 0;
  if (g_recording_gap.slot != g_segment.start_ts) {
    g_recording_gap = {};
    g_recording_gap.slot = g_segment.start_ts;
    g_reported_write_gap = g_pcm_write_gap_samples;
  }
  bool recovers_gap = false;
  bool seal_full_gap = false;
  RecordingProof proof;
  // Skip one unreadable name, but back off on repeated lookup errors.
  // A delayed sample must not extend a closed hour. A sync may still seal its verified prefix.
  const bool fresh_part = !for_sync &&
      (g_segment.start_ts < hour_floor_ms(wall) || g_segment.start_ts <= g_last_closed_hour_ms);
  // An earlier part may have sealed in this hour before the current part's write failed.
  const bool retry_only = fresh_part && g_recording_gap.bytes &&
      g_segment.start_ts == hour_floor_ms(wall) && g_segment.start_ts == g_last_closed_hour_ms;
  unsigned next = 0, stat_errors = 0;
  for (;;) {
    bool verify_gap = false;
    if (!select_open_recording_part(g_segment.start_ts, g_segment.name, sizeof(g_segment.name),
                                    seal_full_gap || (fresh_part && !retry_only),
                                    stat_errors, &next, &verify_gap)) return false;
    fmt(g_segment.audio_path, sizeof(g_segment.audio_path), "%s/%s", kStorageRoot, g_segment.name);
    fmt(g_segment.start_path, sizeof(g_segment.start_path), "%s/%s.start", kStorageRoot, g_segment.name);
    g_segment.data_bytes = g_segment.crc = 0;
    bool skip = false;
    if (!restore_current_hour_progress(g_segment, skip, for_sync != nullptr, stat_errors,
                                       recovers_gap, retry_only || verify_gap, seal_full_gap, proof)) return false;
    if (for_sync && skip && recording_read_busy()) return false;
    if (!skip) break;
  }
  const bool had_existing_audio = g_segment.data_bytes != 0;
  g_pause_tail = had_existing_audio ? 0 : kVadMaxSpans;
  g_expected_sample = 0;
  if (for_sync) {
    if (!had_existing_audio) return true;
    *for_sync = publish_verified_progress(g_segment.audio_path, g_segment.data_bytes, g_segment.crc, deferred);
    if (*for_sync) {
      if (recovers_gap) confirm_recording_gap();
      if (g_segment.start_ts > g_last_closed_hour_ms) g_last_closed_hour_ms = g_segment.start_ts;
    }
    return *for_sync;
  }
  if (!micband_sf32_storage_ensure_free_ex(kStorageRoot, kSf32MinFreeBytes, &recording_prune_policy)) return false;
  // Leave both progress slots intact until the next part can start. Only publication settles the gap.
  if (seal_full_gap) {
    char path[kMaxPath], work[kMaxPath], start[kMaxPath];
    fmt(path, sizeof(path), "%s/%s", kStorageRoot, g_recording_gap.name);
    fmt(work, sizeof(work), "%s/%s.wip", kStorageRoot, g_recording_gap.name);
    fmt(start, sizeof(start), "%s/%s.start", kStorageRoot, g_recording_gap.name);
    if (proof.formalize(work, start) &&
        publish_verified_progress(path, g_recording_gap.bytes, g_recording_gap.crc)) {
      confirm_recording_gap();
      if (g_segment.start_ts > g_last_closed_hour_ms) g_last_closed_hour_ms = g_segment.start_ts;
      request_transfer();
    }
  }
  rt_enter_critical();
  g_segment.dropped_counter_start = g_pcm_ring_dropped;
  rt_exit_critical();
  if (!micband_sf32_storage_open_recording(
          g_segment.audio_path, g_segment.data_bytes, &g_segment.file)) return false;
  if (!init_opus_stream(g_segment)) {
    const bool closed = micband_sf32_storage_close(&g_segment.file);
    cleanup_opus_stream(g_segment);
    if (closed && !had_existing_audio) discard_recording_copy(g_segment);
    return false;
  }

  if (recovers_gap) confirm_recording_gap();
  else g_recording_gap.bytes = 0;
  g_segment.rec_gap_counter_start = g_reported_write_gap;
  g_segment.open = true;
  g_progress_persist_last_ms = 0;
  rt_kprintf("[micband] segment open %s\n", g_segment.audio_path);
  update_display_recording_status(true);
  return true;
}

bool close_segment(bool checkpoint = false, bool *deferred = nullptr) {
  if (!g_segment.open) return !storage_backoff_active();
  rt_kprintf("[micband] segment close begin %s samples=%lu frame=%lu bytes=%lu\n",
             g_segment.name,
             (unsigned long)g_segment.source_samples,
             (unsigned long)g_segment.frame_samples,
             (unsigned long)g_segment.data_bytes);

  bool ok = true;
  if (!g_segment.eos_written) {
    if (g_segment.frame_samples > 0) {
      ok = encode_current_frame(g_segment, true);
    } else {
      ok = flush_ogg_audio_page(g_segment, true);
    }
  }

  return finish_segment(ok, checkpoint, deferred);
}

bool rotate_segment() {
  bool deferred = false;
  return close_segment(false, &deferred) || deferred;
}

// 标记开始时共享小时段的编码输出. 超过 kShortMarkMs 后删除速记副本,
// 手动结束长标记时封存当前小时段并保存标记区间. 文件操作由录音线程执行.

static void idea_publish_display(bool on) {
#ifdef MICBAND_HW_V2
  g_idea_display_on = on;
#else
  const rt_base_t level = rt_hw_interrupt_disable();
  const bool changed = g_idea_display_on != on;
  g_idea_display_on = on;
  rt_hw_interrupt_enable(level);
  /* The click-path kick already provides immediate feedback. Do not enqueue
   * duplicate full JDI frames when the worker merely commits the same base. */
  if (changed) micband_sf32_display_kick();
#endif
}

static bool idea_take_toggle_request(void) {
  const rt_base_t level = rt_hw_interrupt_disable();
  const bool take = g_idea_toggle_requested != 0 && !g_shutdown_requested;
  const bool previous_display = g_idea_display_on;
  const bool was_open = g_recording_mark_open;
  if (take) {
    --g_idea_toggle_requested;
    /* The ring is immediate interaction feedback, not a storage commit gate.
     * Advance the visual base atomically with dequeuing so a render snapshot
     * cannot observe a consumed click with the old state. */
    g_idea_display_on = !was_open;
    g_idea_toggle_in_progress = true;
  }
  rt_hw_interrupt_enable(level);
  if (take) {
    micband_diag_event(MICBAND_DIAG_IDEA_CONSUME, previous_display,
                      was_open, g_rec_loop_stage);
  }
  return take;
}

static void idea_finish_toggle_request(void) {
  const rt_base_t level = rt_hw_interrupt_disable();
  const bool changed = g_idea_display_on != g_recording_mark_open;
  /* I/O failure corrects the optimistic feedback without discarding clicks
   * accepted while the worker was opening/closing the file. */
  g_idea_display_on = g_recording_mark_open;
  g_idea_toggle_in_progress = false;
  rt_hw_interrupt_enable(level);
#ifndef MICBAND_HW_V2
  if (changed) micband_sf32_display_kick();
#else
  (void)changed;
#endif
}

static void idea_cancel_pending_for_shutdown(void) {
  const rt_base_t level = rt_hw_interrupt_disable();
  const uint32_t cancelled = g_idea_toggle_requested;
  g_idea_toggle_requested = 0;
  rt_hw_interrupt_enable(level);
  if (cancelled) {
    // IDEA_STATE 15: shutdown cancels b queued clicks; no new audio files.
    micband_diag_event(MICBAND_DIAG_IDEA_STATE, 15, cancelled, 0);
#ifndef MICBAND_HW_V2
    micband_sf32_display_kick();
#endif
  }
}

static void idea_extend_mark(void) {
  if (!g_idea.open || micband_sf32_millis() - g_recording_mark_started_ms <= kShortMarkMs) return;
  // No sidecars have been published for this copy. The hour files already
  // contain these samples and keep their normal hourly transfer schedule.
  const bool closed = micband_sf32_storage_close(&g_idea.file);
  g_idea.open = false;
  if (closed) discard_recording_copy(g_idea);
  rt_kprintf("[micband] mark continues on hour recording\n");
}

static bool queue_current_recording(bool &has_audio, bool *deferred = nullptr);

bool idea_close(const char *reason) {
  if (!g_recording_mark_open) return true;
  g_recording_mark_open = false;
  const bool manual = reason && strcmp(reason, "manual") == 0;
  micband_diag_event(MICBAND_DIAG_IDEA_STATE, 4, g_idea_display_on, 0);
  /* Stop feedback is immediate; buffered audio and sidecars continue sealing
   * in the recorder worker after the ring has visibly turned off. */
  idea_publish_display(false);
  if (!g_idea.open) {
    if (!manual) return true;
    bool has_audio = false;
    const uint64_t marked_end = micband_sf32_clock_epoch_ms();
    const bool sealed = queue_current_recording(has_audio);
    const bool ok = sealed && remember_recording_mark(g_idea.start_ts, marked_end);
    rt_kprintf("[micband] mark ended after %lums, hour tail=%s\n",
               static_cast<unsigned long>(micband_sf32_millis() - g_recording_mark_started_ms),
               !ok ? "failed" : has_audio ? "queued" : "empty");
    return ok;
  }
  const bool ok = seal_recording(g_idea, flush_ogg_audio_page(g_idea, true));
  g_idea.open = false;
  micband_diag_event(MICBAND_DIAG_IDEA_STATE, 5, ok, 0);
  rt_kprintf("[micband] idea close (%s) %s bytes=%lu\n",
             reason, g_idea.name, (unsigned long)g_idea.data_bytes);
  if (ok) {
    if (manual) fmt(g_sync_priority_recording, sizeof(g_sync_priority_recording), "%s", g_idea.name);
    request_transfer();
  }
  return ok;
}

bool idea_open(void) {
  if (g_recording_mark_open) return true;
  micband_diag_event(MICBAND_DIAG_IDEA_STATE, 1, g_idea_display_on, 0);
  /* Round JDI gives feedback immediately, before SD/encoder work. A failed
   * open rolls it back below. Square EPD keeps its established buzzer-only
   * quick-note feedback to avoid a 20s full refresh per click. */
#ifdef MICBAND_HW_V2
  /* v2 墨水屏整屏刷新约 21s,光圈提示延迟明显;速记开关改用蜂鸣器即时反馈,不驱动屏幕。 */
  micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_IDEA_ON,
                                  "idea-recording-start");
#else
  idea_publish_display(true);
#endif
  // 门控懒开段后,静音期小时段可能未开;单击速记前先强制开当前小时段
  // (速记与小时段双写,提前开段无副作用),避免点击被吞、亮条不亮。
  if (!g_segment.open) open_segment();
  if (!g_segment.open || !g_segment.encoder) {
    rt_kprintf("[micband] idea open rejected; recorder not running\n");
    micband_diag_event(MICBAND_DIAG_IDEA_STATE, 10, 0, 0);
    idea_publish_display(false);
    return false;
  }
  const uint64_t now = micband_sf32_clock_epoch_ms();
  memset(&g_idea, 0, sizeof(g_idea));
  g_idea.start_ts = now;
  g_idea.first_sample_ts = now;
  // 来源必须写 app_epoch_ms:App 端 hasTrustedAudioStartTs 只认
  // rtc|sidecar|filename|esp|app_epoch_ms,本时钟正是 BLE 下发的 app epoch
  fmt(g_idea.start_ts_source, sizeof(g_idea.start_ts_source), "app_epoch_ms");
  g_idea.pre_skip_48k = g_segment.pre_skip_48k;  // 共享 encoder 的 lookahead
  g_idea.ogg_serial = 0x4d494445UL ^ static_cast<uint32_t>(now);  // "MIDE"
  g_idea.ogg_pending_granulepos = -1;
  rt_enter_critical();
  g_idea.dropped_counter_start = g_pcm_ring_dropped;
  g_idea.rec_gap_counter_start = g_pcm_write_gap_samples;
  rt_exit_critical();
  make_idea_paths(g_idea, now);
  if (recording_name_busy(g_idea.name) ||
      !micband_sf32_storage_open_recording(g_idea.audio_path, 0, &g_idea.file)) {
    micband_diag_event(MICBAND_DIAG_IDEA_STATE, 11, 0, 0);
    rt_kprintf("[micband] idea open failed %s\n", g_idea.audio_path);
    idea_publish_display(false);
    return false;
  }
  if (!write_opus_headers(g_idea)) {
    micband_diag_event(MICBAND_DIAG_IDEA_STATE, 12, 0, 0);
    if (micband_sf32_storage_close(&g_idea.file)) discard_recording_copy(g_idea);
    rt_kprintf("[micband] idea headers failed %s\n", g_idea.name);
    idea_publish_display(false);
    return false;
  }
  g_idea.open = true;
  g_recording_mark_open = true;
  g_recording_mark_started_ms = micband_sf32_millis();
  micband_diag_event(MICBAND_DIAG_IDEA_STATE, 2, g_idea_display_on, 0);
  rt_kprintf("[micband] mark started %s\n", g_idea.name);
  return true;
}

// Single clicks publish intent. The recorder worker owns the audio files.
void idea_click_handler(void) {
  if (g_storage_operation_in_progress) return;
  const rt_base_t level = rt_hw_interrupt_disable();
  const uint32_t pending = g_idea_toggle_requested;
  const bool shutting_down = g_shutdown_requested;
  const bool accepted = !shutting_down && pending < kIdeaPendingLimit &&
                        g_recording_ready && capture_allowed();
  const bool display = g_idea_display_on;
  const bool open = g_recording_mark_open;
  if (accepted) ++g_idea_toggle_requested;
  rt_hw_interrupt_enable(level);
  if (!accepted) {
    // IDEA_STATE 13: queue overflow; 14: shutdown rejection. b=pending count.
    // Rejected input does not flip the ring and is never replayed automatically.
    micband_diag_event(MICBAND_DIAG_IDEA_STATE, shutting_down ? 14 : 13, pending, 0);
    return;
  }
  micband_diag_event(MICBAND_DIAG_IDEA_REQUEST, pending, display, open);
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
  /* Pending-click parity makes the round-screen ring respond before the
   * recorder worker reaches SD I/O. The square-screen policy remains buzzer
   * only and therefore intentionally does not request an EPD frame here. */
#ifndef MICBAND_HW_V2
  micband_sf32_display_kick();
#endif
}

void power_key_single_click_handler(void) {
#ifndef MICBAND_HW_V2
  uint32_t pressed_ms = 0;
  const bool physical = micband_sf32_power_key_single_press_ms(&pressed_ms);
  const uint32_t presented = g_button_pairing.active
      ? micband_sf32_display_pairing_presented_at_ms("Click once") : 0u;
#endif
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  const uint32_t physical_click_ms =
      micband_sf32_power_key_last_single_click_ms();
  const rt_base_t pair_level = rt_hw_interrupt_disable();
#ifndef MICBAND_HW_V2
  const uint32_t dispatch_ms = micband_sf32_millis();
  const bool consumed = g_button_pairing.active || g_button_pairing.completing ||
      g_pair_reset_in_progress || (physical && g_button_pairing.retired &&
      dispatch_ms - pressed_ms >= dispatch_ms - g_button_pairing.retired_at_ms);
  // No diagnostic dispatch, held key or press before the matching frame.
  const bool eligible = physical && g_button_pairing.prompt_queued && presented != 0 &&
      micband_policy::time_at_or_before(g_button_pairing.opened_at_ms, presented) &&
      micband_policy::time_at_or_before(presented, pressed_ms);
#else
  const bool eligible = true;
#endif
  const bool accepted = eligible && ble.connected && !g_pair_reset_in_progress &&
      micband_policy::pair_accept_click(
          g_button_pairing, ble.conn_generation, physical_click_ms);
  uint32_t accepted_deadline = 0u;
  if (accepted) {
    g_button_pair_click = g_button_pairing;
    accepted_deadline = g_button_pair_click.deadline_ms;
    g_button_pair_click_requested = true;
  }
  rt_hw_interrupt_enable(pair_level);
  if (accepted) {
    /* The same physical click may dismiss ID, but pairing confirmation owns
     * the click and must never fall through into the recording shortcut. */
#ifdef MICBAND_HW_V2
    (void)micband_sf32_display_hide_pairable_id();
#endif
    rt_kprintf("[micband] physical button pairing confirmation captured "
               "gen=%lu click=%lums deadline=%lums\n",
               (unsigned long)ble.conn_generation,
               (unsigned long)physical_click_ms,
               (unsigned long)accepted_deadline);
    return;
  }
#ifndef MICBAND_HW_V2
  if (consumed) return;
#else
  if (micband_sf32_display_hide_pairable_id()) {
    rt_kprintf("[micband] single click consumed by pairable ID hide\n");
    return;
  }
#endif
  if (!g_storage_operation_in_progress && g_ota_seal_state == OTA_SEAL_IDLE && g_recording_ready) {
    idea_click_handler();
  }
}

void queue_segment_reschedule_after_clock_sync(uint64_t epoch_ms) {
  if (!valid_epoch_ms(epoch_ms)) return;
  rt_enter_critical();
  g_pending_clock_segment_start_ms = hour_floor_ms(epoch_ms);
  rt_exit_critical();
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
}

bool apply_pending_clock_segment_reschedule(void) {
  uint64_t target_segment_start = 0;
  rt_enter_critical();
  target_segment_start = g_pending_clock_segment_start_ms;
  g_pending_clock_segment_start_ms = 0;
  rt_exit_critical();
  if (target_segment_start == 0) return true;
  if (target_segment_start != g_last_seen_slot_ms) g_silence_from_ms = 0;
  const uint64_t now = micband_sf32_clock_epoch_ms();
  if (g_segment.open && pending_capture_ms(g_segment.start_ts)) return true;
  const uint64_t pending = pending_capture_ms();
  if (pending) target_segment_start = hour_floor_ms(pending);
  else if (valid_epoch_ms(now)) target_segment_start = hour_floor_ms(now);

  if (g_segment.open &&
      (target_segment_start < g_segment.start_ts ||
       target_segment_start >= g_segment.end_ts)) {
    rt_kprintf("[micband] clock sync rotated open segment %s epoch=%llu slot=%llu..%llu\n",
               g_segment.name,
               (unsigned long long)target_segment_start,
               (unsigned long long)g_segment.start_ts,
               (unsigned long long)g_segment.end_ts);
    if (!rotate_segment()) {
      rt_enter_critical();
      if (g_pending_clock_segment_start_ms == 0) {
        g_pending_clock_segment_start_ms = target_segment_start;
      }
      rt_exit_critical();
      return false;
    }
  }
  if (!g_segment.open) {
    g_next_segment_start_ms = target_segment_start;
  }
  return true;
}

bool append_sample_at(int16_t sample, uint64_t now) {
  if (now == 0) return true;
  if (g_segment.open && g_segment.end_ts && (now < g_segment.start_ts || now >= g_segment.end_ts)) {
    if (!rotate_segment()) {
      ++g_pcm_write_gap_samples;
      return false;
    }
  }
  if (!g_segment.open && !open_segment(now)) {
    ++g_pcm_write_gap_samples;
    note_write_failure();
    return false;
  }
  if (g_segment.first_sample_ts == 0) {
    g_segment.first_sample_ts = now;
  }

  // VAD span:样本真正落段时记账(基线取加样前)。门控关闭/bypass 时整段
  // 连续,只会产生一个覆盖全程的 span,映射退化为恒等——语义依然正确。
  if (!g_span_open) span_begin(now);

  const micband::RecordingGainResult gained = micband::applyRecordingGain(sample);
  g_segment.pcm_frame[g_segment.frame_samples] = gained.sample;
  g_segment.pcm_limited[g_segment.frame_samples] = gained.limited ? 1U : 0U;
  g_segment.frame_samples += 1;

  if (g_segment.frame_samples >= kOpusFrameSamples) {
    const bool final_frame = g_segment.end_ts > 0 && now >= g_segment.end_ts;
    if (!encode_current_frame(g_segment, final_frame) ||
        (!final_frame && !persist_current_hour_progress(false))) {
      return finish_segment(false, false);
    }
    if (final_frame) return rotate_segment();
  }
  return true;
}

uint64_t sample_epoch_ms_from_anchor(uint64_t sample_index,
                                     uint64_t anchor_sample,
                                     uint64_t anchor_epoch_ms) {
  if (anchor_epoch_ms == 0 || anchor_sample == 0) return 0;
  if (sample_index + 1 >= anchor_sample) return anchor_epoch_ms;

  const uint64_t delta_samples = anchor_sample - sample_index - 1;
  const uint64_t delta_ms =
      (delta_samples * 1000ULL) / static_cast<uint64_t>(micband::kSampleRate);
  if (anchor_epoch_ms <= delta_ms) return 0;
  return anchor_epoch_ms - delta_ms;
}

// The lost tail can cross the hour before a new file is opened. Use capture
// time, not the worker's wall clock. This hint never changes quality counts.
static uint64_t g_lost_tail_hour_ms = 0;
static void note_lost_tail(uint64_t last) {
  const CaptureAnchor a = capture_anchor(last);
  g_lost_tail_hour_ms = hour_floor_ms(sample_epoch_ms_from_anchor(last, a.sample, a.epoch_ms));
}

bool append_samples_at(const int16_t *samples, uint32_t count, uint64_t first_sample_index) {
  if (!samples || count == 0) return true;

  if (first_sample_index < g_expected_sample) g_pause_tail = 0;
  CaptureAnchor anchor = {first_sample_index, 0};
  for (uint32_t i = 0; i < count; ++i) {
    const uint64_t index = first_sample_index + i;
    if (index == anchor.sample) {
      CaptureAnchor edge = {};
      anchor = capture_anchor(index, &edge);
      if (edge.sample && !edge.epoch_ms) g_pause_tail = 0;
      if (edge.epoch_ms && (i || index == g_expected_sample) && g_span_open &&
          !g_span_count && g_pause_tail > kVadMaxSpans - kMaxPauseCuts) {
        const uint64_t at = sample_epoch_ms_from_anchor(index, anchor.sample, anchor.epoch_ms);
        const uint64_t fed = hour_recorded_samples(g_segment);
        if (at <= edge.epoch_ms) g_pause_tail = 0;
        else if (at > edge.epoch_ms + 1 && at < g_segment.end_ts && at >= g_segment.start_ts &&
                 fed && !g_span_open_base_samples &&
                 fed % (micband::kSampleRate / 1000) == 0) {
          // Source offset after the pause, and file position at the cut, both in ms.
          --g_pause_tail;
          g_span_src_ms[g_pause_tail] = static_cast<uint32_t>(at - g_segment.start_ts);
          g_span_dur_ms[g_pause_tail] = duration_ms_for_samples(fed);
        }
      }
    }
    const uint64_t now = sample_epoch_ms_from_anchor(index, anchor.sample, anchor.epoch_ms);
    if (!append_sample_at(samples[i], now)) {
      g_pcm_write_gap_samples += count - i - 1;
      note_lost_tail(first_sample_index + count - 1);
      return false;
    }
    // A forward gap may hide a clock change. Opening a new file clears the
    // expected index, so a gap between files leaves the previous one intact.
    if (!i && g_expected_sample && index > g_expected_sample) g_pause_tail = 0;
  }
  g_expected_sample = first_sample_index + count;
  return true;
}

// ---- VAD 门控核心(全部 worker 上下文) ----
// 数据流:drain 弹出的每个样本先过这里;判静音进 pre-roll 暂存环(满则最老
// 的永久丢弃=真正省下的部分),判人声则回灌 pre-roll 后走原 append 路径。
// append 路径(小时滚动/增益/编码/span 记账)完全不动。

void persist_vad_config(void) {
  micband_sf32_storage_write_text(kVadConfigPath, g_vad_gate_enabled ? "1\n" : "0\n");
}

bool read_night_config_record(const char *path,
                              MicbandNightConfigRecord *record,
                              bool *io_error = 0) {
  if (io_error) *io_error = false;
  if (!path || !record) return false;
  memset(record, 0, sizeof(*record));
  MicbandSf32File file;
  if (!micband_sf32_storage_open_read(path, &file)) {
    if (io_error) *io_error = micband_sf32_storage_path_status(path) != 0;
    return false;
  }
  const int32_t n = micband_sf32_storage_read(&file, record, sizeof(*record));
  const bool closed = micband_sf32_storage_close(&file);
  if (io_error) *io_error = n < 0 || !closed;
  return closed && n == (int32_t)sizeof(*record) &&
         micband_night_config_valid(record);
}

bool persist_night_config_values(bool enabled, uint16_t start_minute,
                                 uint16_t end_minute) {
  if (!micband_night_config_values_valid(enabled, start_minute, end_minute)) {
    return false;
  }
  MicbandNightConfigRecord slot_a = {};
  MicbandNightConfigRecord slot_b = {};
  bool a_io_error = false, b_io_error = false;
  const bool a_valid = read_night_config_record(MICBAND_NIGHT_CONFIG_SLOT_A,
                                                 &slot_a, &a_io_error);
  const bool b_valid = read_night_config_record(MICBAND_NIGHT_CONFIG_SLOT_B,
                                                 &slot_b, &b_io_error);
  if (a_io_error || b_io_error) return false;
  MicbandNightConfigRecord selected = {};
  uint8_t selected_slot = 1u;  // no valid slot -> first write A
  const bool has_selected = micband_night_config_select(
      a_valid ? &slot_a : 0, b_valid ? &slot_b : 0, &selected,
      &selected_slot);
  const uint32_t generation = has_selected ? selected.generation + 1u : 1u;
  MicbandNightConfigRecord next;
  micband_night_config_build(&next, generation, enabled, start_minute,
                             end_minute);
  const char *target = selected_slot == 0u
      ? MICBAND_NIGHT_CONFIG_SLOT_B : MICBAND_NIGHT_CONFIG_SLOT_A;
  MicbandSf32File file;
  if (!micband_sf32_storage_open_write(target, &file)) return false;
  bool ok = micband_sf32_storage_write(&file, &next, sizeof(next)) &&
            micband_sf32_storage_sync(&file);
  if (!micband_sf32_storage_close(&file)) ok = false;
  if (!ok) return false;
  MicbandNightConfigRecord verify = {};
  return read_night_config_record(target, &verify) &&
         memcmp(&verify, &next, sizeof(next)) == 0;
}

#ifdef MICBAND_HW_V2
bool read_buzzer_config(const char *path, MicbandBuzzerConfig *record, bool *io_error) {
  *io_error = false;
  memset(record, 0, sizeof(*record));
  MicbandSf32File file;
  if (!micband_sf32_storage_open_read(path, &file)) {
    *io_error = micband_sf32_storage_path_status(path) != 0;
    return false;
  }
  const int32_t count = micband_sf32_storage_read(&file, record, sizeof(*record));
  uint8_t trailing = 0;
  const int32_t extra = count == (int32_t)sizeof(*record)
      ? micband_sf32_storage_read(&file, &trailing, 1) : 0;
  const bool closed = micband_sf32_storage_close(&file);
  *io_error = count < 0 || extra < 0 || !closed;
  const bool valid = closed && extra == 0 && count == (int32_t)sizeof(*record) &&
                     micband_buzzer_config_valid(record);
  if (!valid) memset(record, 0, sizeof(*record));
  return valid;
}

bool persist_buzzer_config(uint8_t level) {
  if (level > MICBAND_BUZZER_ON) return false;
  MicbandBuzzerConfig slots[2] = {};
  bool error[2] = {};
  read_buzzer_config(MICBAND_BUZZER_CONFIG_A, &slots[0], &error[0]);
  read_buzzer_config(MICBAND_BUZZER_CONFIG_B, &slots[1], &error[1]);
  if (error[0] || error[1]) return false;
  const int newest = micband_buzzer_config_newest(&slots[0], &slots[1]);
  if (newest >= 0 && slots[newest].level == level) return true;
  MicbandBuzzerConfig next;
  micband_buzzer_config_build(&next, newest < 0 ? 1u : slots[newest].generation + 1u, level);
  const char *target = newest == 0 ? MICBAND_BUZZER_CONFIG_B : MICBAND_BUZZER_CONFIG_A;
  MicbandSf32File file;
  if (!micband_sf32_storage_open_write(target, &file)) return false;
  bool ok = micband_sf32_storage_write(&file, &next, sizeof(next)) &&
            micband_sf32_storage_sync(&file);
  if (!micband_sf32_storage_close(&file)) ok = false;
  if (!ok) return false;
  MicbandBuzzerConfig verify = {};
  return read_buzzer_config(target, &verify, &error[0]) &&
         memcmp(&next, &verify, sizeof(next)) == 0;
}

void restore_buzzer_config(void) {
  if (g_buzzer_config_ready) return;
  MicbandBuzzerConfig slots[2] = {};
  bool error[2] = {};
  read_buzzer_config(MICBAND_BUZZER_CONFIG_A, &slots[0], &error[0]);
  read_buzzer_config(MICBAND_BUZZER_CONFIG_B, &slots[1], &error[1]);
  if (error[0] || error[1]) return;
  const int newest = micband_buzzer_config_newest(&slots[0], &slots[1]);
  if (newest < 0 && (micband_sf32_storage_path_status(MICBAND_BUZZER_CONFIG_A) != 0 ||
                    micband_sf32_storage_path_status(MICBAND_BUZZER_CONFIG_B) != 0)) return;
  const uint8_t level = newest < 0 ? (uint8_t)MICBAND_BUZZER_ON : (uint8_t)slots[newest].level;
  g_buzzer_config_ready = micband_sf32_buzzer_set_level(level);
}
#endif

void restore_vad_config(void) {
  char buf[8] = {0};
  if (!read_storage_text(kVadConfigPath, buf, sizeof(buf))) return;
  g_vad_gate_enabled = buf[0] != '0';
  rt_kprintf("[micband] vad gate restored enabled=%d\n", g_vad_gate_enabled ? 1 : 0);
}

void restore_night_config(void) {
  g_night_config_ready = false;
  MicbandNightConfigRecord slot_a = {};
  MicbandNightConfigRecord slot_b = {};
  bool a_io_error = false, b_io_error = false;
  const bool a_valid = read_night_config_record(MICBAND_NIGHT_CONFIG_SLOT_A,
                                                 &slot_a, &a_io_error);
  const bool b_valid = read_night_config_record(MICBAND_NIGHT_CONFIG_SLOT_B,
                                                 &slot_b, &b_io_error);
  // An unreadable slot may be newer than its readable peer; do not guess.
  if (a_io_error || b_io_error) return;
  MicbandNightConfigRecord selected = {};
  if (micband_night_config_select(a_valid ? &slot_a : 0,
                                  b_valid ? &slot_b : 0,
                                  &selected, 0)) {
    g_night_shutdown_enabled = selected.enabled != 0u;
    g_night_start_minute = (uint16_t)selected.start_minute;
    g_night_end_minute = (uint16_t)selected.end_minute;
    g_night_config_ready = true;
    rt_kprintf("[micband] night shutdown restored slot gen=%lu enabled=%d window=%u-%u\n",
               (unsigned long)selected.generation,
               g_night_shutdown_enabled ? 1 : 0,
               (unsigned)g_night_start_minute,
               (unsigned)g_night_end_minute);
    return;
  }

  // A broken/unreadable modern setting must not fall back to an old schedule.
  if (micband_sf32_storage_path_status(MICBAND_NIGHT_CONFIG_SLOT_A) != 0 ||
      micband_sf32_storage_path_status(MICBAND_NIGHT_CONFIG_SLOT_B) != 0) {
    rt_kprintf("[micband] night config unreadable; automatic sleep deferred\n");
    return;
  }
  const int legacy_status = micband_sf32_storage_path_status(kNightConfigPath);
  if (legacy_status == 0) {
    g_night_config_ready = true; // Proven first use, not an I/O error.
    return;
  }
  if (legacy_status < 0) return;
  char buf[128] = {0};
  MicbandSf32File file;
  if (!micband_sf32_storage_open_read(kNightConfigPath, &file)) return;
  const int32_t n = micband_sf32_storage_read(&file, buf, sizeof(buf) - 1u);
  const bool closed = micband_sf32_storage_close(&file);
  if (!closed || n <= 0 || n >= (int32_t)sizeof(buf) - 1 || strlen(buf) != (size_t)n) return;
  if (strncmp(buf, "enabled=", 8) == 0) {
    unsigned enabled = 0, start = 0, end = 0;
    int consumed = 0;
    const int fields = sscanf(buf, "enabled=%1u start_minute=%4u end_minute=%4u %n",
                              &enabled, &start, &end, &consumed);
    if (fields != 3 || consumed != n) {
      consumed = 0;
      if (sscanf(buf, "enabled=%1u %n", &enabled, &consumed) != 1 || consumed != n) return;
      start = kNightDefaultStartMinute;
      end = kNightDefaultEndMinute;
    }
    if (enabled > 1u || start >= 1440u || end >= 1440u || start == end) return;
    g_night_start_minute = (uint16_t)start;
    g_night_end_minute = (uint16_t)end;
    g_night_shutdown_enabled = enabled != 0;
  } else {
    /* Backward compatible with the original one-byte enabled-only file. */
    if ((buf[0] != '0' && buf[0] != '1') ||
        strspn(buf + 1, " \r\n\t") != strlen(buf + 1)) return;
    g_night_shutdown_enabled = buf[0] != '0';
  }
  /* One-time migration is additive: keep the legacy file as recovery evidence
   * until a later maintenance release explicitly retires it. */
  if (!persist_night_config_values(g_night_shutdown_enabled,
                                   g_night_start_minute,
                                   g_night_end_minute)) {
    rt_kprintf("[micband] legacy night config migration deferred\n");
  }
  rt_kprintf("[micband] night shutdown restored enabled=%d window=%u-%u\n",
             g_night_shutdown_enabled ? 1 : 0,
             (unsigned)g_night_start_minute,
             (unsigned)g_night_end_minute);
  g_night_config_ready = true;
}

// 任何 VAD 初始化失败都 fail-open(g_vad_inst=NULL → 门恒开全录):
// 门控是省电优化,绝不能反过来变成丢音故障点。
void vad_setup(void) {
  if (g_vad_inst) return;
  VadInst *inst = RT_NULL;
  if (WebRtcVad_Create(&inst) != 0 || !inst) {
    rt_kprintf("[micband] vad create failed; gate fail-open\n");
    return;
  }
  if (WebRtcVad_Init(inst) != 0 ||
      WebRtcVad_set_mode(inst, kVadAggressiveness) != 0 ||
      WebRtcVad_ValidRateAndFrameLength(micband::kSampleRate,
                                        static_cast<int>(kVadFrameSamples)) != 0) {
    rt_kprintf("[micband] vad init failed; gate fail-open\n");
    WebRtcVad_Free(inst);
    return;
  }
  g_vad_inst = inst;
  rt_kprintf("[micband] vad ready mode=%d frame=%lums preroll=%lums merge_gap=%lums\n",
             kVadAggressiveness,
             (unsigned long)kOpusFrameMs,
             (unsigned long)(kVadPrerollSamples * 1000UL / micband::kSampleRate),
             (unsigned long)kVadMergeGapMs);
}

void vad_preroll_reset(void) {
  g_vad_preroll_write = 0;
  g_vad_preroll_count = 0;
  g_vad_preroll_first_index = 0;
}

void vad_preroll_push(const int16_t *samples, uint32_t count, uint64_t first_index) {
  for (uint32_t i = 0; i < count; ++i) {
    if (g_vad_preroll_count >= kVadPrerollSamples) {
      // 溢出弹最老:这才是被门控真正省掉的样本
      g_vad_preroll_count -= 1;
      g_vad_preroll_first_index += 1;
      g_vad_dropped_samples += 1;
    }
    if (g_vad_preroll_count == 0) g_vad_preroll_first_index = first_index + i;
    g_vad_preroll[g_vad_preroll_write] = samples[i];
    g_vad_preroll_write = (g_vad_preroll_write + 1) % kVadPrerollSamples;
    g_vad_preroll_count += 1;
  }
}

// 起声回灌:pre-roll 环按原始样本索引整体送 append(epoch 经 anchor 回推,
// 与实时样本同一时间学;懒开段/span 记账在 append 内自然发生)。
bool vad_preroll_flush(void) {
  int16_t buf[kOpusFrameSamples];
  while (g_vad_preroll_count > 0) {
    uint32_t n = g_vad_preroll_count < kOpusFrameSamples
        ? g_vad_preroll_count : kOpusFrameSamples;
    const uint32_t read_base =
        (g_vad_preroll_write + kVadPrerollSamples - g_vad_preroll_count) % kVadPrerollSamples;
    for (uint32_t i = 0; i < n; ++i) {
      buf[i] = g_vad_preroll[(read_base + i) % kVadPrerollSamples];
    }
    if (!append_samples_at(buf, n, g_vad_preroll_first_index)) {
      // 写失败:剩余 pre-roll 记入写盘缺口后丢弃,不让旧样本阻塞实时流
      rt_enter_critical();
      g_pcm_write_gap_samples += g_vad_preroll_count - n;
      rt_exit_critical();
      note_lost_tail(g_vad_preroll_first_index + g_vad_preroll_count - 1);
      vad_preroll_reset();
      return false;
    }
    g_vad_preroll_count -= n;
    g_vad_preroll_first_index += n;
  }
  return true;
}

// ---- 异步 VAD2 助手(全部 mbrec 上下文,除 worker 本体) ----

void vad2_window_begin(MicbandVad2Phase phase) {
  g_vad2_gen += 1;
  g_vad2_phase = phase;
  g_vad2_submitted = 0;
  g_vad2_window_start_ms = micband_sf32_millis();
  // 记录本窗在确认 FIFO 里的起点——veto 只回收本窗的帧,
  // 补录存量(mark 之前)不属于本窗,照常分片落盘
  g_vad2_confirm_mark = g_vad2_confirm_count;
  // 诊断:一级能量门开窗时刻
  if (phase == VAD2_CONFIRM) rt_kprintf("[micband] vad2 window open (gate triggered)\n");
}

// 作废当前窗口:gen+1 让在途任务与迟到裁决全部失效,无需清队列
void vad2_window_cancel(void) {
  g_vad2_gen += 1;
  g_vad2_phase = VAD2_IDLE;
}

void vad2_submit_frame(const int16_t *pcm) {
  if (g_vad2_submitted >= kVad2ConfirmFrames) return;  // 每窗 50 帧封顶
  if (g_vad2_q_write - g_vad2_q_read >= kVad2QueueFrames) return;  // 队满丢弃(超时兜底)
  Vad2Job &job = g_vad2_queue[g_vad2_q_write % kVad2QueueFrames];
  job.gen = g_vad2_gen;
  memcpy(job.pcm, pcm, sizeof(job.pcm));
  g_vad2_q_write = g_vad2_q_write + 1;
  g_vad2_submitted += 1;
  if (g_vad2_sem) rt_sem_release(g_vad2_sem);
}

// 裁决查询:0=未出,1=pass,2=veto(gen 不配对的迟到裁决视为未出)
int vad2_poll_verdict(void) {
  if (g_vad2_verdict_gen != g_vad2_gen) return 0;
  return g_vad2_verdict;
}

/*
 * 分片补录:开门瞬间 pre-roll(≤2.5s)+确认缓冲(≤8s)。
 * 一次性编码落盘会占用较多 CPU 并挤爆 PCM 环;确认缓冲改为 FIFO,
 * 每帧实时音频顺带补录 kVad2BackfillFramesPerFeed 帧存量,
 * 新帧压 FIFO 尾保时序;静音帧同样带动补录,停顿即快速清空。
 * pre-roll 仍同步落盘,保证实现简单。
 */
bool vad2_confirm_push(const int16_t *pcm, uint64_t first_index) {
  if (g_vad2_confirm_count >= kVad2ConfirmBufFrames) return false;
  const uint32_t slot = (g_vad2_confirm_head + g_vad2_confirm_count) % kVad2ConfirmBufFrames;
  memcpy(g_vad2_confirm_buf[slot], pcm,
         kVadFrameSamples * sizeof(int16_t));
  g_vad2_confirm_idx[slot] = first_index;
  g_vad2_confirm_count += 1;
  return true;
}

/* 补录一步:预算内从 FIFO 头逐帧落盘(按原索引,时序在 pre-roll 之后、
 * 实时帧之前——实时帧在补录期间压 FIFO 尾,天然排队)。清空即收工。
 * 写失败沿用旧策略:剩余记写盘缺口后丢弃,不阻塞实时流。 */
bool vad2_backfill_step(uint32_t budget_frames) {
  bool ok = true;
  while (budget_frames > 0 && g_vad2_confirm_count > 0) {
    const uint32_t slot = g_vad2_confirm_head;
    if (!append_samples_at(g_vad2_confirm_buf[slot], kVadFrameSamples,
                           g_vad2_confirm_idx[slot])) {
      const uint32_t lost = (g_vad2_confirm_count - 1) * kVadFrameSamples;
      const uint32_t last = (slot + g_vad2_confirm_count - 1) % kVad2ConfirmBufFrames;
      note_lost_tail(g_vad2_confirm_idx[last] + kVadFrameSamples - 1);
      rt_enter_critical();
      g_pcm_write_gap_samples += lost;
      rt_exit_critical();
      g_vad2_confirm_count = 0;
      g_vad2_confirm_head = 0;
      g_vad2_confirm_mark = 0;
      g_vad2_backfill_active = false;
      return false;
    }
    g_vad2_confirm_head = (g_vad2_confirm_head + 1) % kVad2ConfirmBufFrames;
    g_vad2_confirm_count -= 1;
    if (g_vad2_confirm_mark > 0) g_vad2_confirm_mark -= 1;
    budget_frames -= 1;
  }
  if (g_vad2_confirm_count == 0) {
    g_vad2_confirm_head = 0;
    g_vad2_confirm_mark = 0;
    g_vad2_backfill_active = false;
  }
  return ok;
}

// 同步清空(关机封段/门控旁路切换等必须立刻排干的场景;补录常态走分片)
bool vad2_confirm_flush_append(void) {
  bool ok = true;
  while (g_vad2_confirm_count > 0) {
    if (!vad2_backfill_step(64)) return false;
  }
  g_vad2_backfill_active = false;
  return ok;
}

// 确认否决:只回收本确认窗的帧(mark 起点;补录存量不属于本窗,不动),
// 进 pre-roll 保住紧随其后真开口时的上文,零字节落盘
void vad2_confirm_recycle_to_preroll(void) {
  /* 统计探针:二级只判开头 50 帧(1s),而 RNNoise 裁决较慢,
   * 期间未判决的帧会进入 pre-roll 环;此处单独记录回收帧数及因超容丢弃的毫秒数,
   * 用于判断是否漏掉真人声开头。 */
  const uint64_t dropped_before = g_vad_dropped_samples;
  const uint32_t recycled = g_vad2_confirm_count > g_vad2_confirm_mark
                                ? g_vad2_confirm_count - g_vad2_confirm_mark
                                : 0;
  for (uint32_t i = g_vad2_confirm_mark; i < g_vad2_confirm_count; ++i) {
    const uint32_t slot = (g_vad2_confirm_head + i) % kVad2ConfirmBufFrames;
    vad_preroll_push(g_vad2_confirm_buf[slot], kVadFrameSamples, g_vad2_confirm_idx[slot]);
  }
  const uint32_t lost_ms =
      (uint32_t)((g_vad_dropped_samples - dropped_before) * 1000u / micband::kSampleRate);
  rt_kprintf("[micband] vad2 veto recycle frames=%lu (%lums) evicted=%lums\n",
             (unsigned long)recycled,
             (unsigned long)(recycled * kOpusFrameMs),
             (unsigned long)lost_ms);
  g_vad2_confirm_count = g_vad2_confirm_mark;
  if (g_vad2_confirm_count == 0) g_vad2_confirm_head = 0;
}

// mbvad2 工作线程:唯一的 RNNoise 调用方;音频路径永不等它,
// 裁决经 volatile 对(verdict, verdict_gen)回传。
void micband_vad2_worker(void *parameter) {
  (void)parameter;
  uint32_t cur_gen = 0;
  uint32_t frames = 0;
  uint32_t run = 0;       // 当前连续 ≥阈值 帧数(连续帧判据)
  uint32_t best_run = 0;  // 观测:本窗最长连续,veto 日志用
  bool decided = false;
  int16_t pcm[kVadFrameSamples];
  while (g_recorder_running) {
    if (rt_sem_take(g_vad2_sem, RT_WAITING_FOREVER) != RT_EOK) continue;
    if (g_vad2_reset_pending) {
      // Only this thread owns the model while it may be processing a frame.
      g_vad2_q_read = g_vad2_q_write;
      micband_vad2_reset();
      g_vad2_reset_pending = false;
      if (g_pcm_sem) rt_sem_release(g_pcm_sem);
      continue;
    }
    while (g_vad2_q_read != g_vad2_q_write && !g_vad2_reset_pending && capture_allowed()) {
      const Vad2Job &job = g_vad2_queue[g_vad2_q_read % kVad2QueueFrames];
      const uint32_t gen = job.gen;
      memcpy(pcm, job.pcm, sizeof(pcm));
      g_vad2_q_read = g_vad2_q_read + 1;
      if (gen != cur_gen) {
        cur_gen = gen;
        frames = 0;
        run = 0;
        best_run = 0;
        decided = false;
      }
      if (decided) continue;  // 本窗已裁决,剩余帧直接丢
      frames += 1;
      const float prob = micband_vad2_feed_20ms(pcm);
      // 连续帧判据:真人声起句概率连续压线,噔噔瞬态高概率帧零散
      run = prob >= kVad2ProbThreshold ? run + 1 : 0;
      if (run > best_run) best_run = run;
      if (run >= kVad2HitMin) {
        decided = true;
        g_vad2_verdict = 1;
        g_vad2_verdict_gen = cur_gen;  // 必须后写:mbrec 先查 gen 再读 verdict
        rt_kprintf("[micband] vad2 pass run=%lu@%lu elapsed=%lums\n",
                   (unsigned long)run, (unsigned long)frames,
                   (unsigned long)(micband_sf32_millis() - g_vad2_window_start_ms));
      } else if (frames >= kVad2ConfirmFrames) {
        decided = true;
        g_vad2_verdict = 2;
        g_vad2_verdict_gen = cur_gen;
        rt_kprintf("[micband] vad2 veto best_run=%lu/%lu elapsed=%lums\n",
                   (unsigned long)best_run, (unsigned long)frames,
                   (unsigned long)(micband_sf32_millis() - g_vad2_window_start_ms));
      }
    }
  }
}

// 关门收口(静音满 gap / 二级否决共用):封 span、复位门态、作废在途窗
void vad_gate_close(void) {
  span_end();
  g_vad_voiced = false;
  g_vad_silence_ms = 0;
  vad2_window_cancel();
  g_vad2_open_elapsed_ms = 0;
  vad_preroll_reset();
}

bool vad_route_frame(bool speech, const int16_t *gained) {
  bool ok = true;
  // 分片补录:每帧(有声无声都算)顺带消化一小片存量——静音期即快速
  // 清空通道。统一在此推进,各分支不再各自整体 flush。
  if (g_vad2_backfill_active) {
    ok = vad2_backfill_step(kVad2BackfillFramesPerFeed) && ok;
  }
  // 一级判决历史(开门去抖窗)
  g_vad_open_history = static_cast<uint16_t>(
      ((g_vad_open_history << 1) | (speech ? 1U : 0U)) &
      ((1U << kVadOpenWindowFrames) - 1U));

  if (g_vad_voiced) {
    // 门开(已确认):正常落盘。补录进行中时本帧压 FIFO 尾保时序(补录存量
    // 是更早的音频,必须先落);FIFO 净流出恒 ≥1 帧/次,不会因此增长。
    if (g_vad2_backfill_active) {
      if (!vad2_confirm_push(g_vad_frame, g_vad_frame_first_index)) {
        // 理论到不了(净流出恒正);万一到了按旧法整体排干再落本帧,不丢音
        ok = vad2_confirm_flush_append() && ok;
        ok = append_samples_at(g_vad_frame, kVadFrameSamples, g_vad_frame_first_index) && ok;
      }
    } else {
      ok = append_samples_at(g_vad_frame, kVadFrameSamples, g_vad_frame_first_index) && ok;
    }

    if (g_vad2_ready && g_vad2_phase == VAD2_REATTEST) {
      vad2_submit_frame(gained);
      const int verdict = vad2_poll_verdict();
      if (verdict == 1) {
        g_vad2_phase = VAD2_IDLE;
        g_vad2_open_elapsed_ms = 0;  // 复核计时重新起算
      } else if (verdict == 2) {
        g_vad2_reattest_vetoes += 1;
        vad_gate_close();  // 持续噪声(风扇类)骗一级永 voiced,强制关门
        return ok;
      } else if (micband_sf32_millis() - g_vad2_window_start_ms >=
                 kVad2ReattestVerdictTimeoutMs) {
        // 裁决超时(队满丢帧/mbvad2 异常):弃窗 fail-open,20s 后再试
        vad2_window_cancel();
        g_vad2_open_elapsed_ms = 0;
      }
    } else if (g_vad2_ready) {
      // 常规开门态:累计连续开门时长,到点起复核窗
      g_vad2_open_elapsed_ms += kOpusFrameMs;
      if (g_vad2_open_elapsed_ms >= kVad2ReattestIntervalMs) {
        vad2_window_begin(VAD2_REATTEST);
      }
    }

    if (speech) {
      g_vad_silence_ms = 0;
    } else {
      g_vad_silence_ms += kOpusFrameMs;
      // 连续静音满 merge gap 关门。span 表将满时放弃关门——本小时余下全录,
      // 换取映射表绝对精确(确认后落盘让 span 只记真人声,饱和已属病态场景)
      if (g_vad_silence_ms >= kVadMergeGapMs && g_span_count + 1 < kVadMaxSpans) {
        vad_gate_close();
      }
    }
    return ok;
  }

  if (g_vad2_ready && g_vad2_phase == VAD2_CONFIRM) {
    // 确认窗(确认后落盘):帧只进内存缓冲 + 送 mbvad2,不写盘。
    // pass → pre-roll+缓冲整体落盘开门;veto → 缓冲回收进 pre-roll,零字节。
    vad2_submit_frame(gained);
    const bool buffered = vad2_confirm_push(g_vad_frame, g_vad_frame_first_index);
    const int verdict = vad2_poll_verdict();
    if (verdict == 1 || !buffered) {
      if (!buffered) {
        // 缓冲满 8s 裁决未出(mbvad2 落后/异常):fail-open,宁多录不漏话
        rt_kprintf("[micband] vad2 confirm buffer full; fail-open\n");
        vad2_window_cancel();
      } else {
        g_vad2_phase = VAD2_IDLE;
      }
      // 预录部分(最多 2.5s)仍同步回灌, 当前 PCM 主环容量为 8s.
      // 确认缓冲(≤8s)改分片补录,当轮只消化一小片,其余随后续帧摊还。
      const bool flushed = vad_preroll_flush();
      g_vad2_backfill_active = g_vad2_confirm_count > 0;
      ok = (g_vad2_backfill_active
                ? vad2_backfill_step(kVad2BackfillFramesPerFeed)
                : true) && flushed;
      if (!buffered) {
        // 当前帧没进缓冲(满触发 fail-open):补录进行中压 FIFO 尾排队保时序
        // (刚 step 过必有空位);存量已清则直落。两条路都不丢音。
        if (g_vad2_backfill_active) {
          if (!vad2_confirm_push(g_vad_frame, g_vad_frame_first_index)) {
            ok = vad2_confirm_flush_append() && ok;
            ok = append_samples_at(g_vad_frame, kVadFrameSamples,
                                   g_vad_frame_first_index) && ok;
          }
        } else {
          ok = append_samples_at(g_vad_frame, kVadFrameSamples,
                                 g_vad_frame_first_index) && ok;
        }
      }
      g_vad_voiced = true;
      g_vad_silence_ms = 0;
      g_vad2_open_elapsed_ms = 0;
    } else if (verdict == 2) {
      g_vad2_confirm_vetoes += 1;
      vad2_confirm_recycle_to_preroll();
      vad2_window_cancel();
      // 清去抖历史:噪声源还在时须重新凑满去抖窗才会再开窗,压住抖动
      g_vad_open_history = 0;
    }
    return ok;
  }

  // 关门态:开门去抖——门槛恒定(自适应收紧已移除,防自锁漏话)
  if (speech && __builtin_popcount(g_vad_open_history) >= static_cast<int>(kVadOpenVoicedMin)) {
    /* 为避免短句被整窗否决(日记录 veto 6/50, 仅剩 134B),
     * 在速记副本打开时跳过新的 VAD2 开门确认. 一级去抖仍生效,
     * 已经开始的确认和开门后的周期复核仍走上面的分支. */
    if (g_vad2_ready && !g_idea.open) {
      // 有二级:先进确认窗攒证据,落盘等 RNNoise 点头(g_vad_voiced 保持 false)
      vad2_window_begin(VAD2_CONFIRM);
      vad2_submit_frame(gained);
      vad2_confirm_push(g_vad_frame, g_vad_frame_first_index);
    } else {
      // 二级不可用或速记副本打开时, 达到去抖门槛后直接回灌并开门.
      const bool flushed = vad_preroll_flush();
      ok = append_samples_at(g_vad_frame, kVadFrameSamples, g_vad_frame_first_index) && flushed;
      g_vad_voiced = true;
      g_vad_silence_ms = 0;
      g_vad2_open_elapsed_ms = 0;
    }
  } else {
    vad_preroll_push(g_vad_frame, kVadFrameSamples, g_vad_frame_first_index);
  }
  return ok;
}

bool vad_gate_feed(const int16_t *samples, uint32_t count, uint64_t first_index) {
  // 仅手动关闭门控或 VAD 不可用时走全量旁路. 速记与小时录音
  // 共用门控, 速记副本另有下方的 frame_voiced 处理.
  // 放行顺序保持时序:pre-roll 存货(最老)→ 确认缓冲 → 攒帧余样 → 本批。
  if (!g_vad_gate_enabled || !g_vad_inst) {
    bool ok = vad_preroll_flush();
    if (g_vad2_confirm_count > 0) {
      ok = vad2_confirm_flush_append() && ok;
    }
    if (g_vad2_phase != VAD2_IDLE) vad2_window_cancel();
    if (g_vad_frame_fill > 0) {
      ok = append_samples_at(g_vad_frame, g_vad_frame_fill, g_vad_frame_first_index) && ok;
      g_vad_frame_fill = 0;
    }
    g_vad_voiced = true;
    g_vad_silence_ms = 0;
    return append_samples_at(samples, count, first_index) && ok;
  }

  bool ok = true;
  for (uint32_t i = 0; i < count; ++i) {
    if (g_vad_frame_fill == 0) g_vad_frame_first_index = first_index + i;
    g_vad_frame[g_vad_frame_fill++] = samples[i];
    if (g_vad_frame_fill < kVadFrameSamples) continue;
    g_vad_frame_fill = 0;
    /* 一级 VAD 能量预门:深静默(门全闭+无确认窗)时,原始域峰值低于
     * 门槛的帧跳过增益/HPF/GMM 计算,静默期 VAD1 计算量降低约 83%。
     * 每 6 帧仍全量运行 1 帧以更新 GMM 噪声模型;HPF 状态在跳过帧不推进,
     * 重启瞬态由全量帧吸收。原始峰值门槛见 kVad1GatePeakRaw。
     * mbctl {"type":"vad1_gate","enabled":0} 可关闭。 */
    if (g_vad1_energy_gate && !g_vad_voiced && g_vad2_phase == VAD2_IDLE) {
      int16_t peak = 0;
      for (uint32_t k = 0; k < kVadFrameSamples; ++k) {
        int16_t v = g_vad_frame[k];
        if (v < 0) v = (int16_t)-v;
        if (v > peak) peak = v;
      }
      if (peak < kVad1GatePeakRaw) {
        g_vad1_quiet_run += 1;
        if ((g_vad1_quiet_run % 6u) != 1u) {
          if (!vad_route_frame(false, g_vad_frame)) ok = false;
          continue;
        }
      } else {
        g_vad1_quiet_run = 0;
      }
    }
    // VAD 判定喂与编码同源的增益后信号——原始 -40dBFS 地板远低于
    // WebRTC/RNNoise 的常规工作量程,概率输出不可靠(噔噔瞬态误开门主源之一)。
    // 落盘路径不变仍走原始样本(append 内部统一加增益),此处仅判定用。
    int16_t gained[kVadFrameSamples];
    for (uint32_t k = 0; k < kVadFrameSamples; ++k) {
      gained[k] = micband::applyRecordingGain(g_vad_frame[k]).sample;
    }
    // 判定通路高通(见 kVadHpfAlpha 注释)——切充电嗡声/低频振动
    for (uint32_t k = 0; k < kVadFrameSamples; ++k) {
      const float x = (float)gained[k];
      const float y = kVadHpfAlpha * (g_vad_hpf_prev_out + x - g_vad_hpf_prev_in);
      g_vad_hpf_prev_in = x;
      g_vad_hpf_prev_out = y;
      float clamped = y;
      if (clamped > 32767.0f) clamped = 32767.0f;
      if (clamped < -32768.0f) clamped = -32768.0f;
      gained[k] = (int16_t)clamped;
    }
    const int decision = WebRtcVad_Process(g_vad_inst,
                                           micband::kSampleRate,
                                           gained,
                                           static_cast<int>(kVadFrameSamples));
    /* DVFS 快速升档钩子:VAD1 初判命中只置旗,时钟切换由主线程档位机执行
     * (避免在 mbrec 直接调 ConfigHCLK 与主线程竞态);主循环在下一次
     * listen_tier_tick 读取请求. */
    if (decision != 0) {
      g_dvfs_want_high_asap = true;
      g_vad1_quiet_run = 0;
    }
    // 判决出错(1)按人声处理:fail-open,宁多录不漏话
    /* 为了保留速记短句, 将走到这里的帧在副本打开时按有声处理.
     * 低能量预筛跳过的帧已按静音送出, 后续仍检查 16 帧中的 10 票门槛.
     * 长标记关闭副本后恢复普通判决. */
    const bool frame_voiced = (decision != 0) || g_idea.open;
    if (!vad_route_frame(frame_voiced, gained)) ok = false;
  }
  return ok;
}

// 静音期没有样本驱动 append 的小时滚动,整点封段与空小时通告改由壁钟驱动。
void emit_empty_hour_file(uint64_t slot_ms, bool observed);

void vad_hour_tick(void) {
  const uint64_t now = micband_sf32_clock_epoch_ms();
  if (!valid_epoch_ms(now)) {
    g_silence_from_ms = 0;
    return;
  }
  const uint64_t cur_slot = hour_floor_ms(now);
  const bool observing = g_vad_gate_enabled && g_recording_ready && !g_capture_paused;
  if (!observing || !g_silence_from_ms) g_silence_from_ms = cur_slot + kSf32SegmentMs;
  if (g_segment.open && (now < g_segment.start_ts || now >= g_segment.end_ts)) {
    if (pending_capture_ms(g_segment.start_ts)) return;
    close_segment();
    g_next_segment_start_ms = cur_slot;
  }
  if (cur_slot == g_last_seen_slot_ms) return;
  const uint64_t prev_slot = g_last_seen_slot_ms;
  if (prev_slot && cur_slot > prev_slot && pending_capture_ms(prev_slot)) return;
  g_last_seen_slot_ms = cur_slot;
  // After boot or a clock jump we only observed part of this slot.
  if (!prev_slot || cur_slot != prev_slot + kSf32SegmentMs) {
    g_silence_from_ms = cur_slot + kSf32SegmentMs;
    return;
  }
  if (!observing) return;
  const bool observed = prev_slot >= g_silence_from_ms && prev_slot != g_recorded_slot_ms;
  if (g_segment.start_ts == cur_slot && hour_recorded_samples(g_segment))
    g_silence_from_ms = cur_slot + kSf32SegmentMs;
  // A real part can outlive the base name after low-space reclamation.
  if (g_segment.start_ts == prev_slot && hour_recorded_samples(g_segment)) {
    g_recorded_slot_ms = prev_slot;
    return;
  }
  // Losing the first approved samples is not evidence of a silent hour.
  if (g_lost_tail_hour_ms == prev_slot ||
      (g_recording_gap.slot == prev_slot && g_pcm_write_gap_samples != g_reported_write_gap)) return;

  const LocalDateTime st = local_time_from_epoch_ms(prev_slot);
  char path[kMaxPath];
  fmt(path, sizeof(path), "%s/%u.%u.%02u.opus", kStorageRoot, st.month, st.day, st.hour);
  if (micband_sf32_storage_path_status(path) != 0) return;
  // A pruned file can still have a durable ACK under this name.
  if (micband_sf32_storage_acked_name_status(kStorageRoot, path + strlen(kStorageRoot) + 1) != 0) return;
  emit_empty_hour_file(prev_slot, observed);
}

// 空小时通告 = header-only 空 opus 走既有可靠传输链(file_start 的
// duration_ms=0 即语义),App 据此把该小时记"静音门控",区别于"设备没在录"。
// 借用 g_segment 做一次性 mini 生命周期(栈上 SegmentState ~11KB 太肥);
// 之后 open_segment 对所有字段完全重置,无残留风险。
void emit_empty_hour_file(uint64_t slot_ms, bool observed) {
  if (g_segment.open) return;
  const int space = micband_sf32_storage_space_status(kStorageRoot, kSf32MinFreeBytes);
  if (!observed || space <= 0) {
    // Keep the hourly scan opportunity without writing a silent file or retrying a failed read.
    if (space >= 0 && !g_transfer_requested && !g_transfer_state.active && !g_last_transfer_name[0] &&
        !g_transfer_progress.full() && !g_transfer_abort_requested && !g_shutdown_requested &&
        transfer_link_ready()) request_transfer();
    return;
  }

  cleanup_opus_stream(g_segment);
  g_segment.sequence += 1;
  g_segment.open = false;
  g_segment.eos_written = false;
  g_segment.progress_in_work = false;
  g_segment.data_bytes = 0;
  g_segment.packets = 0;
  g_segment.crc = 0;
  g_segment.source_samples = 0;
  g_segment.hour_base_samples = 0;
  g_segment.dropped_samples_base = 0;
  g_segment.rec_gap_samples_base = 0;
  g_segment.quality_samples = 0;
  g_segment.limiter_samples = 0;
  g_segment.peak_abs = 0;
  g_segment.restored_p95_abs = 0;
  memset(g_segment.quality_histogram, 0, sizeof(g_segment.quality_histogram));
  g_segment.first_sample_ts = 0;
  g_segment.pre_skip_48k = 0;
  g_segment.ogg_serial = 0;
  g_segment.ogg_page_sequence = 0;
  g_segment.ogg_pending_body_bytes = 0;
  g_segment.ogg_pending_segments = 0;
  g_segment.ogg_pending_granulepos = -1;
  g_segment.start_ts = slot_ms;
  g_segment.end_ts = slot_ms + kSf32SegmentMs;
  fmt(g_segment.start_ts_source, sizeof(g_segment.start_ts_source), "app_epoch_ms");
  make_segment_paths(g_segment);
  reset_frame(g_segment);
  g_span_count = 0;
  g_span_open = false;

  if (recording_name_busy(g_segment.name) ||
      micband_sf32_storage_acked_name_status(kStorageRoot, g_segment.name) != 0 ||
      !micband_sf32_storage_open_recording(g_segment.audio_path, 0, &g_segment.file)) return;
  if (!init_opus_stream(g_segment)) {
    if (micband_sf32_storage_close(&g_segment.file)) discard_recording_copy(g_segment);
    cleanup_opus_stream(g_segment);
    return;
  }
  bool ok = flush_ogg_audio_page(g_segment, true);
  ok = seal_recording(g_segment, ok);
  cleanup_opus_stream(g_segment);
  if (!ok) {
    // A failed publication may still have reached storage. Never remove by name here.
    rt_kprintf("[micband] empty hour emit failed %s\n", g_segment.name);
    return;
  }
  if (slot_ms > g_last_closed_hour_ms) g_last_closed_hour_ms = slot_ms;
  rt_kprintf("[micband] empty hour emitted %s (gated silent slot)\n", g_segment.name);
  request_transfer();
}

bool pcm_ring_push_sample(int16_t sample) {
  bool pushed = false;
  rt_enter_critical();
  const uint64_t sample_index = g_pcm_total_input_samples++;
  if (g_pcm_ring_count < kPcmRingSamples) {
    if (g_pcm_ring_count == 0) {
      g_pcm_ring_first_sample_index = sample_index;
    }
    g_pcm_ring[g_pcm_ring_write] = sample;
    g_pcm_ring_write = (g_pcm_ring_write + 1) % kPcmRingSamples;
    g_pcm_ring_count += 1;
    pushed = true;
  } else {
    g_pcm_ring_dropped += 1;
  }
  rt_exit_critical();
  return pushed;
}

void pcm_ring_update_time_anchor(uint64_t epoch_ms, uint32_t tick_ms) {
  if (epoch_ms == 0) return;
  rt_enter_critical();
  // Save the previous block once per discontinuity, including the discarded resume blocks.
  const bool step = epoch_ms != g_pcm_time_anchor_epoch_ms + (tick_ms - g_pcm_anchor_tick_ms);
  if (g_pcm_time_anchor_sample && (g_resume_anchor_pending || step)) {
    if (step) g_clock_step_sample = g_pcm_time_anchor_sample;
    g_prior_head = (g_prior_head + kCaptureAnchorCount - 1) % kCaptureAnchorCount;
    g_prior_anchors[g_prior_head] = {g_pcm_time_anchor_sample, g_pcm_time_anchor_epoch_ms};
  }
  g_resume_anchor_pending = false;
  g_pcm_anchor_tick_ms = tick_ms;
  g_pcm_time_anchor_sample = g_pcm_total_input_samples;
  g_pcm_time_anchor_epoch_ms = epoch_ms;
  rt_exit_critical();
}

uint32_t pcm_ring_pop(int16_t *out, uint32_t max_samples, uint64_t *first_sample_index) {
  if (!out || max_samples == 0) return 0;

  rt_enter_critical();
  const uint32_t n = g_pcm_ring_count < max_samples ? g_pcm_ring_count : max_samples;
  if (first_sample_index) *first_sample_index = g_pcm_ring_first_sample_index;
  for (uint32_t i = 0; i < n; ++i) {
    out[i] = g_pcm_ring[g_pcm_ring_read];
    g_pcm_ring_read = (g_pcm_ring_read + 1) % kPcmRingSamples;
  }
  g_pcm_ring_count -= n;
  g_pcm_ring_first_sample_index += n;
  if (g_pcm_ring_count == 0) {
    g_pcm_ring_first_sample_index = g_pcm_total_input_samples;
  }
  rt_exit_critical();
  return n;
}

// 存储写失败退避:TF 卡写通道异常时,每个 drain 周期重试会产生大量错误日志;
// 失败后指数退避(1s→2s→4s→8s→16s 封顶),退避期样本记写盘缺口且不访问存储;
// 成功一次即复位。
uint32_t g_storage_backoff_until_ms = 0;
uint32_t g_storage_backoff_level = 0;
void note_write_failure() {
  if (storage_backoff_active()) return;
  if (g_storage_backoff_level < 5) ++g_storage_backoff_level;
  const uint32_t delay = 1000U << (g_storage_backoff_level - 1);
  g_storage_backoff_until_ms = micband_sf32_millis() + delay;
  rt_kprintf("[micband] storage write failing; backoff %lums\n", (unsigned long)delay);
}


bool storage_backoff_active() {
  return g_storage_backoff_level &&
      static_cast<int32_t>(g_storage_backoff_until_ms - micband_sf32_millis()) > 0;
}

bool drain_pcm_ring(uint32_t max_samples) {
  int16_t samples[kOpusFrameSamples];
  uint32_t drained = 0;
  bool ok = true;

  const bool backoff_active = storage_backoff_active();

  while (drained < max_samples && ok && capture_allowed()) {
    // 按键即时性:灵感开关请求排在 worker 主循环,而 RNNoise 确认/复核窗
    // 可能拖慢 drain。逐次让路:有按键请求立即返回主循环处理,延迟压到 ≤1 帧(~16ms);
    // 剩余样本留在环里(4s 容量),下轮接着排。
    if (g_idea_toggle_requested) break;
    uint32_t want = max_samples - drained;
    if (want > kOpusFrameSamples) want = kOpusFrameSamples;
    uint64_t first_sample_index = 0;
    const uint32_t n = pcm_ring_pop(samples, want, &first_sample_index);
    if (n == 0) break;
    if (backoff_active) {
      // 退避期:只泄环防溢出,零存储访问、零日志。门控静音期的样本
      // 本就会被 VAD 丢弃,记入 vad_dropped 而非写盘缺口,防 rec_gap 虚高
      // (App 端"录音损耗"文案据 rec_gap 报警)。
      const bool would_record =
          g_vad_voiced || !g_vad_gate_enabled || !g_vad_inst;  // 按门态和 VAD 可用性判断写入缺口.
      if (would_record) {
        rt_enter_critical();
        g_pcm_write_gap_samples += n;
        rt_exit_critical();
        note_lost_tail(first_sample_index + n - 1);
      } else {
        g_vad_dropped_samples += n;
      }
      drained += n;
      continue;
    }
    ok = vad_gate_feed(samples, n, first_sample_index);
    // 仅当批次真走了 append 路径(门开/bypass)才算"写恢复"——
    // 纯 pre-roll(静音)批不碰存储,不能作为清退避的证据。
    if (ok && g_storage_backoff_level && g_segment.open && g_saved_source_samples) {
      g_storage_backoff_level = 0;  // 写恢复,退避复位
      g_storage_backoff_until_ms = 0;
      rt_kprintf("[micband] storage write recovered; backoff cleared\n");
    }

    drained += n;
  }

  return ok && drained > 0;
}

void log_recorder_stats(void) {
  const uint32_t now_ms = micband_sf32_millis();
  if (g_recorder_stats_last_ms != 0 &&
      now_ms - g_recorder_stats_last_ms < kRecorderStatsIntervalMs) {
    return;
  }
  g_recorder_stats_last_ms = now_ms;

  uint32_t ring_count = 0;
  uint32_t dropped = 0;
  uint32_t write_gap = 0;
  rt_enter_critical();
  ring_count = g_pcm_ring_count;
  dropped = g_pcm_ring_dropped;
  write_gap = g_pcm_write_gap_samples;
  rt_exit_critical();

  const uint32_t audio_ms = g_segment.open
      ? duration_ms_for_samples(hour_recorded_samples(g_segment))
      : 0;
  rt_kprintf("[micband] rec stats file=%s audio_ms=%lu ring=%lu dropped=%lu gap=%lu "
             "vad=%s spans=%lu preroll=%lu vad_dropped_ms=%lu vad2=%s veto=%lu/%lu "
             "q=%lu buf=%lu\n",
             g_segment.open ? g_segment.name : "-",
             (unsigned long)audio_ms,
             (unsigned long)ring_count,
             (unsigned long)dropped,
             (unsigned long)write_gap,
             !g_vad_gate_enabled || !g_vad_inst ? "off"
                 : (g_idea.open ? "idea" : (g_vad_voiced ? "voiced" : "silent")),
             (unsigned long)(g_span_count + (g_span_open ? 1 : 0)),
             (unsigned long)g_vad_preroll_count,
             (unsigned long)duration_ms_for_samples(g_vad_dropped_samples),
             !g_vad2_ready ? "off"
                 : (g_vad2_phase == VAD2_CONFIRM ? "confirm"
                    : (g_vad2_phase == VAD2_REATTEST ? "reattest" : "idle")),
             (unsigned long)g_vad2_confirm_vetoes,
             (unsigned long)g_vad2_reattest_vetoes,
             (unsigned long)(g_vad2_q_write - g_vad2_q_read),
             (unsigned long)g_vad2_confirm_count);
}

static bool queue_current_recording(bool &has_audio, bool *deferred) {
  has_audio = false;
  const uint64_t now = micband_sf32_clock_epoch_ms();
  if (!g_recording_ready || g_capture_paused || g_storage_operation_in_progress ||
      !valid_epoch_ms(now) || !vad2_confirm_flush_append()) return false;
  // After a restart, the lazy recorder can have today's unfinished part on
  // disk without an open handle. Seal it even if no new speech has opened it.
  if (!g_segment.open) {
    char name[64], path[kMaxPath];
    unsigned stat_errors = 0;
    if (!select_open_recording_part(hour_floor_ms(now), name, sizeof(name), false, stat_errors)) return false;
    fmt(path, sizeof(path), "%s/%s", kStorageRoot, name);
    const int present = micband_sf32_storage_path_status(path);
    if (present != 0 && !open_segment(now, &has_audio, deferred)) return false;
  }
  if (g_segment.open && hour_recorded_samples(g_segment) > 0) {
    const uint64_t slot = g_segment.start_ts;
    const bool sealed = close_segment(true, deferred);
    g_next_segment_start_ms = slot;
    if (!sealed) return false;
    has_audio = true;
  }
  if (has_audio) fmt(g_sync_priority_recording, sizeof(g_sync_priority_recording), "%s", g_segment.name);
  // Even with no newly recorded speech, older completed files can be pending.
  request_transfer();
  return true;
}

static void apply_sync_now() {
  rt_enter_critical();
  // The pump retires the previous batch at the end of this worker iteration.
  // Leave a new phone's request queued until that teardown has completed.
  if (g_transfer_abort_requested || (g_pending_sync_now.generation && pending_ack_busy())) {
    rt_exit_critical();
    return;
  }
  const PendingSyncNow request = g_pending_sync_now;
  g_pending_sync_now = {};
  rt_exit_critical();
  if (request.generation == 0) return;

  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  if (ble.conn_generation != request.generation || !auth_transfer_allowed()) return;

  TransferProgress &progress = g_transfer_progress;
  // A duplicate must not reopen the latest request, even after its last ACK.
  if (g_sync_now_batch.request.generation == request.generation ||
      (progress.last_request_id[0] && strcmp(progress.last_request_id, request.request_id) == 0)) {
    char reply[micband_reply::kBufferSize];
    if (micband_reply::format_request_result(reply, sizeof(reply), "sync_now_result",
            request.request_id, "busy")) {
      (void)send_or_queue_control_reply(reply, request.generation, true);
    }
    return;
  }
  g_sync_now_batch = {};
  bool has_audio = false;
  bool deferred = false;
  const bool backoff = storage_backoff_active();
  bool ok = !backoff && queue_current_recording(has_audio, &deferred);
  // Do not drain or mark pending samples during write backoff. The existing
  // read queue may still have a published recording for this request.
  const bool older_only = backoff && g_recording_ready && !g_capture_paused &&
      !g_storage_operation_in_progress && !g_pair_reset_in_progress &&
      valid_epoch_ms(micband_sf32_clock_epoch_ms());
  if (older_only || deferred || (ok && !request.batch && !has_audio)) {
    MicbandSf32FileInfo info;
    const auto scan = micband_sf32_storage_scan_pending_audio(
        kStorageRoot, g_segment.open ? g_segment.name : "", g_idea.open ? g_idea.name : nullptr,
        older_only ? transfer_skip_matches : nullptr, nullptr, &info);
    ok = scan == MICBAND_SF32_AUDIO_FOUND || (ok && scan == MICBAND_SF32_AUDIO_EMPTY);
    if (ok && (older_only || deferred)) {
      request_transfer();
      ok = request.batch;  // Legacy cannot report a partial result later.
    }
  }
  char reply[micband_reply::kBufferSize];
  if (ok) {
    progress.count = 0;
    progress.legacy_used = true;
    if (request.batch) {
      g_sync_now_batch.request = request;
      g_sync_now_batch.checkpoint_blocked = older_only;
    }
  }
  // Remember the write error that started backoff too. A rejected request
  // must not displace a stalled batch's retry guard.
  const bool write_error = older_only || (!backoff && !ok && storage_backoff_active());
  if (ok || (write_error && !progress.count)) {
    memcpy(progress.last_request_id, request.request_id, sizeof(request.request_id));
  }
  const bool formatted = ok && !request.batch
      ? micband_reply::format_sync_now_result(reply, sizeof(reply), request.request_id,
            has_audio ? g_segment.name : "", has_audio ? g_segment.data_bytes : 0u,
            has_audio ? g_segment.crc : 0u)
      : micband_reply::format_request_result(reply, sizeof(reply), "sync_now_result",
            request.request_id, ok ? "draining" : "failed");
  if (formatted) {
    (void)send_or_queue_control_reply(reply, request.generation, true);
  }
  rt_kprintf("[micband] sync_now %s\n", !ok ? "failed" : has_audio ? "queued" : "no current audio");
}

static void idea_process_toggle_request(void) {
  if (!idea_take_toggle_request()) return;
  rt_kprintf("[micband] idea toggle consumed\n");
  if (g_recording_mark_open) {
    idea_extend_mark();
    /* 按停收尾:先排干到 <125ms 水位(封顶 2s)再封文件,避免丢掉末尾 1-2 秒;
     * JDI 真状态圆环在按停判定后先熄圈再收尾,方屏仍以蜂鸣器即时确认按停。 */
#ifdef MICBAND_HW_V2
    micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_IDEA_OFF,
                                    "idea-recording-stop");
#else
    idea_publish_display(false);
#endif
    const uint32_t drain_start = micband_sf32_millis();
    uint32_t backlog = 0;
    do {
      if (!drain_pcm_ring(kRecorderDrainSamples)) break;
      rt_enter_critical();
      backlog = g_pcm_ring_count;
      rt_exit_critical();
    } while (backlog > micband::kSampleRate / 8u &&
             micband_sf32_millis() - drain_start < 2000u);
    /* (11KB 案确认:2.5s 预滚+仅 1.2s 实时,整句卡在确认 FIFO):
     * 排环只清了上游;FIFO 靠新帧带动流出(分片补录),按停后无新帧
     * =死水。用关机封段同款的同步清空把短句主体全部落盘。 */
    if (g_idea.open) vad2_confirm_flush_append();
    idea_close("manual");
  } else {
    idea_open();
  }
  idea_finish_toggle_request();
}

bool pending_ack_busy(void) {
  const rt_base_t level = rt_hw_interrupt_disable();
  const bool busy = g_pending_ack.pending || g_pending_ack.in_progress;
  rt_hw_interrupt_enable(level);
  return busy;
}

bool publish_pending_ack(const PendingAckPersist &prepared) {
  if (!prepared.name[0]) return false;
  const rt_base_t level = rt_hw_interrupt_disable();
  if (g_ack_persist_blocked || g_pending_ack.pending ||
      g_pending_ack.in_progress) {
    rt_hw_interrupt_enable(level);
    return false;
  }
  /* Publish the readiness bit last. The callback may be preempted between any
   * source-field copies, but the worker cannot claim a partially initialized
   * tuple because both publication and claim use this critical section. */
  g_pending_ack.in_progress = false;
  snprintf(g_pending_ack.name, sizeof(g_pending_ack.name), "%s", prepared.name);
  g_pending_ack.size = prepared.size;
  g_pending_ack.crc32 = prepared.crc32;
  g_pending_ack.attempts = prepared.attempts;
  g_pending_ack.retry_at_ms = prepared.retry_at_ms;
  g_pending_ack.pending = true;
  rt_hw_interrupt_enable(level);
  return true;
}

void ack_persist_worker_tick(void) {
  PendingAckPersist operation = {};
  const uint32_t now = micband_sf32_millis();
  const rt_base_t claim_level = rt_hw_interrupt_disable();
  if (!g_pending_ack.pending || g_pending_ack.in_progress ||
      (g_pending_ack.retry_at_ms != 0 &&
       static_cast<int32_t>(now - g_pending_ack.retry_at_ms) < 0)) {
    rt_hw_interrupt_enable(claim_level);
    return;
  }
  memcpy(&operation, &g_pending_ack, sizeof(operation));
  operation.pending = false;
  operation.in_progress = true;
  operation.attempts += 1u;
  g_pending_ack.pending = false;
  g_pending_ack.in_progress = true;
  rt_hw_interrupt_enable(claim_level);

  const bool stored = micband_sf32_storage_mark_acked(operation.name);
  rt_kprintf("[micband] ACK ledger %s %s attempt=%u/3\n",
             operation.name, stored ? "stored" : "failed",
             (unsigned)operation.attempts);
  if (stored) {
    if (g_sync_now_batch.request.generation != 0) {
      ++g_sync_now_batch.acknowledged_files;
    }
    const rt_base_t finish_level = rt_hw_interrupt_disable();
    memset(&g_pending_ack, 0, sizeof(g_pending_ack));
    g_last_transfer_name[0] = 0;
    rt_hw_interrupt_enable(finish_level);
    g_last_transfer_done_wait_ms = 0;
    g_last_transfer_size = 0;
    g_last_transfer_crc32 = 0;
    request_transfer();
    return;
  }
  if (micband_policy::ack_persist_should_retry(operation.attempts)) {
    operation.retry_at_ms = now + 100u;
    const rt_base_t retry_level = rt_hw_interrupt_disable();
    g_pending_ack.in_progress = false;
    snprintf(g_pending_ack.name, sizeof(g_pending_ack.name), "%s", operation.name);
    g_pending_ack.size = operation.size;
    g_pending_ack.crc32 = operation.crc32;
    g_pending_ack.attempts = operation.attempts;
    g_pending_ack.retry_at_ms = operation.retry_at_ms;
    g_pending_ack.pending = true;
    rt_hw_interrupt_enable(retry_level);
    return;
  }

  finish_sync_now_batch("failed");
  const bool skipped = transfer_skip_add(operation.name, operation.size,
                                          operation.crc32, true);
  char json[micband_reply::kBufferSize];
  const bool reply_ok = micband_reply::format_ack_persist_failed(
      json, sizeof(json), operation.name, operation.size,
      operation.crc32, skipped);
  if (!reply_ok) {
    rt_kprintf("[micband] ACK failure reply exceeded ATT payload; file=%.32s\n",
               operation.name);
  } else {
    MicbandSf32BleStatus ble;
    micband_sf32_ble_get_status(&ble);
    if (!queue_protocol_event_scoped(json, ble.conn_generation, true)) {
      rt_kprintf("[micband] protocol event queue full; ACK failure retained in RAM skip=%d\n",
                 skipped ? 1 : 0);
    }
  }
  if (!skipped) {
    /* All 32 precise RAM skip slots are already occupied. Keep this exact
     * tuple and last-transfer identity visible, stop the queue, and wait for
     * App-side persistent quarantine/reconnect instead of selecting it again. */
    const rt_base_t blocked_level = rt_hw_interrupt_disable();
    g_pending_ack = operation;
    g_pending_ack.pending = false;
    g_pending_ack.in_progress = false;
    g_ack_persist_blocked = true;
    rt_hw_interrupt_enable(blocked_level);
    g_transfer_requested = false;
    rt_kprintf("[micband] ACK skip capacity exhausted; transfer queue stopped file=%s\n",
               operation.name);
    return;
  }
  const rt_base_t finish_level = rt_hw_interrupt_disable();
  memset(&g_pending_ack, 0, sizeof(g_pending_ack));
  g_last_transfer_name[0] = 0;
  rt_hw_interrupt_enable(finish_level);
  g_last_transfer_done_wait_ms = 0;
  g_last_transfer_size = 0;
  g_last_transfer_crc32 = 0;
  request_transfer();
}

void deliver_worker_json(const char *json, uint32_t expected_generation) {
  if (!json || !json[0]) return;
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation != expected_generation ||
      !auth_transfer_allowed()) {
    rt_kprintf("[micband] worker result dropped at connection boundary gen=%lu current=%lu\n",
               (unsigned long)expected_generation,
               (unsigned long)ble.conn_generation);
    return;
  }
  if (try_notify_json_scoped(json, expected_generation) !=
          MICBAND_SF32_BLE_NOTIFY_OK &&
      !queue_protocol_event_scoped(json, expected_generation, true)) {
    rt_kprintf("[micband] protocol result deferred queue full: %.48s\n", json);
  }
}

void storage_operation_finish(void) {
  memset((void *)&g_storage_operation, 0, sizeof(g_storage_operation));
  g_storage_operation_in_progress = false;
}

bool storage_request_authorized(uint32_t generation) {
  // Sample the link and the existing transfer policy in one critical section.
  const rt_base_t level = rt_hw_interrupt_disable();
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  const bool allowed = ble.connected && ble.conn_generation == generation &&
                       auth_transfer_allowed();
  rt_hw_interrupt_enable(level);
  return allowed;
}

void storage_audio_resume_retry_tick(void) {
  if (!g_storage_resume_retry_pending || !capture_allowed()) return;
  const uint32_t now = micband_sf32_millis();
  if (g_storage_resume_retry_at_ms != 0 &&
      static_cast<int32_t>(now - g_storage_resume_retry_at_ms) < 0) {
    return;
  }
  if (micband_sf32_audio_resume()) {
    g_storage_resume_retry_pending = false;
    g_storage_resume_retry_at_ms = 0;
    g_capture_paused = false;
    update_display_recording_status(true);
    rt_kprintf("[micband] storage clear: audio capture resumed after retry\n");
    return;
  }
  g_storage_resume_retry_at_ms = now + 1000u;
  rt_kprintf("[micband] storage clear: audio resume retry deferred\n");
}

micband_policy::StorageSnapshot storage_snapshot_from_info(
    const MicbandSf32StorageInfo &info, uint32_t segment_sequence) {
  micband_policy::StorageSnapshot snapshot = {};
  snapshot.counts.files = info.files;
  snapshot.counts.unsynced = info.unsynced;
  snapshot.counts.bytes = info.bytes;
  snapshot.identity_xor = info.identity_xor;
  snapshot.identity_sum = info.identity_sum;
  snapshot.growing_present = info.growing_present;
  snapshot.growing_sequence = segment_sequence;
  snapshot.growing_bytes = info.growing_bytes;
  snprintf(snapshot.growing_name, sizeof(snapshot.growing_name), "%s",
           info.growing_name);
  return snapshot;
}

bool storage_resume_after_clear_preflight(void) {
  g_silence_from_ms = 0;  // Capture may have stopped and resumed between two hour checks.
  schedule_current_hour_from_clock();
  const bool resumed = capture_allowed() && micband_sf32_audio_resume();
  if (resumed) {
    g_capture_paused = false;
    g_storage_resume_retry_pending = false;
    g_storage_resume_retry_at_ms = 0;
  } else {
    g_storage_resume_retry_pending = true;
    g_storage_resume_retry_at_ms = micband_sf32_millis() + 1000u;
  }
  update_display_recording_status(true);
  return resumed;
}

void storage_operation_worker_tick(void) {
  if (g_storage_operation.type == STORAGE_OP_NONE ||
      g_storage_operation_in_progress) return;
  PendingStorageOperation operation;
  const rt_base_t level = rt_hw_interrupt_disable();
  memcpy(&operation, (const void *)&g_storage_operation, sizeof(operation));
  g_storage_operation_in_progress = true;
  rt_hw_interrupt_enable(level);

  if (!storage_request_authorized(operation.conn_generation)) {
    storage_operation_finish();
    return;
  }

  MicbandSf32StorageInfo info = {};
  if (operation.type == STORAGE_OP_INFO) {
    g_last_storage_info_valid = false;
    g_last_storage_info_request_id[0] = 0;
  }
  if (operation.type == STORAGE_OP_INFO &&
      !micband_sf32_storage_get_info(
          kStorageRoot, g_segment.open ? g_segment.name : "", &info)) {
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_request_result(
            json, sizeof(json),
            operation.type == STORAGE_OP_INFO ? "storage_info_result"
                                              : "storage_clear_result",
            operation.request_id, "io_error")) {
      deliver_worker_json(json, operation.conn_generation);
    }
    storage_operation_finish();
    return;
  }

  if (operation.type == STORAGE_OP_INFO) {
    g_last_storage_info = info;
    g_last_storage_info_generation = operation.conn_generation;
    g_last_storage_segment_sequence = g_segment.sequence;
    snprintf(g_last_storage_info_request_id,
             sizeof(g_last_storage_info_request_id), "%s",
             operation.request_id);
    g_last_storage_info_valid = true;
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_storage_info(
            json, sizeof(json), operation.request_id, info.files,
            info.unsynced, info.bytes)) {
      deliver_worker_json(json, operation.conn_generation);
    }
    storage_operation_finish();
    return;
  }

  MicbandSf32StorageInfo snapshot_info = {};
  uint32_t snapshot_generation = 0;
  bool snapshot_valid = false;
  char snapshot_request_id[37] = {0};
  const rt_base_t snapshot_level = rt_hw_interrupt_disable();
  snapshot_info = g_last_storage_info;
  snapshot_generation = g_last_storage_info_generation;
  const uint32_t snapshot_sequence = g_last_storage_segment_sequence;
  snapshot_valid = g_last_storage_info_valid;
  snprintf(snapshot_request_id, sizeof(snapshot_request_id), "%s",
           g_last_storage_info_request_id);
  /* A preflight nonce is one-shot. Success is replayed from the final-result
   * cache; every non-success path requires a new storage_info UUID. */
  g_last_storage_info_valid = false;
  g_last_storage_info_request_id[0] = 0;
  rt_hw_interrupt_enable(snapshot_level);

  const micband_policy::StorageCounts expected = {
      operation.expected_files, operation.expected_unsynced,
      operation.expected_bytes};
  const bool snapshot_contract_valid = snapshot_valid &&
      snapshot_generation == operation.conn_generation &&
      strcmp(snapshot_request_id, operation.request_id) == 0 &&
      snapshot_info.files == expected.files &&
      snapshot_info.unsynced == expected.unsynced &&
      snapshot_info.bytes == expected.bytes;
  // CLEAR owns the directory after consuming the preview. No previous read
  // handle or validated prefix can survive a delete or a failed recheck.
  const bool recovery_closed = g_recovery.stop();
  g_recovery = {};
  if (!recovery_closed || !snapshot_contract_valid) {
    if (!recovery_closed || !micband_sf32_storage_get_info(
            kStorageRoot, g_segment.open ? g_segment.name : "", &info)) {
      char json[micband_reply::kBufferSize];
      if (micband_reply::format_request_result(
              json, sizeof(json), "storage_clear_result",
              operation.request_id, "io_error")) {
        deliver_worker_json(json, operation.conn_generation);
      }
    } else {
      char json[micband_reply::kBufferSize];
      if (micband_reply::format_storage_confirm_required(
              json, sizeof(json), operation.request_id, info.files,
              info.unsynced, info.bytes)) {
        deliver_worker_json(json, operation.conn_generation);
      }
    }
    storage_operation_finish();
    return;
  }
  if (micband_sf32_idea_recording_data_active()) {
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_request_result(
            json, sizeof(json), "storage_clear_result", operation.request_id,
            "busy_idea")) {
      deliver_worker_json(json, operation.conn_generation);
    }
    storage_operation_finish();
    return;
  }
  if (pending_ack_busy()) {
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_request_result(
            json, sizeof(json), "storage_clear_result", operation.request_id,
            "busy_sync")) {
      deliver_worker_json(json, operation.conn_generation);
    }
    storage_operation_finish();
    return;
  }

  g_capture_paused = true;
  if (!micband_sf32_audio_pause()) {
    g_capture_paused = false;
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_request_result(
            json, sizeof(json), "storage_clear_result", operation.request_id,
            "pause_failed")) {
      deliver_worker_json(json, operation.conn_generation);
    }
    storage_operation_finish();
    return;
  }
  while (drain_pcm_ring(kRecorderDrainSamples)) {
  }
  close_transfer_state();
  g_transfer_requested = false;
  g_transfer_retry_requested = false;
  g_transfer_abort_requested = false;
  g_transfer_abort_no_requeue = false;
  g_sync_priority_recording[0] = 0;
  vad_gate_close();
  g_vad2_confirm_count = 0;
  g_vad2_confirm_head = 0;
  g_vad2_confirm_mark = 0;
  g_vad2_backfill_active = false;
  g_vad_frame_fill = 0;
  g_vad_open_history = 0;
  const bool sealed = close_segment();
  MicbandSf32StorageInfo sealed_info = {};
  const bool rescanned = sealed && micband_sf32_storage_get_info(
      kStorageRoot,
      snapshot_info.growing_present ? snapshot_info.growing_name : "",
      &sealed_info);
  const micband_policy::StorageSnapshot snapshot =
      storage_snapshot_from_info(snapshot_info, snapshot_sequence);
  const micband_policy::StorageSnapshot current =
      storage_snapshot_from_info(sealed_info, g_segment.sequence);
  const bool confirmed = rescanned &&
      micband_policy::storage_clear_confirmed(
          snapshot_valid, snapshot_generation, operation.conn_generation,
          snapshot_request_id, operation.request_id, snapshot, expected, current);
  if (!confirmed) {
    const bool resumed = storage_resume_after_clear_preflight();
    char json[micband_reply::kBufferSize];
    if (!rescanned) {
      if (micband_reply::format_request_result(
              json, sizeof(json), "storage_clear_result",
              operation.request_id, sealed ? "io_error" : "seal_failed")) {
        deliver_worker_json(json, operation.conn_generation);
      }
    } else if (micband_reply::format_storage_confirm_required(
                   json, sizeof(json), operation.request_id,
                   sealed_info.files, sealed_info.unsynced,
                   sealed_info.bytes)) {
      deliver_worker_json(json, operation.conn_generation);
    }
    if (!resumed) {
      rt_kprintf("[micband] storage preflight resume deferred\n");
    }
    storage_operation_finish();
    return;
  }

  MicbandSf32StorageClearResult clear_result = {};
  const bool cleared =
      micband_sf32_storage_clear_recordings(
          kStorageRoot, operation.conn_generation, storage_request_authorized,
          &clear_result) &&
      clear_result.deleted == sealed_info.files &&
      clear_result.bytes_deleted == sealed_info.bytes;
  if (clear_result.authorization_lost) {
    storage_resume_after_clear_preflight();
    storage_operation_finish();
    return;
  }
  if (micband_storage_clear_may_reset_quarantine(cleared,
                                                  clear_result.failed)) {
    /* Only a complete delete makes every precise quarantine identity obsolete.
     * A partial failure must retain both App-provided and local ACK-persist
     * skips, plus the exact blocked ACK tuple, or the worker can immediately
     * select and resend the surviving failed file. */
    const rt_base_t clear_level = rt_hw_interrupt_disable();
    memset(g_transfer_skips, 0, sizeof(g_transfer_skips));
    g_retention.count = g_retention.replay_generation = 0;
    g_retention.changed = true;
    memset(&g_pending_ack, 0, sizeof(g_pending_ack));
    g_ack_persist_blocked = false;
    rt_hw_interrupt_enable(clear_level);
    g_last_transfer_name[0] = 0;
    g_last_transfer_done_wait_ms = 0;
    g_last_transfer_size = 0;
    g_last_transfer_crc32 = 0;
  }
  const bool resumed = storage_resume_after_clear_preflight();

  const char *status = cleared && resumed
      ? "ok" : (clear_result.deleted > 0u ? "partial" : "failed");
  char json[micband_reply::kBufferSize];
  const bool reply_ok = micband_reply::format_storage_clear_final(
      json, sizeof(json), operation.request_id, status, clear_result.deleted,
      clear_result.failed, resumed);
  const rt_base_t cache_level = rt_hw_interrupt_disable();
  snprintf(g_last_storage_clear_request_id,
           sizeof(g_last_storage_clear_request_id), "%s", operation.request_id);
  if (reply_ok) {
    snprintf(g_last_storage_clear_result, sizeof(g_last_storage_clear_result),
             "%s", json);
  } else {
    g_last_storage_clear_result[0] = 0;
  }
  g_last_storage_clear_generation = operation.conn_generation;
  rt_hw_interrupt_enable(cache_level);
  if (!reply_ok) {
    rt_kprintf("[micband] storage clear reply exceeded ATT payload request=%.36s\n",
               operation.request_id);
  }
  g_last_storage_info_valid = false;
  if (reply_ok) deliver_worker_json(json, operation.conn_generation);
  storage_operation_finish();
}

void night_operation_finish(void) {
  const rt_base_t level = rt_hw_interrupt_disable();
  memset((void *)&g_night_operation, 0, sizeof(g_night_operation));
  rt_hw_interrupt_enable(level);
}

void night_operation_worker_tick(void) {
  PendingNightOperation operation = {};
  const rt_base_t level = rt_hw_interrupt_disable();
  if (!g_night_operation.pending || g_night_operation.in_progress) {
    rt_hw_interrupt_enable(level);
    return;
  }
  memcpy(&operation, (const void *)&g_night_operation, sizeof(operation));
  operation.pending = false;
  operation.in_progress = true;
  g_night_operation.pending = false;
  g_night_operation.in_progress = true;
  rt_hw_interrupt_enable(level);

  const bool stored = persist_night_config_values(
      operation.enabled, operation.start_minute, operation.end_minute);
  bool result_enabled;
  uint16_t result_start;
  uint16_t result_end;
  const rt_base_t publish_level = rt_hw_interrupt_disable();
  if (stored) {
    g_night_shutdown_enabled = operation.enabled;
    g_night_start_minute = operation.start_minute;
    g_night_end_minute = operation.end_minute;
    g_night_config_ready = true;
  }
  result_enabled = g_night_shutdown_enabled;
  result_start = g_night_start_minute;
  result_end = g_night_end_minute;
  rt_hw_interrupt_enable(publish_level);
  rt_kprintf("[micband] night schedule %s enabled=%d window=%u-%u\n",
             stored ? "stored" : "store failed", result_enabled ? 1 : 0,
             (unsigned)result_start, (unsigned)result_end);

  if (operation.reply_requested) {
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_night_result(
            json, sizeof(json), operation.request_id,
            stored ? "ok" : "store_error", result_enabled,
            result_start, result_end)) {
      deliver_worker_json(json, operation.conn_generation);
    }
  }
  night_operation_finish();
}

#ifdef MICBAND_HW_V2
void buzzer_operation_worker_tick(void) {
  PendingBuzzerOperation operation = {};
  const rt_base_t lock = rt_hw_interrupt_disable();
  if (!g_buzzer_operation.pending || g_buzzer_operation.in_progress) {
    rt_hw_interrupt_enable(lock);
    return;
  }
  memcpy(&operation, (const void *)&g_buzzer_operation, sizeof(operation));
  g_buzzer_operation.pending = false;
  g_buzzer_operation.in_progress = true;
  rt_hw_interrupt_enable(lock);
  const bool available = micband_sf32_buzzer_init();
  const bool stored = available && persist_buzzer_config(operation.level);
  bool applied = false;
  if (stored) {
    applied = micband_sf32_buzzer_set_level(operation.level);
    g_buzzer_config_ready = applied;
  }
  char json[micband_reply::kBufferSize];
  const int count = snprintf(json, sizeof(json),
      "{\"type\":\"buzzer_config_result\",\"request_id\":\"%s\",\"status\":\"%s\",\"level\":%d}",
      operation.request_id, !available ? "unavailable" : !stored ? "store_error" : applied ? "ok" : "apply_error",
      g_buzzer_config_ready ? (int)micband_sf32_buzzer_level() : -1);
  if (micband_status::formatted(count, sizeof(json)))
    deliver_worker_json(json, operation.conn_generation);
  const rt_base_t finish_lock = rt_hw_interrupt_disable();
  memset((void *)&g_buzzer_operation, 0, sizeof(g_buzzer_operation));
  rt_hw_interrupt_enable(finish_lock);
}
#endif

/* Called only by the recorder owner. OTA transfer itself never pauses capture;
 * END asks for a short, bounded seal after the display has become idle. */
bool ota_install_worker_tick(void) {
  if (g_ota_seal_state == OTA_SEAL_IDLE) return false;
  if (g_ota_seal_cancelled || (!g_ota_install_committed && !micband_ota_session_active())) {
    if (g_ota_capture_paused) {
      g_sniff_paused = false;
      storage_resume_after_clear_preflight(); // same safe resume/retry, no deletion
      g_ota_capture_paused = false;
    }
    g_ota_seal_state = OTA_SEAL_IDLE;
    micband_sf32_display_resume_after_ota();
    return false;
  }
  if (g_ota_seal_state == OTA_SEAL_REQUESTED) {
    bool ok = !g_storage_operation_in_progress && !g_storage_resume_retry_pending;
    if (ok && g_recording_ready) {
      g_capture_paused = true;
      g_ota_capture_paused = true;
      ok = micband_sf32_audio_pause();
      idea_cancel_pending_for_shutdown();
      const uint64_t gaps_before = g_pcm_write_gap_samples;
      const uint32_t started = micband_sf32_millis();
      while (ok && g_pcm_ring_count != 0 &&
             micband_sf32_millis() - started < 10000u && !g_ota_seal_cancelled) {
        ok = drain_pcm_ring(kRecorderDrainSamples);
      }
      ok = ok && g_pcm_ring_count == 0 && gaps_before == g_pcm_write_gap_samples;
      if (g_vad2_confirm_count > 0) {
        if (!vad2_confirm_flush_append()) ok = false;
        vad2_window_cancel();
      }
      if (g_recording_mark_open && !idea_close("ota")) ok = false;
      if (!close_segment()) ok = false;
      close_transfer_state();
    }
    g_ota_seal_state = ok && !g_ota_seal_cancelled ? OTA_SEAL_READY : OTA_SEAL_FAILED;
    rt_kprintf("[micband] OTA recorder seal %s\n", ok ? "ready" : "failed");
  }
  /* Keep files owned here until reboot or cancellation; low-power shutdown
   * still executes before this guard on every worker iteration. */
  return true;
}

// Only old, fully matched progress can be re-published. Never repair or
// truncate a tail. One file and one bounded read per idle recorder iteration.
void recording_recovery_tick(uint64_t slot) {
  RecordingRecovery &r = g_recovery;
  if (!valid_epoch_ms(slot)) {
    g_recovery.stop();
    return;
  }
  if (r.slot != slot) {
    g_recovery.stop();
    r.slot = slot;
    r.cursor[0] = 0;
    r.done = false;
  }
  if (r.done || recording_read_busy() || pending_ack_busy() || storage_backoff_active()) return;
  char path[kMaxPath], side[kMaxPath];
  if (!r.reading) {
    char candidate[64];
    if (micband_sf32_storage_next_recording_wip(kStorageRoot, r.cursor, candidate,
                                                sizeof(candidate)) != 1) {
      r.done = true;
      return;
    }
    fmt(r.cursor, sizeof(r.cursor), "%s", candidate);
    r.read = {};
  }
  fmt(path, sizeof(path), "%s/%s", kStorageRoot, r.cursor);
  if (recording_name_busy(r.cursor) || (g_segment.open && !strcmp(r.cursor, g_segment.name)) ||
      (g_idea.open && !strcmp(r.cursor, g_idea.name))) {
    g_recovery.stop();
    return;
  }
  if (r.reading) {
    const int status = r.read.step();
    if (status == 1) return;
    if (!r.stop() || status != 2) return;
  }
  if (micband_sf32_storage_acked_name_status(kStorageRoot, r.cursor) != 0) return;
  uint32_t size = 0;
  if (micband_sf32_storage_path_size(path, &size) != 1 || !size) return;
  char work[kMaxPath], crc_path[kMaxPath];
  fmt(work, sizeof(work), "%s/%s.wip", kStorageRoot, r.cursor);
  fmt(side, sizeof(side), "%s/%s.start", kStorageRoot, r.cursor);
  fmt(crc_path, sizeof(crc_path), "%s/%s.crc", kStorageRoot, r.cursor);
  uint32_t crc_length = 0;
  const int published = micband_sf32_storage_path_size(crc_path, &crc_length);
  uint64_t start = 0;
  RecordingProof proof = {};
  if (published < 0 || (published && crc_length != 0 && crc_length != 9)) return;
  if (!proof.load(work, side, size) ||
      !proof.identifies(r.cursor, start) || hour_floor_ms(start) > slot) return;
  if (published) {
    // Only a complete and its identical public start can authorize CRC completion.
    if (!proof.formal || !proof.slot_matches(r.cursor, start)) return;
    char actual[11];
    if (!read_storage_text(crc_path, actual, sizeof(actual), true) ||
        strlen(actual) != crc_length ||
        (crc_length && (actual[8] != '\n' || memcmp(actual, proof.text + 12, 8)))) return;
  }
  if (!r.read.bytes) {
    r.reading = micband_sf32_storage_open_read(path, &r.read.file);
    return;
  }
  if (r.read.bytes != size || !proof.matches(r.read.crc)) return;
  const bool ready = published
      ? micband_sf32_storage_finish_recording_publication(path, size, r.read.crc)
      : proof.formalize(work, side) && publish_verified_progress(path, size, r.read.crc);
  if (!ready) return;
  if (g_recording_gap.matches(start, r.cursor, size, r.read.crc, proof)) confirm_recording_gap();
  request_transfer();
}

void micband_recorder_worker(void *parameter) {
  (void)parameter;
  while (g_recorder_running) {
    if (g_recovery.reading && (g_shutdown_requested || g_storage_operation_in_progress)) {
      g_recovery.stop();
    } else if (g_recovery.reading &&
               (g_ota_seal_state != OTA_SEAL_IDLE || micband_ota_session_active())) {
      // A successful handoff, unlike a read error, may revisit this item.
      if (g_recovery.stop()) g_recovery.cursor[0] = 0;
    }
    capture_session_tick();
    if (g_shutdown_requested) {
      // 低电关机:采集已停(ring 不再增长),排空剩余样本后封段断电
      idea_cancel_pending_for_shutdown();
      while (drain_pcm_ring(kRecorderDrainSamples)) {
      }
      if (g_recording_mark_open) idea_close("shutdown");
      // 确认窗攒的疑似人声断电前落盘(宁多录不漏话;裁决不等了)
      if (g_vad2_confirm_count > 0) {
        vad2_confirm_flush_append();
        vad2_window_cancel();
      }
      const bool sealed = close_segment();
      rt_kprintf("[micband] low battery segment %s\n", sealed ? "sealed" : "incomplete");
      low_battery_finalize();  // 插着电→重启进充电门;没插电→hibernate
    }
    if (ota_install_worker_tick()) {
      rt_thread_mdelay(10);
      continue;
    }
    /* 停摆诊断:哪一轮循环超过 500ms,就打印上一轮走到的阶段号。
     * stage: 3=drain 4=burst 5=hour_tick 6=stats 7=display 8=pump 9=sem。 */
    {
      const uint32_t loop_now = micband_sf32_millis();
      if (g_rec_loop_beat_ms != 0 && loop_now - g_rec_loop_beat_ms > 500) {
        rt_kprintf("[micband] rec loop stalled %lums at stage=%lu\n",
                   (unsigned long)(loop_now - g_rec_loop_beat_ms),
                   (unsigned long)g_rec_loop_stage);
        /* 停摆窗口的 CPU 分布(记账自上轮心跳起累计,正是本窗) */
        micband_cpu_acct_dump(loop_now - g_rec_loop_beat_ms);
      }
      g_rec_loop_beat_ms = loop_now;
      micband_cpu_acct_reset();  /* 每轮清账,让下次停摆打印只含停摆窗口 */
    }
    if (!apply_pending_clock_segment_reschedule()) {
      rt_thread_mdelay(10);
      continue;
    }
    storage_audio_resume_retry_tick();
    const bool storage_pending = g_storage_operation.type != STORAGE_OP_NONE;
    if (storage_pending) storage_operation_worker_tick();
    night_operation_worker_tick();
#ifdef MICBAND_HW_V2
    buzzer_operation_worker_tick();
#endif
    if (g_recording_ready && capture_allowed()) {
      idea_process_toggle_request();
      idea_extend_mark();
    }
    g_rec_loop_stage = 3;
    bool drained = drain_pcm_ring(kRecorderDrainSamples);
    // 音频优先(防溢出丢音):BLE 传输与音频排空共用本线程,传输文件期间
    // 传输泵会挤占排空;积压超 1s 就连续排空到低水位,再让位给传输/显示重活——
    // 音频丢了不可恢复,传输可重试。按键请求随时让路(保亮条即时性);写失败即停(退避)。
    uint32_t ring_backlog = 0;
    rt_enter_critical();
    ring_backlog = g_pcm_ring_count;
    rt_exit_critical();
    g_rec_loop_stage = 4;
    while (ring_backlog > micband::kSampleRate && !g_idea_toggle_requested) {
      if (!drain_pcm_ring(kRecorderDrainSamples)) break;
      drained = true;
      rt_enter_critical();
      ring_backlog = g_pcm_ring_count;
      rt_exit_critical();
    }
    /* ACK validation is bounded but still performs SD I/O. Drain capture first
     * and defer it while a physical interaction/recovery or >1s audio backlog
     * needs this worker. Its pending tuple prevents retransmission meanwhile. */
    if (ring_backlog <= micband::kSampleRate &&
        !g_idea_toggle_requested &&
        !g_pair_reset_in_progress && !g_shutdown_requested && !micband_ota_session_active()) {
      ack_persist_worker_tick();
    }
    g_rec_loop_stage = 5;
    recording_mark_worker_tick();
    if (ring_backlog <= micband::kSampleRate / 8u) apply_sync_now();
    if (g_recording_ready && capture_allowed()) vad_hour_tick();
    g_rec_loop_stage = 6;
    log_recorder_stats();
    g_rec_loop_stage = 7;
    update_display_recording_status();
    // 环仍明显积压(被按键让路打断)时本轮不泵传输,CPU 全留给下轮排空。
    // 按键请求挂起时同样让路——先处理按键的开/关,再泵传输,
    // 与排空环节的"按键让路"同款语义。
    g_rec_loop_stage = 8;
    const bool transferred =
        (ring_backlog > micband::kSampleRate || g_idea_toggle_requested)
            ? false
            : pump_transfer_once();
    if (!g_transfer_requested && !g_transfer_state.active && !g_last_transfer_name[0]) {
      // A terminal read/send failure leaves no retry in flight. Do not charge
      // the next independent request for time spent idle.
      g_transfer_progress.current.name[0] = 0;
      finish_sync_now_batch("failed");
    }

    if (!storage_pending && g_storage_operation.type == STORAGE_OP_NONE &&
        g_last_seen_slot_ms && (!g_recovery.done || g_last_seen_slot_ms != g_recovery.slot) &&
        g_storage_ready && !transferred && !g_transfer_state.active &&
        !g_last_transfer_name[0] && !g_status_bundle.active && !g_status_bundle.request_pending &&
        !micband_ota_session_active()) {
      recording_recovery_tick(g_last_seen_slot_ms);
    }

    g_rec_loop_stage = 9;
    if (!drained && !transferred && g_pcm_sem) {
      const uint32_t wait_ms = recorder_wait_ms(micband_sf32_millis());
      rt_sem_take(g_pcm_sem, rt_tick_from_millisecond(wait_ms));
    }
  }
  g_recovery.stop();
}

extern "C" bool micband_sf32_idea_recording_active(void) {
#ifdef MICBAND_HW_V2
  /* v2 光圈提示关闭:显示层统一由本函数决定,恒返回 false,
   * 避免速记开关触发整屏刷新;反馈全部交给蜂鸣器。 */
  return false;
#else
  /* Preserve immediate intent feedback. Each accepted click contributes one
   * toggle; failures reconcile the base in idea_finish_toggle_request. */
  const rt_base_t level = rt_hw_interrupt_disable();
  const bool active = g_idea_display_on != ((g_idea_toggle_requested & 1u) != 0);
  rt_hw_interrupt_enable(level);
  return active;
#endif
}

extern "C" bool micband_sf32_idea_recording_data_active(void) {
  /* 这是“真实录音数据正在写入/即将收尾”状态，不是屏幕动画状态。
   * v2 可以不画速记光圈，但 repair 失败的整机重启兜底仍必须避让
   * 已经打开、待打开或待封口的速记，防止丢录音数据。 */
  const rt_base_t level = rt_hw_interrupt_disable();
  // A claimed open may still be inside SD I/O with g_idea.open=false. Repair's
  // reboot fallback must not treat that interval as safe to discard user data.
  const bool active = g_recording_mark_open || g_idea_toggle_requested ||
                      g_idea_toggle_in_progress;
  rt_hw_interrupt_enable(level);
  return active;
}

micband_ota::Peer ota_current_peer(void) {
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  micband_ota::Peer peer = {};
  memcpy(peer.address, ble.peer_address, sizeof(peer.address));
  peer.type = ble.peer_address_type;
  peer.valid = ble.connected;
  return peer;
}

extern "C" int micband_ota_session_active(void) {
  const rt_base_t lock = rt_hw_interrupt_disable();
  const micband_ota::Peer peer = ota_current_peer();
  const bool active = micband_ota::active(&g_ota_session, micband_sf32_millis()) &&
      (!peer.valid || micband_ota::same_peer(g_ota_session.peer, peer));
  rt_hw_interrupt_enable(lock);
  return active ? 1 : 0;
}

extern "C" int micband_ota_transport_allowed(uint8_t conn_index) {
  const rt_base_t lock = rt_hw_interrupt_disable();
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  const micband_ota::Peer peer = ota_current_peer();
  const bool allowed = ble.connected && ble.conn_index == conn_index &&
      micband_ota::active(&g_ota_session, micband_sf32_millis()) &&
      micband_ota::same_peer(g_ota_session.peer, peer);
  rt_hw_interrupt_enable(lock);
  return allowed ? 1 : 0;
}

extern "C" int micband_ota_transfer_start(uint32_t length, uint32_t packets,
                                          uint32_t crc, uint32_t completed) {
  const micband_ota::Package package = {length, packets, crc};
  const rt_base_t lock = rt_hw_interrupt_disable();
  const micband_ota::Peer peer = ota_current_peer();
  const bool allowed = micband_ota::start(&g_ota_session, peer, package, completed,
                                         micband_sf32_millis());
  rt_hw_interrupt_enable(lock);
  return allowed ? 1 : 0;
}

extern "C" int micband_ota_packet_allowed(uint32_t length, uint32_t packets, uint32_t crc) {
  const micband_ota::Package package = {length, packets, crc};
  const rt_base_t lock = rt_hw_interrupt_disable();
  const micband_ota::Peer peer = ota_current_peer();
  const bool allowed = micband_ota::allowed(&g_ota_session, peer, package, micband_sf32_millis());
  rt_hw_interrupt_enable(lock);
  return allowed ? 1 : 0;
}

extern "C" int micband_ota_transfer_progress(uint32_t length, uint32_t packets,
                                             uint32_t crc, uint32_t completed) {
  const micband_ota::Package package = {length, packets, crc};
  const rt_base_t lock = rt_hw_interrupt_disable();
  const micband_ota::Peer peer = ota_current_peer();
  const bool allowed = micband_ota::progress(&g_ota_session, peer, package, completed,
                                            micband_sf32_millis());
  rt_hw_interrupt_enable(lock);
  return allowed ? 1 : 0;
}

extern "C" void micband_ota_transfer_finish(int success) {
  const rt_base_t lock = rt_hw_interrupt_disable();
  micband_ota::finish(&g_ota_session, success != 0, micband_sf32_millis());
  rt_hw_interrupt_enable(lock);
}

extern "C" int micband_ota_install_allowed(void) {
  const rt_base_t lock = rt_hw_interrupt_disable();
  const micband_ota::Peer peer = ota_current_peer();
  const bool allowed = micband_ota::install_allowed(&g_ota_session, peer, micband_sf32_millis());
  rt_hw_interrupt_enable(lock);
  return allowed ? 1 : 0;
}

extern "C" void micband_ota_abort_install(void) {
  g_ota_install_committed = false;
  g_ota_seal_cancelled = true;
  micband_sf32_display_resume_after_ota();
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
}

extern "C" int micband_ota_prepare_install(void) {
  /* Called by the SDK's checked install task, never from the BLE callback.
   * 75s display + 15s recorder stays inside the 120s END/idle budget. */
  if (g_shutdown_requested || !g_recorder_running || !micband_ota_session_active() ||
      !micband_sf32_display_prepare_ota(75000u)) return 0;
  if (g_shutdown_requested || !micband_ota_session_active()) {
    micband_ota_abort_install();
    return 0;
  }
  g_ota_seal_cancelled = false;
  g_ota_seal_state = OTA_SEAL_REQUESTED;
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
  const uint32_t started = micband_sf32_millis();
  while (g_ota_seal_state == OTA_SEAL_REQUESTED &&
         micband_sf32_millis() - started < 15000u &&
         !g_shutdown_requested && micband_ota_session_active()) rt_thread_mdelay(10);
  if (g_ota_seal_state == OTA_SEAL_READY && !g_shutdown_requested &&
      micband_ota_session_active()) return 1;
  micband_ota_abort_install();
  return 0;
}

/* SDK calls this with interrupts masked while switching to its non-cancellable
 * install stage. The authenticated cancel handler uses the same short lock. */
extern "C" int micband_ota_commit_install(void) {
  if (g_shutdown_requested || g_ota_seal_cancelled ||
      g_ota_seal_state != OTA_SEAL_READY || g_ota_session.phase != micband_ota::installing ||
      !micband_ota_session_active()) return 0;
  g_ota_install_committed = true;
  return 1;
}

const char *find_token(const char *text, const char *token) {
  return text && token ? strstr(text, token) : 0;
}

/*
 * 整键匹配(通路诊断)。
 *
 * 直接 strstr(text, "offset") 会取第一个匹配位置;App retry ack 同时包含
 * "offset" 与 "seenOffset",若仅靠字段顺序会误把 seenOffset 当续传点,
 * 导致 storage_seek 偏移错误。这里先匹配带引号的整键 "\"<key>\"",
 * 闭合引号保证键名完整;找不到带引号形式时回退裸匹配以兼容历史帧。
 */
const char *find_json_key(const char *text, const char *token) {
  if (!text || !token) return 0;
  char quoted[48];
  fmt(quoted, sizeof(quoted), "\"%s\"", token);
  const char *hit = find_token(text, quoted);
  if (hit) return hit + 1; /* 跳过起始引号,后续 skip 循环行为与裸匹配一致 */
  return find_token(text, token);
}

bool parse_uint64_after(const char *text, const char *token, uint64_t *value) {
  const char *p = find_json_key(text, token);
  if (!p) return false;
  p += strlen(token);
  while (*p == ' ' || *p == ':' || *p == '"' || *p == '=') p += 1;

  uint64_t parsed = 0;
  bool saw_digit = false;
  while (*p >= '0' && *p <= '9') {
    saw_digit = true;
    parsed = parsed * 10 + static_cast<uint64_t>(*p - '0');
    p += 1;
  }
  if (!saw_digit) return false;
  *value = parsed;
  return true;
}

bool parse_json_bool_after(const char *text, const char *token, bool *value) {
  if (!value) return false;
  const char *p = find_json_key(text, token);
  if (!p) return false;
  p += strlen(token);
  while (*p == ' ' || *p == '\t') ++p;
  if (*p == '"') ++p;
  while (*p == ' ' || *p == '\t') ++p;
  if (*p != ':') return false;
  ++p;
  while (*p == ' ' || *p == '\t' || *p == '"') ++p;
  if (strncmp(p, "true", 4) == 0 || *p == '1') {
    *value = true;
    return true;
  }
  if (strncmp(p, "false", 5) == 0 || *p == '0') {
    *value = false;
    return true;
  }
  return false;
}

bool parse_json_string_after(const char *text, const char *token, char *out, size_t out_len) {
  if (!out || out_len == 0) return false;
  out[0] = 0;
  /* 同 整键匹配,防更长同前缀键劫持(如 start_ts / start_ts_source)。 */
  const char *p = find_json_key(text, token);
  if (!p) return false;
  p += strlen(token);
  while (*p == ' ' || *p == '\t') p += 1;
  if (*p == '"') p += 1;
  while (*p == ' ' || *p == '\t') p += 1;
  if (*p != ':') return false;
  p += 1;
  while (*p == ' ' || *p == '\t') p += 1;
  if (*p != '"') return false;
  p += 1;

  size_t n = 0;
  while (*p && *p != '"') {
    if (*p == '\\') {
      p += 1;
      if (!*p) return false;
    }
    if (n + 1 >= out_len) return false;
    out[n++] = *p++;
  }
  if (*p != '"') return false;
  out[n] = 0;
  return n > 0;
}

bool control_file_id_matches_name(const char *text, const char *name) {
  if (!name || !name[0]) return false;
  char file_id[96];
  if (!parse_json_string_after(text, "fileId", file_id, sizeof(file_id))) return false;
  return strcmp(file_id, name) == 0;
}

bool control_file_id_matches_current(const char *text) {
  return !g_transfer_abort_requested && g_transfer_state.active && !g_transfer_state.data_done &&
      control_file_id_matches_name(text, g_transfer_state.segment.name);
}

bool control_file_id_matches_last(const char *text) {
  return !g_transfer_abort_requested && g_last_transfer_name[0] &&
      control_file_id_matches_name(text, g_last_transfer_name);
}

// ============ 壁纸接收 ============

void fill_if_empty(char *out, size_t out_len, const char *fallback) {
  if (!out || out_len == 0 || out[0]) return;
  snprintf(out, out_len, "%s", fallback ? fallback : "");
  out[out_len - 1] = 0;
}

bool control_type_is(const char *text, const char *expected_type) {
  char type[24];
  if (!parse_json_string_after(text, "type", type, sizeof(type))) return false;
  return strcmp(type, expected_type) == 0;
}

uint16_t read_le16(const uint8_t *data, size_t offset) {
  return (uint16_t)((uint16_t)data[offset] | ((uint16_t)data[offset + 1] << 8));
}

uint32_t read_le32(const uint8_t *data, size_t offset) {
  return (uint32_t)data[offset] |
         ((uint32_t)data[offset + 1] << 8) |
         ((uint32_t)data[offset + 2] << 16) |
         ((uint32_t)data[offset + 3] << 24);
}

bool is_wallpaper_image_frame(const uint8_t *data, size_t len) {
  return data && len >= 5 &&
      data[0] == 'M' && data[1] == 'B' && data[2] == 'W' && data[3] == 'P';
}

#include "micband_wallpaper_store.inc"

void close_wallpaper_transfer(void) {  // 删死参数 remove_tmp(从不使用)
  CriticalSectionScope lock;
  g_wallpaper_transfer = {};
}

void notify_wallpaper_result(const char *status, const char *reason, uint32_t session_id,
                             uint32_t generation) {
  char json[160];
  snprintf(json,
           sizeof(json),
           "{\"type\":\"wallpaper_result\",\"status\":\"%s\",\"reason\":\"%s\",\"session_id\":%lu,\"persist\":true}",
           status ? status : "unknown",
           reason ? reason : "",
           (unsigned long)session_id);
  (void)send_or_queue_control_reply(json, generation, true);
}

void drop_stale_wallpaper_transfer(const uint8_t *data = nullptr, size_t len = 0) {
  if (!g_wallpaper_transfer.active) return;
  {
    CriticalSectionScope lock;
    if (wallpaper_receiving_locked()) return;
  }
  const uint32_t session = g_wallpaper_transfer.session_id;
  const uint32_t generation = g_wallpaper_transfer.conn_generation;
  close_wallpaper_transfer();
  if (data && len >= 9 && (data[4] == 2 || data[4] == 3) && read_le32(data, 5) == session) {
    MicbandSf32BleStatus ble = {};
    micband_sf32_ble_get_status(&ble);
    if (ble.connected && ble.conn_generation == generation)
      notify_wallpaper_result("error", "storage_busy", session, generation);
  }
}

void handle_wallpaper_image_start(const uint8_t *data, size_t len) {
  if (len < kWallpaperStartFrameBytes) return;
  const uint32_t session_id = read_le32(data, 5);
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected) return;
  const uint16_t width = read_le16(data, 9);
  const uint16_t height = read_le16(data, 11);
  const uint32_t total_bytes = read_le32(data, 13);
  const uint32_t crc = read_le32(data, 17);
  const uint32_t expected_bytes = (uint32_t)width * (uint32_t)height * 2U;

  if (width == 0 || height == 0 || total_bytes == 0 ||
      total_bytes != expected_bytes || total_bytes > kWallpaperMaxImageBytes) {
    rt_kprintf("[micband] wallpaper image rejected %ux%u bytes=%lu expected=%lu\n",
               width,
               height,
               (unsigned long)total_bytes,
               (unsigned long)expected_bytes);
    notify_wallpaper_result("error", "bad_start", session_id, ble.conn_generation);
    return;
  }
  const uint32_t generation = ble.conn_generation;
  bool allowed;
  {
    CriticalSectionScope lock;
    allowed = wallpaper_consumer_ready_locked() && g_wallpaper_sleep == WallpaperSleep::Open;
    if (allowed) g_wallpaper_transfer.active = false;
  }
  if (!allowed) {
    notify_wallpaper_result("error", "storage_busy", session_id, generation);
    return;
  }
  const uint8_t buffer_index =
      g_wallpaper_buffer_ready ? (uint8_t)(g_wallpaper_active_buffer ^ 1U) : 0U;
  if (g_wallpaper_buffer_capacity[buffer_index] < total_bytes) {
    rt_kprintf("[micband] wallpaper image too large bytes=%lu capacity=%lu\n",
               (unsigned long)total_bytes,
               (unsigned long)g_wallpaper_buffer_capacity[buffer_index]);
    notify_wallpaper_result("error", "too_large", session_id, generation);
    return;
  }
  if (!g_wallpaper_buffers[buffer_index]) {
    notify_wallpaper_result("error", "memory", session_id, generation);
    return;
  }
  if (micband_sf32_display_wallpaper_buffer_in_use(
          reinterpret_cast<const uint16_t *>(g_wallpaper_buffers[buffer_index]))) {
    notify_wallpaper_result("error", "display_busy", session_id, generation);
    return;
  }
  memset(g_wallpaper_buffers[buffer_index], 0, total_bytes);

  // A sleep decision or disconnect can win while clearing the spare pixels.
  {
    CriticalSectionScope lock;
    micband_sf32_ble_get_status(&ble);
    if (ble.connected && ble.conn_generation == generation && wallpaper_consumer_ready_locked() &&
        g_wallpaper_sleep == WallpaperSleep::Open) {
      g_wallpaper_transfer = {};
      g_wallpaper_transfer.conn_generation = ble.conn_generation;
      g_wallpaper_transfer.buffer = g_wallpaper_buffers[buffer_index];
      g_wallpaper_transfer.buffer_index = buffer_index;
      g_wallpaper_transfer.session_id = session_id;
      g_wallpaper_transfer.width = width;
      g_wallpaper_transfer.height = height;
      g_wallpaper_transfer.total_bytes = total_bytes;
      g_wallpaper_transfer.expected_crc = crc;
      g_wallpaper_transfer.last_progress_ms = micband_sf32_millis();
      g_wallpaper_rx_expired = false;
      g_wallpaper_transfer.active = true;
    }
  }
  if (!g_wallpaper_transfer.active) {
    notify_wallpaper_result("error", "storage_busy", session_id, generation);
    return;
  }
  rt_kprintf("[micband] wallpaper image start session=%lu %ux%u bytes=%lu crc=%lu\n",
             (unsigned long)session_id,
             width,
             height,
             (unsigned long)total_bytes,
             (unsigned long)crc);
  notify_wallpaper_result("start", "", session_id, generation);
}

void handle_wallpaper_image_chunk(const uint8_t *data, size_t len) {
  if (len < kWallpaperChunkHeaderBytes || !g_wallpaper_transfer.active) return;
  const uint32_t session_id = read_le32(data, 5);
  const uint32_t offset = read_le32(data, 9);
  const uint16_t payload_len = read_le16(data, 13);
  if (session_id != g_wallpaper_transfer.session_id) return;
  const uint32_t generation = g_wallpaper_transfer.conn_generation;
  if (payload_len == 0 ||
      kWallpaperChunkHeaderBytes + payload_len > len ||
      offset != g_wallpaper_transfer.received_bytes ||
      offset + payload_len > g_wallpaper_transfer.total_bytes) {
    rt_kprintf("[micband] wallpaper image bad chunk session=%lu offset=%lu len=%u received=%lu\n",
               (unsigned long)session_id,
               (unsigned long)offset,
               payload_len,
               (unsigned long)g_wallpaper_transfer.received_bytes);
    close_wallpaper_transfer();
    notify_wallpaper_result("error", "bad_chunk", session_id, generation);
    return;
  }

  const uint8_t *payload = data + kWallpaperChunkHeaderBytes;
  if (!g_wallpaper_transfer.buffer) {
    close_wallpaper_transfer();
    notify_wallpaper_result("error", "memory", session_id, generation);
    return;
  }
  memcpy(g_wallpaper_transfer.buffer + offset, payload, payload_len);
  g_wallpaper_transfer.crc =
      g_crc32.update(g_wallpaper_transfer.crc, payload, payload_len);
  {
    CriticalSectionScope lock;
    if (wallpaper_receiving_locked()) {
      g_wallpaper_transfer.received_bytes += payload_len;
      g_wallpaper_transfer.last_progress_ms = micband_sf32_millis();
      return;
    }
  }
  drop_stale_wallpaper_transfer(data, len);
}

void handle_wallpaper_image_end(const uint8_t *data, size_t len) {
  if (len < kWallpaperEndFrameBytes || !g_wallpaper_transfer.active) return;
  const uint32_t session_id = read_le32(data, 5);
  const uint32_t total_bytes = read_le32(data, 9);
  const uint32_t crc = read_le32(data, 13);
  if (session_id != g_wallpaper_transfer.session_id) return;
  const uint32_t generation = g_wallpaper_transfer.conn_generation;
  if (total_bytes != g_wallpaper_transfer.total_bytes ||
      g_wallpaper_transfer.received_bytes != g_wallpaper_transfer.total_bytes ||
      crc != g_wallpaper_transfer.expected_crc ||
      g_wallpaper_transfer.crc != g_wallpaper_transfer.expected_crc) {
    rt_kprintf("[micband] wallpaper image end mismatch session=%lu received=%lu/%lu crc=%lu/%lu\n",
               (unsigned long)session_id,
               (unsigned long)g_wallpaper_transfer.received_bytes,
               (unsigned long)g_wallpaper_transfer.total_bytes,
               (unsigned long)g_wallpaper_transfer.crc,
               (unsigned long)g_wallpaper_transfer.expected_crc);
    close_wallpaper_transfer();
    notify_wallpaper_result("error", "crc", session_id, generation);
    return;
  }

  MicbandSf32WallpaperStatus wallpaper;
  memset(&wallpaper, 0, sizeof(wallpaper));
  wallpaper.active = true;
  snprintf(wallpaper.category, sizeof(wallpaper.category), "image");
  snprintf(wallpaper.title, sizeof(wallpaper.title), "WALLPAPER");
  snprintf(wallpaper.mark, sizeof(wallpaper.mark), "IMG");
  snprintf(wallpaper.subtitle, sizeof(wallpaper.subtitle), "Full screen");
  wallpaper.image_pixels =
      reinterpret_cast<const uint16_t *>(g_wallpaper_transfer.buffer);
  wallpaper.image_width = g_wallpaper_transfer.width;
  wallpaper.image_height = g_wallpaper_transfer.height;
  wallpaper.image_bytes = g_wallpaper_transfer.total_bytes;
  wallpaper.image_crc32 = g_wallpaper_transfer.expected_crc;
  wallpaper.epoch_ms = micband_sf32_clock_epoch_ms();
  const bool queued = queue_wallpaper_save(wallpaper, g_wallpaper_transfer.buffer_index, session_id, generation);
  close_wallpaper_transfer();
  if (!queued) notify_wallpaper_result("error", "storage_busy", session_id, generation);
}

void handle_wallpaper_image_control(const uint8_t *data, size_t len) {
  drop_stale_wallpaper_transfer(data, len);
  switch (data[4]) {
    case 1:
      handle_wallpaper_image_start(data, len);
      break;
    case 2:
      handle_wallpaper_image_chunk(data, len);
      break;
    case 3:
      handle_wallpaper_image_end(data, len);
      break;
    default:
      break;
  }
}

void handle_wallpaper_control(const char *text) {
  drop_stale_wallpaper_transfer();
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected) return;
  if (g_wallpaper_save.busy || g_wallpaper_transfer.active) {
    notify_wallpaper_result("error", "busy", 0, ble.conn_generation);
    return;
  }
  MicbandSf32WallpaperStatus wallpaper;
  memset(&wallpaper, 0, sizeof(wallpaper));
  wallpaper.active = true;
  parse_json_string_after(text, "category", wallpaper.category, sizeof(wallpaper.category));
  parse_json_string_after(text, "title", wallpaper.title, sizeof(wallpaper.title));
  parse_json_string_after(text, "mark", wallpaper.mark, sizeof(wallpaper.mark));
  parse_json_string_after(text, "subtitle", wallpaper.subtitle, sizeof(wallpaper.subtitle));
  parse_uint64_after(text, "epoch_ms", &wallpaper.epoch_ms);

  fill_if_empty(wallpaper.category, sizeof(wallpaper.category), "today");
  fill_if_empty(wallpaper.title, sizeof(wallpaper.title), "24H BADGE");
  fill_if_empty(wallpaper.mark, sizeof(wallpaper.mark), "24H");
  fill_if_empty(wallpaper.subtitle, sizeof(wallpaper.subtitle), "Wallpaper");

  if (!queue_wallpaper_save(wallpaper, g_wallpaper_active_buffer ^ 1u, 0, ble.conn_generation)) {
    notify_wallpaper_result("error", "storage_busy", 0, ble.conn_generation);
  }
}

// ============ 壁纸接收结束 ============

// ============ BLE 认证 v1(配对码绑定 + 挑战-响应) ============

// Button confirmation and BLE control may run on different threads. Reserve
// the whole transaction without holding an interrupt mask across storage I/O.
class PairFileTransaction {
 public:
  PairFileTransaction() {
    const CriticalSectionScope critical;
    acquired = !g_pair_file_busy;
    if (acquired) g_pair_file_busy = true;
  }
  ~PairFileTransaction() {
    if (acquired) {
      const CriticalSectionScope critical;
      g_pair_file_busy = false;
    }
  }
  bool acquired;
};

// A token is eligible only after its entire record has been read and closed.
// The pending marker vetoes capture across an interrupted write or rollback.
static bool read_pair_token(uint8_t *token) {
  MicbandSf32File f;
  if (!micband_sf32_storage_open_read(kPairTokenPath, &f)) return false;
  char hex[33] = {};
  const int32_t n = micband_sf32_storage_read(&f, hex, sizeof(hex));
  return micband_sf32_storage_close(&f) && n == 32 &&
         micband_auth_from_hex(hex, token, sizeof(g_auth_token));
}

void auth_load_token(void) {
  if (g_auth_token_checked || !g_storage_ready) return;
  uint8_t token[sizeof(g_auth_token)];
  const int present = micband_sf32_storage_path_status(kPairTokenPath);
  const bool valid = present == 1 && read_pair_token(token);
  const bool committed = valid && micband_sf32_storage_path_status(kPairPendingPath) == 0;
  const CriticalSectionScope critical;
  // A different loader, pairing or removal may have won during SD I/O.
  if (g_auth_token_checked || g_pair_reset_in_progress || g_pair_file_busy) return;
  if (valid) memcpy(g_auth_token, token, sizeof(token));
  g_auth_token_fault = present != 0 && !valid;
  g_auth_token_valid = valid;
  g_auth_token_checked = true;
  g_capture_committed = committed && !g_capture_boot_veto;
}

/* 首帧前确定壁纸和绑定态。存储暂不可用时延后点屏，由充电门或壁纸工作
 * 线程重试；电池保护仍继续执行，不把读失败当成首次开机而闪出默认图。 */
bool prepare_boot_display_auth_state(void) {
  if (g_boot_display_auth_prepared && g_boot_wallpaper_prepared) return true;
  if (!g_storage_ready) {
    if (!micband_sf32_storage_mount(kStorageRoot)) return false;
    g_storage_ready = true;
    micband_diag_start();
  }
  restore_boot_wallpaper();
  if (!g_boot_wallpaper_prepared) return false;
  auth_load_token();
  if (!g_auth_token_checked) return false;
  if (!g_auth_token_valid && !g_auth_token_fault) micband_sf32_display_show_pairable_id();
  g_boot_display_auth_prepared = true;
  return true;
}

// 强制模式 = 存在绑定令牌。storage 未就绪时按强制处理(fail-closed,
// 防止开机早期窗口被未认证客户端钻空子;App 稍后重试即可)
bool auth_enforced(void) {
  if (!g_storage_ready) return true;
  auth_load_token();
  return !g_auth_token_checked || g_auth_token_fault || g_auth_token_valid;
}

bool auth_session_matches_current(void) {
  if (!g_auth_session_ok || g_auth_session_generation == 0u) return false;
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  return ble.connected && ble.conn_generation == g_auth_session_generation;
}

bool connection_generation_matches(uint32_t expected_generation) {
  if (expected_generation == 0u) return false;
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  return ble.connected && ble.conn_generation == expected_generation;
}

bool auth_session_allowed(void) {
  return !auth_enforced() || auth_session_matches_current() ||
         micband_auth_serial_trusted();
}

/* 显示层(C 文件)要区分"已有绑定待重置"与"欢迎配对"两态。
 * auth_enforced 是 C++ 名字,这里导出 C 链接的薄封装给 platform_port 用,
 * 必须放在 auth_enforced 定义之后。 */
extern "C" bool micband_sf32_auth_bound(void) {
  return auth_enforced();
}

/*
 * 绑定被拒事件窗:
 * 当 handle_pair_begin 因 already_bonded 拒绝一次绑定请求后,
 * 在 kBindRejectedNoticeMs 窗口内显示 "Need repair / 2x click";
 * 其余时间稳态显示 Waiting/for phone。
 * 仅由该事件触发,避免普通断连(手机走远、App 被杀、设备重启)也提示重置。
 */
volatile uint32_t g_bind_rejected_at_ms = 0;
constexpr uint32_t kBindRejectedNoticeMs = 3 * 60 * 1000;

extern "C" bool micband_sf32_bind_rejected_recently(void) {
  const uint32_t at = g_bind_rejected_at_ms;
  if (at == 0) return false;
  /* 无符号差防 millis 回绕 */
  return (micband_sf32_millis() - at) < kBindRejectedNoticeMs;
}

/*
 * 传输专用门:只有已配对绑定或通过认证的连接才能传文件。
 *
 * 与 auth_session_allowed 的区别在开放态:后者在设备无令牌时整体放行,
 * 以便首次配对的控制帧通过,但不应放开音频传输。
 * 传输只认本连接确实认证过:已绑定并通过 HMAC 质询,或本次配对刚完成
 * (两处都会置 g_auth_session_ok)。串口信任保留给本地调试。
 */
bool auth_transfer_allowed(void) {
  return auth_session_matches_current() || micband_auth_serial_trusted();
}

void auth_reset_session(void) {
  g_auth_session_ok = false;
  g_auth_session_generation = 0;
  g_auth_nonce_valid = false;
  g_auth_nonce_generation = 0;
  g_retention.replay_generation = 0;
  clear_pending_preauth_events();
  const rt_base_t pair_level = rt_hw_interrupt_disable();
#ifndef MICBAND_HW_V2
  const bool had_prompt = g_button_pairing.active;
#endif
  micband_policy::pair_retire(&g_button_pairing, micband_sf32_millis());
  g_button_pair_click_requested = false;
  rt_hw_interrupt_enable(pair_level);
#ifndef MICBAND_HW_V2
  if (had_prompt && !g_pair_reset_in_progress) micband_sf32_display_set_pairing_code(0);
#endif
  micband_sf32_display_set_bound_connection(false);
}

void pair_clear_state_only(void) {
#ifndef MICBAND_HW_V2
  g_recovery_notice_pending = false;
  g_recovery_notice_until_ms = 0;
#endif
  g_pair_code[0] = 0;
  g_pair_code_request[0] = 0;
  g_pair_code_generation = 0;
  g_pair_deadline_ms = 0;
  g_pair_fails = 0;
  const rt_base_t pair_level = rt_hw_interrupt_disable();
  micband_policy::pair_retire(&g_button_pairing, micband_sf32_millis());
  g_button_pair_click_requested = false;
  rt_hw_interrupt_enable(pair_level);
}

void pair_clear(void) {
  pair_clear_state_only();
  micband_sf32_display_set_pairing_code(0);
}

void notify_auth_required(void) {
  static uint32_t s_last_ms = 0;
  const uint32_t now = micband_sf32_millis();
  if (s_last_ms != 0 && now - s_last_ms < 1000) return;
  s_last_ms = now;
  rt_kprintf("[micband] control blocked (auth required)\n");
  (void)send_or_queue_current_control_reply(
      "{\"type\":\"auth_required\"}", false);
}

static bool pair_reset_allows_pairing(void) {
  if (!g_pair_reset_in_progress) return true;
  if (g_pair_reset_cleanup_started && micband_sf32_ble_pair_reset_ready()) {
    g_pair_reset_cleanup_started = false;
    g_pair_reset_prepared = false;
    g_pair_reset_in_progress = false;
    rt_kprintf("[micband] repair recovery ready; pairing gate reopened\n");
    return true;
  }
  return false;
}

void discard_unpublished_pair_token(const char *expected_hex) {
  bool removed = false;
  MicbandSf32File file;
  if (expected_hex && micband_sf32_storage_open_read(kPairTokenPath, &file)) {
    char current[33] = {0};
    const int32_t n = micband_sf32_storage_read(&file, current, 32u);
    const bool closed = micband_sf32_storage_close(&file);
    if (closed && n == 32 && memcmp(current, expected_hex, 32u) == 0) {
      removed = micband_sf32_storage_remove(kPairTokenPath);
    }
  }
  const bool absent = removed || micband_sf32_storage_path_status(kPairTokenPath) == 0;
  // ENOENT can mean a temporarily missing volume. Only our own successful
  // unlink proves the veto can be lifted. An orphan marker is safe to reuse.
  if (removed) (void)micband_sf32_storage_remove(kPairPendingPath);
  // Only absence reopens pairing. An ambiguous rollback must not enable a
  // token from a failed notification, even if it looks valid when re-read.
  g_auth_session_ok = false;
  g_auth_session_generation = 0;
  memset(g_auth_token, 0, sizeof(g_auth_token));
  g_auth_token_valid = false;
  g_auth_token_fault = !absent;
  g_auth_token_checked = true;
  g_capture_committed = false;
}

bool notify_pair_result_scoped(const char *json, uint32_t expected_generation) {
  const uint32_t started = micband_sf32_millis();
  while (!g_pair_reset_in_progress && connection_generation_matches(expected_generation) &&
         micband_sf32_millis() - started <= 500u) {
    const MicbandSf32BleNotifyResult result =
        try_notify_json_scoped(json, expected_generation);
    if (result == MICBAND_SF32_BLE_NOTIFY_OK) return true;
    if (result == MICBAND_SF32_BLE_NOTIFY_ERROR) return false;
    rt_thread_mdelay(10);
  }
  return false;
}

void send_button_pair_failure(const char *status, const char *request_id,
                              uint32_t generation) {
  if (!connection_generation_matches(generation)) return;
  char json[micband_reply::kBufferSize];
#ifdef MICBAND_HW_V2
  // Preserve the released V2 failure format.
  (void)request_id;
  const int length = snprintf(json, sizeof(json),
      "{\"type\":\"pair_result\",\"status\":\"%s\",\"method\":\"button_confirm\"}", status);
#else
  if (!micband_policy::canonical_uuid(request_id)) return;
  const int length = snprintf(json, sizeof(json),
      "{\"type\":\"pair_result\",\"status\":\"%s\",\"method\":\"button_confirm\","
      "\"request_id\":\"%s\"}", status, request_id);
#endif
  if (micband_reply::formatted(length, sizeof(json)))
    (void)send_or_queue_control_reply(json, generation, false);
}

bool complete_pairing(const char *method, const char *request_id,
                      uint32_t expected_generation) {
  if (g_pair_reset_in_progress || !connection_generation_matches(expected_generation)) return false;
  const auto fail = [&](const char *status) -> bool {
#ifndef MICBAND_HW_V2
    if (method && strcmp(method, "button_confirm") == 0) {
      send_button_pair_failure(status, request_id, expected_generation);
      return false;
    }
#endif
    char json[micband_reply::kBufferSize];
    const int length = snprintf(json, sizeof(json),
        "{\"type\":\"pair_result\",\"status\":\"%s\"}", status);
    if (micband_reply::formatted(length, sizeof(json)))
      (void)send_or_queue_control_reply(json, expected_generation, false);
    return false;
  };
  PairFileTransaction transaction;
  if (!transaction.acquired || g_pair_reset_in_progress) return fail("busy");
  uint8_t token[16];
  if (!micband_auth_random_bytes(token, sizeof(token))) return fail("rng_error");
  char hex[33];
  micband_auth_to_hex(token, sizeof(token), hex);
  // A zero-byte marker needs no extra data cluster on the recording volume.
  if (!g_storage_ready || !g_auth_token_checked || g_auth_token_fault || g_auth_token_valid ||
      !micband_sf32_storage_write_text(kPairPendingPath, "") ||
      micband_sf32_storage_path_status(kPairPendingPath) != 1) {
    return fail("store_error");
  }
  uint8_t stored[sizeof(token)];
  if (!micband_sf32_storage_write_text(kPairTokenPath, hex) ||
      !read_pair_token(stored) || memcmp(stored, token, sizeof(token)) != 0) {
    discard_unpublished_pair_token(hex);
    return fail("store_error");
  }
  if (g_pair_reset_in_progress || !connection_generation_matches(expected_generation)) {
    discard_unpublished_pair_token(hex);
    return false;
  }
  char json[micband_reply::kBufferSize];
  const bool reply_ok = micband_reply::format_pair_success(
      json, sizeof(json), method, request_id, hex);
  if (!reply_ok) {
    discard_unpublished_pair_token(hex);
    rt_kprintf("[micband] pair success reply exceeded ATT payload\n");
    return false;
  }
  if (!notify_pair_result_scoped(json, expected_generation)) {
    discard_unpublished_pair_token(hex);
    return false;
  }
  // Keep access control even if finalizing the marker fails. The phone has
  // received its token, but only a completed transaction can enable capture.
  const bool committed = !g_pair_reset_in_progress &&
                         micband_sf32_storage_remove(kPairPendingPath);
  // The key worker can revoke between the check above and unlink. Restore
  // the veto before releasing the transaction if unlink raced that request.
  if (committed && g_pair_reset_in_progress)
    (void)micband_sf32_storage_write_text(kPairPendingPath, "");
  {
    const CriticalSectionScope critical;
    memcpy(g_auth_token, token, sizeof(g_auth_token));
    g_auth_token_valid = true;
    g_auth_token_checked = true;
    g_capture_committed = committed && !g_pair_reset_in_progress;
  }
  if (!committed) rt_kprintf("[micband] pair incomplete, capture disabled\n");
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
  g_bind_rejected_at_ms = 0;
  pair_clear_state_only();
#ifdef MICBAND_HW_V2
  /* Clear explicit repair ID even if the token recipient disconnected between
   * its success notification and publication of the authenticated session. */
  (void)micband_sf32_display_hide_pairable_id();
#endif
  if (!g_pair_reset_in_progress && connection_generation_matches(expected_generation)) {
    g_auth_session_ok = true;
    g_auth_session_generation = expected_generation;
    micband_sf32_display_set_bound_connection(true);
#ifdef MICBAND_HW_V2
    micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_BOUND, "pair-success");
#endif
  } else {
    /* The owner received the token, but the link ended before publication.
     * Keep the durable token and require that owner to authenticate again;
     * never lend the completed session to the replacement connection. */
    g_auth_session_ok = false;
    g_auth_session_generation = 0;
#ifndef MICBAND_HW_V2
    if (!g_pair_reset_in_progress) micband_sf32_display_set_pairing_code(0);
#endif
  }
  rt_kprintf("[micband] paired ok method=%s token %.4s... (%u hex chars, redacted)\n",
             method && method[0] ? method : "legacy", hex, (unsigned)strlen(hex));
  return true;
}

void handle_button_pair_begin(const char *text) {
#ifndef MICBAND_HW_V2
  if (!micband_policy::v1_button_pairing(MICBAND_FW_VERSION)) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"unsupported_method\"}", false);
    return;
  }
#endif
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || !ble.conn_generation) return;
  char request_id[37];
  if (!parse_json_string_after(text, "request_id", request_id, sizeof(request_id)) ||
      !micband_policy::canonical_uuid(request_id)) {
    (void)send_or_queue_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"invalid_request\","
        "\"method\":\"button_confirm\"}", ble.conn_generation, false);
    return;
  }
  // Boot loads the token. Never access storage from the GATT callback.
  if (!pair_reset_allows_pairing() || !g_storage_ready || !g_auth_token_checked ||
      g_auth_token_fault || (g_pair_file_busy && !g_button_pairing.completing)) {
    send_button_pair_failure("not_ready", request_id, ble.conn_generation);
    return;
  }
  if (g_auth_token_valid) {
    g_bind_rejected_at_ms = micband_sf32_millis();
    send_button_pair_failure("already_bonded", request_id, ble.conn_generation);
    return;
  }
  const uint32_t now = micband_sf32_millis();
  const rt_base_t pair_level = rt_hw_interrupt_disable();
  if (g_pair_reset_in_progress) {
    rt_hw_interrupt_enable(pair_level);
    send_button_pair_failure("not_ready", request_id, ble.conn_generation);
    return;
  }
#ifndef MICBAND_HW_V2
  // A retry while the original result is being persisted must not race it
  // with a terminal busy response carrying that very same request ID.
  if (g_button_pairing.completing && g_button_pair_click.conn_generation == ble.conn_generation &&
      strcmp(g_button_pair_click.request_id, request_id) == 0) {
    rt_hw_interrupt_enable(pair_level);
    return;
  }
#endif
  const micband_policy::PairBeginResult result = micband_policy::pair_begin(
      &g_button_pairing, request_id, ble.conn_generation, now);
  if (result == micband_policy::PairBeginResult::kStarted)
    g_button_pair_click_requested = false;
  const uint32_t remaining_ms =
      micband_policy::pair_remaining_ms(g_button_pairing, now);
#ifndef MICBAND_HW_V2
  const auto request = g_button_pairing;
#endif
  rt_hw_interrupt_enable(pair_level);
  if (result == micband_policy::PairBeginResult::kBusy) {
    send_button_pair_failure("busy", request_id, ble.conn_generation);
    return;
  }
  if (result == micband_policy::PairBeginResult::kInvalidRequest) {
    send_button_pair_failure("invalid_request", request_id, ble.conn_generation);
    return;
  }
  char json[micband_reply::kBufferSize];
#ifndef MICBAND_HW_V2
  if (result == micband_policy::PairBeginResult::kStarted) {
    g_recovery_notice_pending = false;
    g_recovery_notice_until_ms = 0;
    micband_sf32_display_set_pairing_code("Click once");
    const rt_base_t level = rt_hw_interrupt_disable();
    const bool current = micband_policy::same_button_request(g_button_pairing, request);
    if (current) g_button_pairing.prompt_queued = true;
    rt_hw_interrupt_enable(level);
    if (g_pair_reset_in_progress) {
      // Only restore a notice already authorized by the key worker.
      if (g_pair_reset_prepared) micband_sf32_display_show_repair_notice();
    } else if (!current && !g_button_pairing.active) micband_sf32_display_set_pairing_code(0);
  } else if (request.ready_sent && remaining_ms &&
             micband_reply::format_pair_ready(json, sizeof(json), request_id, remaining_ms)) {
    // A replay never redraws, renews the window or queues a late ready.
    (void)try_notify_json_scoped(json, ble.conn_generation);
  }
#else
  if (micband_reply::format_pair_ready(json, sizeof(json), request_id, remaining_ms))
    (void)send_or_queue_control_reply(json, ble.conn_generation, false);
#endif
  rt_kprintf("[micband] button pairing %s request=%s gen=%lu remaining=%lums\n",
             result == micband_policy::PairBeginResult::kStarted ? "opened" : "replayed",
             request_id, (unsigned long)ble.conn_generation,
             (unsigned long)remaining_ms);
}

bool parse_request_uuid(const char *text, char *request_id, size_t request_id_len);

void handle_pair_begin(const char *text) {
  char method[24];
  if (parse_json_string_after(text, "method", method, sizeof(method))) {
    if (strcmp(method, "button_confirm") == 0) {
      handle_button_pair_begin(text);
    } else {
      (void)send_or_queue_current_control_reply(
          "{\"type\":\"pair_result\",\"status\":\"unsupported_method\"}", false);
    }
    return;
  }
#ifndef MICBAND_HW_V2
  if (micband_policy::v1_button_pairing(MICBAND_FW_VERSION)) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"unsupported_method\"}", false);
    return;
  }
#endif
  if (!pair_reset_allows_pairing()) {
    rt_kprintf("[micband] pair_begin rejected while repair recovery is in progress\n");
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  if (!g_storage_ready) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  auth_load_token();
  if (!g_auth_token_checked || g_auth_token_fault || g_pair_file_busy) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  if (g_auth_token_valid) {
    // 重新配对必须先经已认证连接 unpair(或物理串口 mbctl unpair)
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"already_bonded\"}", false);
    // 登记"绑定被拒"事件时刻,供浮窗据此限时显示 Need repair(见下方
    // micband_sf32_bind_rejected_recently 与 platform_port 的浮窗);
    // 有手机请求绑定但设备已有绑定时触发。
    g_bind_rejected_at_ms = micband_sf32_millis();
    micband_sf32_display_kick();
    return;
  }
  uint8_t rnd[4];
  if (!micband_auth_random_bytes(rnd, sizeof(rnd))) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"rng_error\"}", false);
    return;
  }
  const uint32_t v =
      (((uint32_t)rnd[0] << 24) | ((uint32_t)rnd[1] << 16) | ((uint32_t)rnd[2] << 8) | rnd[3]) %
      1000000u;
  snprintf(g_pair_code, sizeof(g_pair_code), "%06lu", (unsigned long)v);
  // Older phones send a bare pair_begin. Only echo a validated request ID.
  g_pair_code_generation = g_ble_last_conn_generation;
  if (!parse_request_uuid(text, g_pair_code_request, sizeof(g_pair_code_request))) {
    g_pair_code_request[0] = 0;
  }
  g_pair_deadline_ms = micband_sf32_millis() + kPairWindowMs;
  g_pair_fails = 0;
#ifndef MICBAND_HW_V2
  // A real pairing code supersedes the temporary repair notice permanently.
  g_recovery_notice_pending = false;
  g_recovery_notice_until_ms = 0;
#endif
  micband_sf32_display_set_pairing_code(g_pair_code);
#ifdef MICBAND_HW_V2
  // v2:墨水屏整刷有十几秒延迟,三短音先提示用户查看配对码
  micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_PAIRING,
                                  "pair-code-ready");
#endif
  rt_kprintf("[micband] pairing code ready (window %lus)\n",
             (unsigned long)(kPairWindowMs / 1000));
  char ready[micband_reply::kBufferSize];
  if (g_pair_code_request[0]) {
    snprintf(ready, sizeof(ready), "{\"type\":\"pair_ready\",\"request_id\":\"%s\"}",
             g_pair_code_request);
  } else {
    snprintf(ready, sizeof(ready), "{\"type\":\"pair_ready\"}");
  }
  (void)send_or_queue_control_reply(ready, g_pair_code_generation, false);
}

void handle_pair_commit(const char *text) {
#ifndef MICBAND_HW_V2
  if (micband_policy::v1_button_pairing(MICBAND_FW_VERSION)) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"unsupported_method\"}", false);
    return;
  }
#endif
  if (!pair_reset_allows_pairing()) {
    rt_kprintf("[micband] pair_commit rejected while repair recovery is in progress\n");
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  if (!g_pair_code[0] || !connection_generation_matches(g_pair_code_generation) ||
      micband_sf32_millis() > g_pair_deadline_ms) {
    pair_clear();
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"expired\"}", false);
    return;
  }
  char code[12];
  if (!parse_json_string_after(text, "code", code, sizeof(code)) ||
      strcmp(code, g_pair_code) != 0) {
    g_pair_fails += 1;
    if (g_pair_fails >= kPairMaxFails) pair_clear();
    rt_kprintf("[micband] pair_commit bad code (%lu/%lu)\n", (unsigned long)g_pair_fails,
               (unsigned long)kPairMaxFails);
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"bad_code\"}", false);
    return;
  }
  complete_pairing(0, 0, g_pair_code_generation);
}

void handle_pair_cancel(const char *text) {
  char method[24];
  char request_id[37];
  if (!parse_json_string_after(text, "method", method, sizeof(method)) ||
      (strcmp(method, "button_confirm") != 0 && strcmp(method, "code") != 0) ||
      !parse_request_uuid(text, request_id, sizeof(request_id))) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"invalid_request\"}", false);
    return;
  }
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (strcmp(method, "code") == 0) {
    // A late cancel must never erase a newer code or a confirmed binding.
    if (!ble.connected || !g_pair_code[0] || g_auth_token_valid ||
        g_pair_code_generation != ble.conn_generation ||
        strcmp(g_pair_code_request, request_id) != 0) return;
    pair_clear();
    char reply[micband_reply::kBufferSize];
    snprintf(reply, sizeof(reply),
             "{\"type\":\"pair_result\",\"status\":\"cancelled\",\"request_id\":\"%s\"}",
             request_id);
    (void)send_or_queue_control_reply(reply, ble.conn_generation, false);
    rt_kprintf("[micband] pairing code cancelled\n");
    return;
  }
  const rt_base_t pair_level = rt_hw_interrupt_disable();
  const bool matches = g_button_pairing.active &&
      g_button_pairing.conn_generation == ble.conn_generation &&
      strcmp(g_button_pairing.request_id, request_id) == 0;
  if (matches) {
    micband_policy::pair_retire(&g_button_pairing, micband_sf32_millis());
    g_button_pair_click_requested = false;
  }
  rt_hw_interrupt_enable(pair_level);
  if (!matches) {
    // A late cancel can race a claimed success. Never make this stale
    // cancellation look like a terminal result for the original request.
    (void)send_or_queue_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"stale\","
        "\"method\":\"button_confirm\"}", ble.conn_generation, false);
    return;
  }
#ifndef MICBAND_HW_V2
  if (!g_pair_reset_in_progress) micband_sf32_display_set_pairing_code(0);
#endif
  char json[micband_reply::kBufferSize];
  if (micband_reply::format_pair_cancelled(
          json, sizeof(json), request_id)) {
    (void)send_or_queue_control_reply(json, ble.conn_generation, false);
  }
}

// The V1 panel drains asynchronously. Retry BUSY here, never in the generic
// notification queue where a delayed ready could outlive a cancellation.
void poll_button_pair_ready(void) {
#ifndef MICBAND_HW_V2
  const rt_base_t level = rt_hw_interrupt_disable();
  const auto request = g_button_pairing;
  rt_hw_interrupt_enable(level);
  if (!request.active || request.ready_sent) return;
  const uint32_t presented = request.prompt_queued
      ? micband_sf32_display_pairing_presented_at_ms("Click once") : 0u;
  const uint32_t now = micband_sf32_millis();
  // Bound display and notification retries well inside the phone's 10s timer.
  constexpr uint32_t kPromptTimeoutMs = 5000u;
  bool sent = false;
  if (connection_generation_matches(request.conn_generation) && !g_pair_reset_in_progress &&
      now - request.opened_at_ms < kPromptTimeoutMs) {
    if (!presented || !micband_policy::time_at_or_before(request.opened_at_ms, presented) ||
        !micband_policy::time_at_or_before(presented, now)) return;
    char json[micband_reply::kBufferSize];
    if (micband_reply::format_pair_ready(json, sizeof(json), request.request_id,
                                        micband_policy::pair_remaining_ms(request, now))) {
      const rt_base_t guard = rt_hw_interrupt_disable();
      const bool current = micband_policy::same_button_request(g_button_pairing, request);
      rt_hw_interrupt_enable(guard);
      if (!current || g_pair_reset_in_progress) return;
      const auto result = try_notify_json_scoped(json, request.conn_generation);
      if (result == MICBAND_SF32_BLE_NOTIFY_BUSY) return;
      sent = result == MICBAND_SF32_BLE_NOTIFY_OK;
    }
  }
  const rt_base_t finish = rt_hw_interrupt_disable();
  const bool current = micband_policy::same_button_request(g_button_pairing, request);
  if (current && sent) {
    g_button_pairing.ready_sent = true;
  } else if (current) {
    micband_policy::pair_retire(&g_button_pairing, now);
    g_button_pair_click_requested = false;
  }
  rt_hw_interrupt_enable(finish);
  if (current && !sent && !g_pair_reset_in_progress) {
    if (!g_button_pairing.active) micband_sf32_display_set_pairing_code(0);
    send_button_pair_failure("not_ready", request.request_id, request.conn_generation);
  }
#endif
}

void poll_button_pairing(void) {
  if (!g_button_pairing.active && !g_button_pair_click_requested) return;
  if (!g_button_pairing.ready_sent) poll_button_pair_ready();
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  micband_policy::ButtonPairingState confirmed = {};
  const uint32_t now = micband_sf32_millis();
  const rt_base_t pair_level = rt_hw_interrupt_disable();
#ifndef MICBAND_HW_V2
  if (!g_button_pairing.ready_sent) {
    // Keep a real click after presentation while the transport is busy.
    if (g_button_pair_click_requested &&
        !micband_policy::same_button_request(g_button_pairing, g_button_pair_click))
      g_button_pair_click_requested = false;
    rt_hw_interrupt_enable(pair_level);
    return;
  }
#endif
  if (g_button_pair_click_requested && !g_pair_reset_in_progress && !g_auth_token_valid &&
      ble.connected && ble.conn_generation == g_button_pair_click.conn_generation &&
      micband_policy::same_button_request(g_button_pairing, g_button_pair_click)) {
    confirmed = g_button_pair_click;
    /* Claim this exact request before storage can yield. A later cancel/new
     * request cannot substitute another UUID underneath this physical click. */
    micband_policy::pair_retire(&g_button_pairing, now);
    g_button_pairing.completing = true;
  }
  if (g_button_pair_click_requested) {
    g_button_pair_click_requested = false;
  }
  /* Keep a small classifier grace after the 30s release deadline. A click
   * released on time is dispatched only after the 450ms double-click window. */
  const bool expired = g_button_pairing.active &&
      static_cast<int32_t>(now - (g_button_pairing.deadline_ms + 1000u)) > 0;
  if (expired) micband_policy::pair_retire(&g_button_pairing, now);
  rt_hw_interrupt_enable(pair_level);
  if (confirmed.active) {
    const bool paired = complete_pairing("button_confirm", confirmed.request_id,
                                         confirmed.conn_generation);
#ifndef MICBAND_HW_V2
    if (!paired && !g_pair_reset_in_progress) micband_sf32_display_set_pairing_code(0);
#else
    (void)paired;
#endif
    const rt_base_t level = rt_hw_interrupt_disable();
    g_button_pairing.completing = false;
    rt_hw_interrupt_enable(level);
  }
#ifndef MICBAND_HW_V2
  if (expired && !g_pair_reset_in_progress && !g_button_pairing.active)
    micband_sf32_display_set_pairing_code(0);
#endif
}

void handle_auth_begin(void) {
  /* A new nonce supersedes every undelivered preauth reply on this link. This
   * prevents a delayed old challenge from becoming visible after replacement. */
  clear_pending_preauth_events();
  g_auth_nonce_valid = false;
  g_auth_nonce_generation = 0u;
  if (!pair_reset_allows_pairing()) {
    g_auth_nonce_valid = false;
    rt_kprintf("[micband] auth_begin rejected while repair recovery is in progress\n");
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  const bool enforced = auth_enforced();
  if (!g_auth_token_checked || g_auth_token_fault) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  if (!enforced) {
    micband_sf32_display_set_bound_connection(false);
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"open\"}", false);
    return;
  }
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!ble.connected || ble.conn_generation == 0u) {
    g_auth_nonce_valid = false;
    g_auth_nonce_generation = 0;
    return;
  }
  if (!micband_auth_random_bytes(g_auth_nonce, sizeof(g_auth_nonce))) {
    (void)send_or_queue_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"rng_error\"}",
        ble.conn_generation, false);
    return;
  }
  g_auth_nonce_valid = true;
  g_auth_nonce_generation = ble.conn_generation;
  char hex[33];
  micband_auth_to_hex(g_auth_nonce, sizeof(g_auth_nonce), hex);
  char json[96];
  fmt(json, sizeof(json), "{\"type\":\"auth_challenge\",\"nonce\":\"%s\"}", hex);
  rt_kprintf("[micband] auth challenge %s\n", hex);
  if (!send_or_queue_control_reply(json, ble.conn_generation, false)) {
    g_auth_nonce_valid = false;
    g_auth_nonce_generation = 0u;
  }
}

void handle_auth(const char *text) {
  if (!pair_reset_allows_pairing()) {
    g_auth_nonce_valid = false;
    rt_kprintf("[micband] auth rejected while repair recovery is in progress\n");
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  const bool enforced = auth_enforced();
  if (!g_auth_token_checked || g_auth_token_fault) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"not_ready\"}", false);
    return;
  }
  if (!enforced) {
    micband_sf32_display_set_bound_connection(false);
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"open\"}", false);
    return;
  }
  char mac_hex[80];
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (!g_auth_nonce_valid || !parse_json_string_after(text, "mac", mac_hex, sizeof(mac_hex))) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"fail\"}", false);
    return;
  }
  const uint32_t nonce_generation = g_auth_nonce_generation;
  clear_pending_preauth_events();  // Never resend a consumed challenge.
  g_auth_nonce_valid = false;  // nonce 单次使用,失败须重新 auth_begin
  g_auth_nonce_generation = 0;
  if (!ble.connected || nonce_generation == 0u ||
      ble.conn_generation != nonce_generation) {
    g_auth_session_ok = false;
    g_auth_session_generation = 0;
    return;
  }
  uint8_t expect[32];
  micband_auth_hmac_sha256(g_auth_token, sizeof(g_auth_token), g_auth_nonce, sizeof(g_auth_nonce),
                           expect);
  char expect_hex[65];
  micband_auth_to_hex(expect, sizeof(expect), expect_hex);
  if (micband_auth_hex_equal(mac_hex, expect_hex)) {
    if (!connection_generation_matches(nonce_generation)) return;
    g_auth_session_ok = true;
    g_auth_session_generation = nonce_generation;
    g_bind_rejected_at_ms = 0;
    micband_sf32_display_set_bound_connection(true);
    rt_kprintf("[micband] auth ok\n");
    (void)send_or_queue_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"ok\"}", nonce_generation, false);
  } else {
    g_auth_session_ok = false;
    g_auth_session_generation = 0;
    micband_sf32_display_set_bound_connection(false);
    rt_kprintf("[micband] auth fail\n");
    (void)send_or_queue_control_reply(
        "{\"type\":\"auth_result\",\"status\":\"fail\"}", nonce_generation, false);
  }
}

static bool erase_pair_token() {
  // Keep a durable veto if the card permits a write but rejects deletion.
  const bool stopped = micband_sf32_audio_stop();
  if (!g_storage_ready) return false;
  const int present = micband_sf32_storage_path_status(kPairTokenPath);
  if (present != 0 || g_auth_token_valid || g_auth_token_fault) {
    const bool marked = micband_sf32_storage_write_text(kPairPendingPath, "");
    // A missing volume can also look like ENOENT. For a previously known
    // token require either an actual unlink or proof that the volume is live.
    if (!stopped || (present == 0 && !marked) ||
        (present != 0 && !micband_sf32_storage_remove(kPairTokenPath)) ||
        micband_sf32_storage_path_status(kPairTokenPath) != 0) return false;
  }
  if (present != 0) (void)micband_sf32_storage_remove(kPairPendingPath);
  const CriticalSectionScope critical;
  g_capture_committed = false;
  memset(g_auth_token, 0, sizeof(g_auth_token));
  g_auth_token_valid = false;
  g_auth_token_checked = true;
  g_auth_token_fault = false;
  return stopped;
}

void handle_unpair(void) {
  PairFileTransaction transaction;
  if (!transaction.acquired) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"busy\"}", false);
    return;
  }
  capture_revoke();
  micband_ota_transfer_finish(0);
  if (!erase_pair_token()) {
    (void)send_or_queue_current_control_reply(
        "{\"type\":\"pair_result\",\"status\":\"store_error\"}", false);
    return;
  }
  g_bind_rejected_at_ms = 0;
  auth_reset_session();
#ifdef MICBAND_HW_V2
  /* 方屏把“清验证码 + 未绑定设备号”合成同一帧，避免慢屏先画一次
   * Waiting/旧验证码，紧接着又整刷设备号。 */
  pair_clear_state_only();
#else
  pair_clear();
#endif
#ifdef MICBAND_HW_V2
  micband_sf32_display_show_pairable_id();
#else
  micband_sf32_display_set_bound_connection(false);
#endif
  rt_kprintf("[micband] unpaired, back to open mode\n");
  (void)send_or_queue_current_control_reply(
      "{\"type\":\"pair_result\",\"status\":\"unpaired\"}", false);
  // 解绑时应用层 pair.token 与协议栈 NOR bond 两层一起清除,
  // 避免换机重绑被旧链路密钥挡住。回执先行:删的是持久化链路密钥,
  // 不影响当前已加密链路;若栈实现选择断链,属解绑后的预期行为。
  micband_sf32_ble_clear_bonds();
}

// 认证会话与 BLE 连接同生命周期;新连接建立同样清零,防 mbctl 或上一
// 连接的会话态被下一个客户端白捡。配对窗口超时在此顺带回收。
void sync_auth_connection_lifecycle(void) {
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  // Also retire legacy requests and lost cancellation writes on link loss.
  if (g_pair_code[0] && (!ble.connected || ble.conn_generation != g_pair_code_generation)) {
    pair_clear();
    rt_kprintf("[micband] pairing code cleared on link change\n");
  }
  // 靠单调连接代号复位会话,而非 bool connected——一个轮询间隔内快速
  // 断→重连会合并成 bool 无跳变而漏复位,使未认证新客户端白捡上一会话绕过 HMAC。
  // 代号每次连接建立必 +1,变化即复位;断开(connected 转假)也复位。
  if (ble.conn_generation != g_ble_last_conn_generation) {
    micband_diag_event(MICBAND_DIAG_BLE_STATE, ble.conn_generation, ble.connected, 1);
    if (g_ble_last_conn_generation != 0u) {
      /* A fast disconnect/reconnect can hide the intermediate connected=false
       * sample. Generation change is therefore the authoritative boundary for
       * closing any old client's file stream. */
      g_transfer_requested = false;
      g_transfer_abort_no_requeue = true;
      g_transfer_abort_requested = true;
      if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    }
    auth_reset_session();
    g_last_storage_info_valid = false;
    g_last_storage_info_request_id[0] = 0;
    g_ble_last_conn_generation = ble.conn_generation;
  }
  if (ble.connected != g_ble_was_connected) {
    micband_diag_event(MICBAND_DIAG_BLE_STATE, ble.conn_generation, ble.connected, 2);
    if (!ble.connected) {
      auth_reset_session();
      g_last_storage_info_valid = false;
      g_last_storage_info_request_id[0] = 0;
      /* A disconnected phone cannot consume the queued stream. Drop only the
       * volatile transfer intent and ask the recorder worker to close its read
       * handle; the source file and App-side .part/offset remain untouched.
       * A later authenticated ready restarts discovery and can seek to offset. */
      g_transfer_requested = false;
      g_transfer_abort_no_requeue = true;
      g_transfer_abort_requested = true;
      if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    }
    g_ble_was_connected = ble.connected;
  }
}

void poll_auth_lifecycle(void) {
  sync_auth_connection_lifecycle();
  if (g_pair_code[0] && micband_sf32_millis() > g_pair_deadline_ms) {
    rt_kprintf("[micband] pairing window expired\n");
    pair_clear();
  }
  const uint32_t bind_rejected_at = g_bind_rejected_at_ms;
  if (bind_rejected_at != 0 &&
      (uint32_t)(micband_sf32_millis() - bind_rejected_at) >=
          kBindRejectedNoticeMs) {
    /* 拒绝绑定的提示到期后只请求一次显示更新, V2 断连提示另由 business_usability_tick 管理. */
    g_bind_rejected_at_ms = 0;
    micband_sf32_display_kick();
    rt_kprintf("[micband] bind-rejected notice expired; display returns to Waiting\n");
  }
}

void business_usability_tick(void) {
#ifdef MICBAND_HW_V2
  static bool link_warning_visible = false;
  static bool loss_pending = false;
  static uint32_t loss_since_ms;
  if (micband_ota_session_active()) {
    loss_pending = false;
    // Freeze existing W, but discard elapsed disconnect/recovery time during OTA.
    g_business_usability.unusable_timer_active = false;
    g_business_usability.usable_timer_active = false;
    return;
  }
  if (!auth_enforced() || g_pair_reset_in_progress) {
    loss_pending = false;
    if (link_warning_visible) {
      micband_sf32_display_set_business_warning(false);
      link_warning_visible = false;
    }
    micband_policy::business_usability_reset(&g_business_usability);
    return;
  }
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  const bool bound_connected = ble.connected && g_auth_session_ok &&
      g_auth_session_generation != 0u && ble.conn_generation == g_auth_session_generation;
  const uint32_t now = micband_sf32_millis();
  const bool lost = g_storage_ready && !bound_connected;
  if (lost && !loss_pending) loss_since_ms = now;
  loss_pending = lost;
  // Debounce the visual edge only. Unauthenticated reconnects do not reset it.
  const bool show_link_warning = lost && (link_warning_visible || now - loss_since_ms >= 10000u);
  if (show_link_warning != link_warning_visible) {
    micband_sf32_display_set_business_warning(show_link_warning);
    link_warning_visible = show_link_warning;
  }

  // The buzzer still diagnoses business readiness, not just the BLE link.
  const bool usable = bound_connected && ble.notify_enabled && g_recording_ready;
  const uint32_t action = micband_policy::business_usability_tick(
      &g_business_usability, usable, now);
  if (action & micband_policy::kBusinessShowWarning) {
    micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_WARNING,
                                    "business-unusable-120s");
    rt_kprintf("[micband] business unavailable 120s; beep queued\n");
  }
  if (action & micband_policy::kBusinessRearmed) {
    rt_kprintf("[micband] business usable 60s; warning rearmed\n");
  }
#endif
}

// 电源键快速双击请求清配对并恢复广播. 驱动负责区分单击, 快速双击和长按.
// 原实现监听 KEY1/PA10——本板该脚位无实体按键,功能从未生效。
// 按键线程先停采并清除绑定, 主循环清 bond 和恢复广播.
static volatile bool g_pair_reset_requested = false;
static volatile bool g_pair_reset_deferred = false;

// Only the owner of PairFileTransaction may remove the binding. A reset
// indication means the audio driver has stopped and no token can revive it.
static bool prepare_pair_reset() {
  if (!erase_pair_token()) {
    g_pair_reset_in_progress = false;
    rt_kprintf("[micband] repair incomplete, capture disabled\n");
    return false;
  }
  g_pair_reset_prepared = true;
#ifdef MICBAND_HW_V2
  micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_REPAIR,
                                  "repair-double-click-immediate");
#else
  micband_sf32_display_show_repair_notice();
#endif
  return true;
}

static void pair_reset_request_handler(void) {
  micband_diag_event(MICBAND_DIAG_REPAIR_REQUEST, g_transfer_state.active,
                    g_idea_display_on, g_pair_reset_requested);
  /* 同一轮 repair 尚未完成时，重复双击不得再次清 bond、stop/start 广播，
   * 也不重复蜂鸣/刷屏；否则异步回调会互相覆盖，反而导致 App 扫不到。 */
  if (g_pair_reset_in_progress || g_pair_reset_requested) {
    rt_kprintf("[micband] repair request coalesced while recovery is active\n");
    return;
  }
  g_pair_reset_in_progress = true;
  capture_revoke();
  micband_ota_transfer_finish(0);
  g_pair_reset_cleanup_started = false;
  const rt_base_t pair_level = rt_hw_interrupt_disable();
  micband_policy::pair_retire(&g_button_pairing, micband_sf32_millis());
  g_button_pair_click_requested = false;
  rt_hw_interrupt_enable(pair_level);
  g_transfer_requested = false;
  g_transfer_abort_no_requeue = true;
  g_transfer_abort_requested = true;
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
  // This is the key worker, never an ISR. Do not wait for the main loop
  // to stop the microphone or to persist the revocation. The audio lock
  // is released before any filesystem call, including in the busy path.
  PairFileTransaction transaction;
  g_pair_reset_deferred = !transaction.acquired || !g_storage_ready;
  if (!g_pair_reset_deferred) {
    if (!prepare_pair_reset()) return;
  } else {
    // Wait for mount or the current transaction before removing the token.
    // Leave a veto for any old binding until cleanup if the card is ready.
    (void)micband_sf32_audio_stop();
    if (g_storage_ready)
      (void)micband_sf32_storage_write_text(kPairPendingPath, "");
  }
  g_pair_reset_requested = true;
}

#ifndef MICBAND_HW_V2
static void poll_recovery_notice(uint32_t now) {
  if (!g_recovery_notice_pending) return;
  if (g_pair_code[0] || auth_session_matches_current()) {
    g_recovery_notice_pending = false;
    g_recovery_notice_until_ms = 0;
    return;
  }
  const uint32_t presented_at =
      micband_sf32_display_pairing_presented_at_ms("Re-pair");
  if (presented_at == 0 || !g_recovery_notice_pending) return;
  g_recovery_notice_until_ms = presented_at + kRecoveryNoticeMs;
  // The display may complete after this poll's `now` snapshot. Signed ordering
  // prevents a future timestamp from looking 49 days old; unsigned delta also
  // handles the normal millisecond-counter wrap without a zero deadline trap.
  if ((int32_t)(now - presented_at) >= 0 &&
      (uint32_t)(now - presented_at) >= kRecoveryNoticeMs) {
    g_recovery_notice_pending = false;
    g_recovery_notice_until_ms = 0;
    if (!g_pair_code[0]) micband_sf32_display_set_pairing_code(0);
  }
}
#endif

void poll_recovery_gesture(void) {
#ifndef MICBAND_HW_V2
  const uint32_t now = micband_sf32_millis();
#endif

  if (g_pair_reset_requested) {
    if (g_pair_reset_deferred && !g_storage_ready) return;
    PairFileTransaction transaction;
    if (!transaction.acquired) return;  // Keep the reset queued until rollback finishes.
    micband_diag_event(MICBAND_DIAG_REPAIR_STEP, 1, 0, 0);
    g_pair_reset_requested = false;
    // 双击在任何状态下都执行 Re-pair,不做连接态护栏;
    // 误触风险由驱动层去抖承担。
    micband_diag_event(MICBAND_DIAG_REPAIR_STEP, 2, 0, 0);
    if (g_pair_reset_deferred) {
      g_pair_reset_deferred = false;
      if (!prepare_pair_reset()) return;
    }
    // 当前手机在线时,在清协议栈 bond/断链前先通知 App 同步清掉本地绑定。
    // 同步中 notify 队列可能满；这里只做最多 100ms 的有界 best-effort，
    // 绝不再走旧 notify_json 最长 5s 的阻塞重试，物理 repair 不能被同步拖住。
    MicbandSf32BleNotifyResult unpaired_result = MICBAND_SF32_BLE_NOTIFY_ERROR;
    for (int attempt = 0; attempt < 10; ++attempt) {
      unpaired_result = try_notify_json("{\"type\":\"unpaired\"}");
      if (unpaired_result != MICBAND_SF32_BLE_NOTIFY_BUSY) break;
      rt_thread_mdelay(10);
    }
    const bool app_notified = unpaired_result == MICBAND_SF32_BLE_NOTIFY_OK;
    micband_diag_event(MICBAND_DIAG_REPAIR_STEP, 3, unpaired_result, 0);
    if (app_notified) rt_thread_mdelay(30);
    micband_diag_event(MICBAND_DIAG_REPAIR_STEP, 4, 0, 0);
    g_bind_rejected_at_ms = 0;
    auth_reset_session();
    /* 只清 App 内配对状态，不再另发显示请求。圆屏保留 worker 已提交的
     * Re-pair；慢屏等令牌与会话均清完后在下方一次性请求设备号。 */
    pair_clear_state_only();
    // 配对存在两层——应用层 pair.token(上面已删)+ BLE 协议栈层
    // bond(SDK 存 NOR flash)。两层一起清,确保换新手机可重新绑定。
    micband_sf32_ble_clear_bonds();
    micband_diag_event(MICBAND_DIAG_REPAIR_STEP, 5, 0, 0);
    micband_sf32_ble_recover_after_pair_reset();
    g_pair_reset_cleanup_started = true;
    micband_diag_event(MICBAND_DIAG_REPAIR_STEP, 6, 0, 0);
#ifdef MICBAND_HW_V2
    /* 先恢复广播，再立即发布最新的可绑定设备号帧。这是强制
     * 高优先级请求：如果充电帧正在物理整刷，它不中断面板时序，
     * 但必须在该帧结束后立即刷出。若 App 在此期间发 pair_begin，快照会
     * 被 6 位码覆盖，下一帧自然呈现最新码，不会被充电采样吞掉。 */
    micband_sf32_display_show_pairable_id();
    rt_kprintf("[micband] recovery: pairable id queued after double-click "
               "(app_notified=%d, token+stack bonds cleared)\n",
               app_notified ? 1 : 0);
#else
    // Start the four-second lifetime only after a matching full frame appears.
    g_recovery_notice_until_ms = 0;
    g_recovery_notice_pending = true;
    rt_kprintf("[micband] recovery: Re-pair by double-click "
               "(app_notified=%d, token+stack bonds cleared)\n",
               app_notified ? 1 : 0);
#endif
  }
#ifndef MICBAND_HW_V2
  poll_recovery_notice(now);
#endif
}

// ============ BLE 认证 v1 结束 ============

void notify_request_result(const char *type, const char *request_id,
                           const char *status) {
  char json[micband_reply::kBufferSize];
  if (micband_reply::format_request_result(
          json, sizeof(json), type, request_id, status)) {
    MicbandSf32BleStatus ble;
    micband_sf32_ble_get_status(&ble);
    if (!ble.connected || ble.conn_generation == 0u) return;
    if (try_notify_json_scoped(json, ble.conn_generation) !=
            MICBAND_SF32_BLE_NOTIFY_OK &&
        !queue_protocol_event_scoped(json, ble.conn_generation, true)) {
      rt_kprintf("[micband] request result queue full type=%.32s\n",
                 type ? type : "?");
    }
  } else {
    rt_kprintf("[micband] request result exceeded ATT payload type=%.32s\n",
               type ? type : "?");
  }
}

bool parse_request_uuid(const char *text, char *request_id, size_t request_id_len) {
  return parse_json_string_after(text, "request_id", request_id, request_id_len) &&
         micband_policy::canonical_uuid(request_id);
}

void finish_skip_replay(const char *text) {
  char next[16];
  if (!control_type_is(text, "ready") || find_token(text, "\"status\"") || find_token(text, "\"fileId\"") ||
      !parse_json_string_after(text, "next", next, sizeof(next)) || strcmp(next, "file_start")) return;
  const CriticalSectionScope critical;
  if (!g_retention.replay_generation || g_retention.replay_generation != g_auth_session_generation ||
      !auth_session_matches_current()) return;
  if (g_retention.count) g_retention.changed = true;
  g_retention.count = 0;
  for (const auto &entry : g_transfer_skips) {
    if (entry.used && !entry.local_failure)
      memcpy(g_retention.names[g_retention.count++], entry.name, sizeof(entry.name));
  }
  g_retention.replay_generation = 0;
}

void handle_transfer_skip_control(const char *text, bool reset) {
  char request_id[37] = {};
  char file_id[64];
  uint64_t size = 0, crc32 = 0;
  const bool id_ok = parse_request_uuid(text, request_id, sizeof(request_id));
  const bool valid = id_ok && (reset ||
      (parse_json_string_after(text, "fileId", file_id, sizeof(file_id)) &&
       parse_uint64_after(text, "size", &size) && size <= 0xffffffffULL &&
       parse_uint64_after(text, "crc32", &crc32) && crc32 <= 0xffffffffULL));
  const char *error = nullptr;
  {
    const CriticalSectionScope critical;
    const bool current = auth_session_matches_current();
    if (!valid || (!current && !micband_auth_serial_trusted())) {
      error = "invalid";
    } else if (reset) {
      if (transfer_skip_reset_host_entries()) g_retention.changed = true;
      g_retention.replay_generation = current ? g_auth_session_generation : 0;
    } else if (g_retention.claimed && !strcmp(g_retention.claimed, file_id)) {
      error = "invalid";  // The recorder already owns this deletion.
    } else if (!transfer_skip_add(file_id, (uint32_t)size, (uint32_t)crc32, false)) {
      error = "full";
    }
    if (error) g_retention.replay_generation = 0;
  }
  notify_request_result("skip_result", id_ok ? request_id : "", error ? error : "ok");
}

bool schedule_storage_operation(const PendingStorageOperation &operation) {
  const rt_base_t level = rt_hw_interrupt_disable();
  if (g_storage_operation.type != STORAGE_OP_NONE ||
      g_storage_operation_in_progress || micband_ota_session_active()) {
    rt_hw_interrupt_enable(level);
    return false;
  }
  memcpy((void *)&g_storage_operation, &operation, sizeof(operation));
  rt_hw_interrupt_enable(level);
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
  return true;
}

bool schedule_night_operation(const PendingNightOperation &prepared) {
  const rt_base_t level = rt_hw_interrupt_disable();
  if (g_night_operation.pending || g_night_operation.in_progress) {
    rt_hw_interrupt_enable(level);
    return false;
  }
  /* Copy a complete local request, then publish pending last. */
  memcpy((void *)&g_night_operation, &prepared, sizeof(prepared));
  g_night_operation.in_progress = false;
  g_night_operation.pending = true;
  rt_hw_interrupt_enable(level);
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
  return true;
}

void handle_storage_info_control(const char *text) {
  char request_id[37];
  if (!parse_request_uuid(text, request_id, sizeof(request_id))) {
    notify_request_result("storage_info_result", "", "invalid");
    return;
  }
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  PendingStorageOperation operation = {};
  operation.type = STORAGE_OP_INFO;
  operation.conn_generation = ble.conn_generation;
  snprintf(operation.request_id, sizeof(operation.request_id), "%s", request_id);
  if (!schedule_storage_operation(operation)) {
    notify_request_result("storage_info_result", request_id, "busy");
  }
}

void handle_storage_clear_control(const char *text) {
  char request_id[37];
  if (!parse_request_uuid(text, request_id, sizeof(request_id))) {
    notify_request_result("storage_clear_result", "", "invalid");
    return;
  }
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  char cached_reply[sizeof(g_last_storage_clear_result)] = {0};
  const rt_base_t cache_level = rt_hw_interrupt_disable();
  if (g_last_storage_clear_generation == ble.conn_generation &&
      strcmp(g_last_storage_clear_request_id, request_id) == 0 &&
      g_last_storage_clear_result[0]) {
    snprintf(cached_reply, sizeof(cached_reply), "%s", g_last_storage_clear_result);
  }
  rt_hw_interrupt_enable(cache_level);
  if (cached_reply[0]) {
    (void)send_or_queue_control_reply(
        cached_reply, ble.conn_generation, true);
    return;
  }
  PendingStorageOperation operation = {};
  operation.type = STORAGE_OP_CLEAR;
  operation.conn_generation = ble.conn_generation;
  snprintf(operation.request_id, sizeof(operation.request_id), "%s", request_id);
  bool confirmed = false;
  parse_json_bool_after(text, "confirm_unsynced", &confirmed);
  uint64_t files = 0, unsynced = 0, bytes = 0;
  if (confirmed) {
    if (!parse_uint64_after(text, "expected_files", &files) ||
        !parse_uint64_after(text, "expected_unsynced", &unsynced) ||
        !parse_uint64_after(text, "expected_bytes", &bytes) ||
        files > 0xffffffffULL || unsynced > 0xffffffffULL) {
      notify_request_result("storage_clear_result", request_id, "invalid");
      return;
    }
    operation.expected_files = (uint32_t)files;
    operation.expected_unsynced = (uint32_t)unsynced;
    operation.expected_bytes = bytes;
  } else {
    /* Deliberately impossible until worker publishes current counts. Clear
     * always requires a fresh triple even when unsynced is zero. */
    operation.expected_files = 0xffffffffu;
    operation.expected_unsynced = 0xffffffffu;
    operation.expected_bytes = UINT64_MAX;
  }
  if (!schedule_storage_operation(operation)) {
    notify_request_result("storage_clear_result", request_id, "busy");
  }
}

void handle_night_shutdown_control(const char *text) {
  char request_id[37] = {0};
  const bool has_request_id = parse_request_uuid(text, request_id, sizeof(request_id));
  const bool request_id_present = strstr(text, "\"request_id\"") != 0;
  if (request_id_present && !has_request_id) {
    notify_request_result("night_shutdown_result", "", "invalid");
    return;
  }
  bool next_enabled = g_night_shutdown_enabled;
  uint16_t next_start = g_night_start_minute;
  uint16_t next_end = g_night_end_minute;
  bool enabled = false;
  uint64_t value = 0;
  if (parse_json_bool_after(text, "enabled", &enabled)) next_enabled = enabled;
  if (parse_uint64_after(text, "start_minute", &value)) {
    if (value >= 1440u) {
      if (has_request_id) notify_request_result("night_shutdown_result", request_id, "invalid");
      return;
    }
    next_start = (uint16_t)value;
  }
  if (parse_uint64_after(text, "end_minute", &value)) {
    if (value >= 1440u) {
      if (has_request_id) notify_request_result("night_shutdown_result", request_id, "invalid");
      return;
    }
    next_end = (uint16_t)value;
  }
  if (next_start == next_end) {
    if (has_request_id) notify_request_result("night_shutdown_result", request_id, "invalid");
    return;
  }
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  PendingNightOperation operation = {};
  operation.conn_generation = ble.conn_generation;
  operation.reply_requested = has_request_id;
  operation.enabled = next_enabled;
  operation.start_minute = next_start;
  operation.end_minute = next_end;
  if (has_request_id) {
    snprintf(operation.request_id, sizeof(operation.request_id), "%s",
             request_id);
  }
  if (!schedule_night_operation(operation) && has_request_id) {
    notify_request_result("night_shutdown_result", request_id, "busy");
  }
}

// The BLE callback only hands off the snapshot. Keep file writes and the RTC
// schedule on the main loop so a tick never sees half of an offset change.
MicbandPhoneZone g_pending_phone_zone = MICBAND_ZONE_UNKNOWN;
volatile bool g_phone_zone_pending = false;

void apply_pending_phone_zone(void) {
  if (!g_phone_zone_pending) return;
  MicbandPhoneZone zone;
  {
    const CriticalSectionScope critical;
    zone = g_pending_phone_zone;
    g_phone_zone_pending = false;
  }
  micband_sf32_sync_phone_zone(&zone);
}

void handle_control_text(const char *text) {
  /* Process a newly-established connection generation before accepting any
   * control command from it. Otherwise pair_begin/auth can create fresh state
   * that the end-of-tick lifecycle poll immediately mistakes for stale state. */
  sync_auth_connection_lifecycle();
  // 认证白名单命令永远放行;强制模式下其余命令(含 epoch 时间同步)须先认证
  if (control_type_is(text, "pair_begin")) {
    handle_pair_begin(text);
    return;
  }
  if (control_type_is(text, "pair_commit")) {
    handle_pair_commit(text);
    return;
  }
  if (control_type_is(text, "pair_cancel")) {
    handle_pair_cancel(text);
    return;
  }
  if (control_type_is(text, "auth_begin")) {
    handle_auth_begin();
    return;
  }
  if (control_type_is(text, "auth")) {
    handle_auth(text);
    if (!g_auth_session_ok) g_retention.replay_generation = 0;
    return;
  }
  /* Capabilities must be discoverable before binding so a new App can choose
   * button confirmation without first attempting the legacy code flow. */
  if (control_type_is(text, "status_request")) {
    send_device_status();
    return;
  }
  if (!auth_session_allowed()) {
    notify_auth_required();
    return;
  }
  if (control_type_is(text, "unpair")) {
    handle_unpair();
    return;
  }
  if (control_type_is(text, "skip_reset")) {
    if (!auth_transfer_allowed()) notify_auth_required();
    else handle_transfer_skip_control(text, true);
    return;
  }
  if (control_type_is(text, "skip_add")) {
    if (!auth_transfer_allowed()) notify_auth_required();
    else handle_transfer_skip_control(text, false);
    return;
  }
  if (control_type_is(text, "record_mark_ack")) {
    if (!auth_transfer_allowed()) return;
    uint64_t start, end;
    if (!parse_uint64_after(text, "start_ts", &start) ||
        !parse_uint64_after(text, "end_ts", &end)) return;
    MicbandSf32BleStatus ble = {};
    micband_sf32_ble_get_status(&ble);
    const rt_base_t level = rt_hw_interrupt_disable();
    if (g_recording_mark_notice.generation == ble.conn_generation &&
        g_recording_mark_notice.start == start && g_recording_mark_notice.end == end) {
      g_recording_mark_notice.acknowledged = true;
    }
    rt_hw_interrupt_enable(level);
    if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    return;
  }
  if (control_type_is(text, "sync_now")) {
    if (!auth_transfer_allowed()) {
      notify_auth_required();
      return;
    }
    PendingSyncNow request = {};
    if (!parse_json_string_after(text, "request_id", request.request_id,
                                 sizeof(request.request_id)) ||
        !micband_policy::canonical_uuid(request.request_id)) return;
    parse_json_bool_after(text, "batch", &request.batch);
    MicbandSf32BleStatus ble = {};
    micband_sf32_ble_get_status(&ble);
    request.generation = ble.conn_generation;
    if (!ble.connected || request.generation == 0) return;
    rt_enter_critical();
    const bool busy = g_pending_sync_now.generation != 0;
    if (!busy) g_pending_sync_now = request;
    rt_exit_critical();
    if (busy) notify_request_result("sync_now_result", request.request_id, "busy");
    else if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    return;
  }
  if (control_type_is(text, "storage_info")) {
    if (!auth_transfer_allowed()) notify_auth_required();
    else handle_storage_info_control(text);
    return;
  }
  if (control_type_is(text, "storage_clear")) {
    if (!auth_transfer_allowed()) notify_auth_required();
    else handle_storage_clear_control(text);
    return;
  }
  if (control_type_is(text, "buzzer_config")) {
    char request_id[37] = {};
    uint8_t value = 0;
    if (!auth_transfer_allowed()) {
      notify_auth_required();
      return;
    }
    if (!parse_request_uuid(text, request_id, sizeof(request_id)) ||
        !micband_buzzer_parse_level(text, &value)) {
      notify_request_result("buzzer_config_result", request_id, "invalid");
      return;
    }
#ifdef MICBAND_HW_V2
    MicbandSf32BleStatus ble;
    micband_sf32_ble_get_status(&ble);
    const rt_base_t lock = rt_hw_interrupt_disable();
    const bool busy = g_buzzer_operation.pending || g_buzzer_operation.in_progress ||
                      !g_recording_ready;
    if (!busy) {
      g_buzzer_operation.conn_generation = ble.conn_generation;
      g_buzzer_operation.level = (uint8_t)value;
      snprintf(g_buzzer_operation.request_id, sizeof(g_buzzer_operation.request_id),
               "%s", request_id);
      g_buzzer_operation.pending = true;
    }
    rt_hw_interrupt_enable(lock);
    if (busy) notify_request_result("buzzer_config_result", request_id, "busy");
    else if (g_pcm_sem) rt_sem_release(g_pcm_sem);
#else
    notify_request_result("buzzer_config_result", request_id, "unsupported");
#endif
    return;
  }
  uint64_t epoch_ms = 0;
  // 改活动时钟前必过 valid_epoch_ms(与 restore/persist 一致)——parse
  // 只要一位数字就接受,epoch_ms:0/越界会污染内存时钟致时间戳与段调度错乱;且
  // parse 是 strstr 子串匹配,壁纸等携 epoch_ms 的命令会顺带改钟,校验挡住脏值。
  const bool zone_update = control_type_is(text, "time_sync");
  const bool ready_ack = find_token(text, "\"status\":\"ready\"");
  // The pump may send END before this callback returns. Require a separate done.
  if (ready_ack && find_token(text, "\"status\":\"done\"")) return;
  const bool clock_allowed = parse_uint64_after(text, "epoch_ms", &epoch_ms) &&
      valid_epoch_ms(epoch_ms) && auth_transfer_allowed();
  const auto apply_clock = [epoch_ms]() {
    micband_sf32_clock_set_epoch_ms(epoch_ms);
    queue_segment_reschedule_after_clock_sync(epoch_ms);
    persist_clock_state(true);
  };
  if (clock_allowed && (zone_update || !ready_ack)) {
    if (zone_update || control_type_is(text, "ready")) {
      MicbandPhoneZone zone = {};
      if (micband_parse_phone_zone(text, (uint32_t)(epoch_ms / 1000u), &zone)) {
        const CriticalSectionScope critical;
        g_pending_phone_zone = zone;
        g_phone_zone_pending = true;
      } else if (zone_update) {
        return;
      }
    }
    // Spaced status fields are not accepted by the compact ACK dispatcher.
    char status[sizeof("ready")];
    if (zone_update || !parse_json_string_after(text, "status", status, sizeof(status)) ||
        strcmp(status, "ready") != 0) {
      apply_clock();
    }
  }
  if (zone_update) return;

  if (control_type_is(text, "wallpaper")) {
    handle_wallpaper_control(text);
    return;
  }

  if (control_type_is(text, "arm_ota") || control_type_is(text, "ota_cancel")) {
    if (!auth_session_matches_current()) {
      notify_auth_required();
      return;
    }
    char request_id[37] = {};
    const bool modern = strstr(text, "\"request_id\"") != 0;
    if (modern && !parse_request_uuid(text, request_id, sizeof(request_id))) {
      notify_request_result("ota_result", "", "invalid");
      return;
    }
    if (control_type_is(text, "ota_cancel")) {
      // Once package preparation writes the boot/install flag, cancellation
      // cannot promise to undo installation; App must wait for version readback.
      const rt_base_t cancel_lock = rt_hw_interrupt_disable();
      if (micband_dfu_install_task_active() == 2) {
        rt_hw_interrupt_enable(cancel_lock);
        if (modern) notify_request_result("ota_result", request_id, "busy");
        return;
      }
      micband_ota_transfer_finish(0);
      rt_hw_interrupt_enable(cancel_lock);
      micband_ota_abort_install();
      if (modern) notify_request_result("ota_result", request_id, "cancelled");
      return;
    }
    micband_ota::Package package = {};
    if (modern && (!micband_ota::parse_u32(text, "file_len", &package.length) ||
                   !micband_ota::parse_u32(text, "packet_count", &package.packets) ||
                   !micband_ota::parse_u32(text, "crc32", &package.crc) ||
                   !micband_ota::valid_package(package))) {
      notify_request_result("ota_result", request_id, "invalid");
      return;
    }
    if (micband_dfu_session_hooks_version() != 1 || micband_dfu_transport_hooks_version() != 1) {
      if (modern) notify_request_result("ota_result", request_id, "unsupported");
      return;
    }
    const rt_base_t lock = rt_hw_interrupt_disable();
    const micband_ota::Peer peer = ota_current_peer();
    const bool accepted = !micband_dfu_install_task_active() &&
        g_ota_seal_state == OTA_SEAL_IDLE &&
        g_storage_operation.type == STORAGE_OP_NONE && !g_storage_operation_in_progress &&
        !g_storage_resume_retry_pending &&
        micband_ota::arm(&g_ota_session, peer, package,
                                          auth_session_matches_current(),
                                          !modern, micband_sf32_millis());
    rt_hw_interrupt_enable(lock);
    if (modern) notify_request_result("ota_result", request_id, accepted ? "armed" : "busy");
    rt_kprintf("[micband] OTA arm %s mode=%s\n", accepted ? "accepted" : "rejected",
               modern ? "bounded-session" : "legacy-5min");
    return;
  }

  // 传输相关的 ack 与传输泵同门:开放态放行的是配对握手,不含数据面。
  // 只掐泵不掐 ack 会留下"泵不发但 ack 照收"的半开状态,状态机两侧对不齐。
  if (
    !auth_transfer_allowed() &&
    (ready_ack || find_token(text, "\"status\":\"chunk\"") ||
     find_token(text, "\"status\":\"done\"") || find_token(text, "\"status\":\"retry\""))
  ) {
    rt_kprintf("[micband] transfer ack rejected: session not authenticated\n");
    return;
  }

  if (ready_ack) {
    uint64_t offset = 0;
    const bool has_offset = parse_uint64_after(text, "offset", &offset);
    // Publish the prefix before clock I/O or waking the recorder, which may retire this file.
    rt_enter_critical();
    const bool matched = control_file_id_matches_current(text);
    const bool accepted = matched && has_offset && !g_transfer_start_ack_seen &&
                          offset <= g_transfer_state.segment.data_bytes;
    if (accepted) {
      g_transfer_ack_offset = static_cast<uint32_t>(offset);
      g_transfer_start_ack_seen = true;
    }
    rt_exit_critical();
    if (!matched) {
      rt_kprintf("[micband] ignored stale ready ack %s\n", text);
    } else if (accepted) {
      // Rescheduling already wakes the recorder.
      if (clock_allowed) apply_clock();
      else if (g_pcm_sem) rt_sem_release(g_pcm_sem);
      rt_kprintf("[micband] host file ready offset=%lu\n", (unsigned long)offset);
    }
  } else if (find_token(text, "\"status\":\"chunk\"")) {
    uint64_t offset = 0;
    if (!control_file_id_matches_current(text)) {
      rt_kprintf("[micband] ignored stale chunk ack %s\n", text);
    } else if (parse_uint64_after(text, "offset", &offset) &&
        g_transfer_start_ack_seen && offset <= g_transfer_state.segment.data_bytes &&
        offset > static_cast<uint64_t>(g_transfer_ack_offset)) {
      const bool stalled = transfer_window_full();
      g_transfer_ack_offset = static_cast<uint32_t>(offset);
      if (stalled && g_pcm_sem) rt_sem_release(g_pcm_sem);
    }
  } else if (find_token(text, "\"status\":\"retry\"")) {
    uint64_t offset = 0;
    if (!control_file_id_matches_current(text)) {
      rt_kprintf("[micband] ignored stale retry ack %s\n", text);
    } else if (parse_uint64_after(text, "offset", &offset)) {
      // 只置标志,seek/改状态交给 worker(不在 BLE 回调线程碰文件句柄)
      g_transfer_retry_offset =
          offset > 0xffffffffULL ? 0xffffffffUL : static_cast<uint32_t>(offset);
      g_transfer_retry_requested = true;
      if (g_pcm_sem) rt_sem_release(g_pcm_sem);  // 唤醒 worker 尽快消费
    }
  } else if (find_token(text, "\"status\":\"error\"")) {
    if (control_file_id_matches_current(text) || control_file_id_matches_last(text)) {
      rt_kprintf("[micband] host transfer error %s\n", text);
      // 只置标志,close/清状态交给 worker(不在 BLE 回调线程 close 句柄)
      g_transfer_abort_requested = true;
      if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    } else {
      rt_kprintf("[micband] ignored stale error ack %s\n", text);
    }
  }

  if (find_token(text, "\"status\":\"done\"")) {
    // Keep the worker from retiring the identity between the match and publication.
    // Only publish_pending_ack masks interrupts, never the JSON scan.
    rt_enter_critical();
    const bool matched = control_file_id_matches_last(text);
    bool published = false;
    if (matched) {
      PendingAckPersist prepared = {};
      memcpy(prepared.name, g_last_transfer_name, sizeof(prepared.name));
      prepared.size = g_last_transfer_size;
      prepared.crc32 = g_last_transfer_crc32;
      published = publish_pending_ack(prepared);
      if (published) g_last_transfer_done_wait_ms = 0;
    }
    rt_exit_critical();
    if (published && g_pcm_sem) rt_sem_release(g_pcm_sem);
    if (!matched) {
      rt_kprintf("[micband] ignored stale done ack %s\n", text);
    }
  } else if (find_token(text, "\"type\":\"idea_toggle\"")) {
    rt_kprintf("[micband] idea toggle requested via control\n");
    idea_click_handler();
  } else if (find_token(text, "\"type\":\"idea_config\"")) {
    // Old apps may still replay a saved timeout on reconnect.
    rt_kprintf("[micband] legacy idea timeout ignored for manual marks\n");
  } else if (find_token(text, "\"type\":\"vad_config\"")) {
    // VAD 门控 kill-switch:App 下发 enabled=0 回退全录(次个 vad_gate_feed
    // 即放行 pre-roll 存货并恒开门);enabled=1 恢复门控(从"录音中"态起步)
    uint64_t enabled = 1;
    if (parse_json_u64_value(text, "enabled", &enabled)) {
      g_vad_gate_enabled = enabled != 0;
      persist_vad_config();
      rt_kprintf("[micband] vad gate %s via control\n",
                 g_vad_gate_enabled ? "enabled" : "disabled");
    }
  } else if (find_token(text, "\"type\":\"power_ledger\"")) {
    power_ledger_print("snapshot", micband_sf32_millis());
  } else if (find_token(text, "\"type\":\"ns_gate\"")) {
    uint64_t enabled = 1;
    parse_json_u64_value(text, "enabled", &enabled);
    micband_sf32_audio_set_ns_gate(enabled != 0);
  } else if (find_token(text, "\"type\":\"pm\"")) {
#ifdef RT_USING_PM
    uint64_t enabled = 0;
    parse_json_u64_value(text, "enabled", &enabled);
    const bool want = enabled != 0;
    if (want != g_pm_experiment_on) {
      g_pm_experiment_on = want;
      if (want) rt_pm_release(PM_SLEEP_MODE_NONE);
      else rt_pm_request(PM_SLEEP_MODE_NONE);
    }
    rt_kprintf("[micband] pm experiment %s (light-sleep %s)\n",
               g_pm_experiment_on ? "ON" : "OFF",
               g_pm_experiment_on ? "allowed" : "pinned awake");
#else
    rt_kprintf("[micband] pm experiment unavailable (RT_USING_PM off)\n");
#endif
  } else if (find_token(text, "\"type\":\"night_shutdown\"")) {
    handle_night_shutdown_control(text);
  } else if (find_token(text, "\"type\":\"drill_night\"")) {
    uint64_t delay_s = 0;
    parse_json_u64_value(text, "delay_s", &delay_s);
    if (delay_s > 600) delay_s = 600;
    g_night_drill_at_ms =
        rt_tick_get_millisecond() + (uint32_t)delay_s * 1000u + 1u;
    rt_kprintf("[micband] NIGHT DRILL armed (shutdown in %lus, rewake 120s)\n",
               (unsigned long)delay_s);
  } else if (find_token(text, "\"type\":\"rtc_test\"")) {
    uint64_t sec = 30;
    parse_json_u64_value(text, "sec", &sec);
    micband_sf32_rtc_selftest((uint32_t)sec);
  } else if (find_token(text, "\"type\":\"dwfi\"")) {
    uint64_t enabled = 1;
    parse_json_u64_value(text, "enabled", &enabled);
    micband_sf32_idle_deep_wfi_enable(enabled != 0);
  } else if (find_token(text, "\"type\":\"audpll\"")) {
    uint64_t enabled = 0;
    parse_json_u64_value(text, "enabled", &enabled);
    micband_sf32_audio_pll_keep(enabled != 0);
  } else if (find_token(text, "\"type\":\"lcpu_probe\"")) {
    uint64_t enabled = 0;
    parse_json_u64_value(text, "enabled", &enabled);
    g_lcpu_probe_enabled = enabled != 0;
    rt_kprintf("[micband] lcpu probe %s\n", g_lcpu_probe_enabled ? "on" : "off");
  } else if (find_token(text, "\"type\":\"mic2\"")) {
    uint64_t enabled = 0;
    parse_json_u64_value(text, "enabled", &enabled);
    micband_sf32_audio_adc2_keep(enabled != 0);
  } else if (find_token(text, "\"type\":\"dvfs\"")) {
    uint64_t enabled = 1;
    parse_json_u64_value(text, "enabled", &enabled);
    micband_sf32_dvfs_enable(enabled != 0);
  } else if (find_token(text, "\"type\":\"vad1_gate\"")) {
    uint64_t enabled = 1;
    parse_json_u64_value(text, "enabled", &enabled);
    g_vad1_energy_gate = enabled != 0;
    rt_kprintf("[micband] vad1 energy gate %s\n", g_vad1_energy_gate ? "on" : "off");
  } else if (find_token(text, "\"type\":\"sniff\"")) {
    uint64_t enabled = 1;
    parse_json_u64_value(text, "enabled", &enabled);
    g_sniff_enabled = enabled != 0;
    rt_kprintf("[micband] sniff %s\n", g_sniff_enabled ? "enabled" : "disabled");
  } else if (find_token(text, "\"type\":\"sd_gate\"")) {
    uint64_t off = 0;
    parse_json_u64_value(text, "off", &off);
    if (off != 0 && !g_sd_rail_off) {
      g_sd_rail_off = true;
      micband_sf32_audio_pause();
      rt_kprintf("[micband] sd_gate: audio paused, rail going down in 2s "
                 "(worker flush window)\n");
      rt_thread_mdelay(2000);
      micband_sf32_storage_rail(false);
    } else if (off == 0 && g_sd_rail_off) {
      micband_sf32_storage_rail(true);
      if (capture_allowed() && g_recording_ready) micband_sf32_audio_resume();
      g_sd_rail_off = false;
      rt_kprintf("[micband] sd_gate: rail restored; REBOOT (long-press 6s) to remount\n");
    }
  } else if (find_token(text, "\"type\":\"drift_check\"")) {
    rt_kprintf("[micband] clock drift %ldms (tick-vs-RTC; |x|<1500 is noise)\n",
               (long)micband_sf32_clock_drift_ms());
  } else if (find_token(text, "\"type\":\"drill_low_battery\"")) {
    uint64_t mv = 3300;
    parse_json_u64_value(text, "mv", &mv);
    g_batt_drill_mv = (uint16_t)(mv <= 5000 ? mv : 0);
    rt_kprintf("[micband] LOW-BATT DRILL %s (fake vbat=%umV, threshold=%umV)\n",
               g_batt_drill_mv ? "ARMED" : "cancelled",
               (unsigned)g_batt_drill_mv,
               (unsigned)MICBAND_LOW_BATT_SHUTDOWN_MV);
  } else if (find_token(text, "\"type\":\"ready\"")) {
    finish_skip_replay(text);
    bool recording_marks_supported = false;
    if (auth_transfer_allowed() &&
        parse_json_bool_after(text, "recording_marks", &recording_marks_supported) &&
        recording_marks_supported) {
      MicbandSf32BleStatus ble = {};
      micband_sf32_ble_get_status(&ble);
      g_recording_mark_peer = ble.conn_generation;
    }
    // Legacy peers use this same request for manual sync and automatic discovery.
    // Permit one idle retry per connection, never refresh a live file's budget.
    if (auth_transfer_allowed() && !g_transfer_requested && !g_transfer_state.active &&
        !g_last_transfer_name[0] && find_token(text, "\"next\":\"file_start\"")) {
      g_legacy_retry_requested = true;
    }
    rt_kprintf("[micband] host ready; requesting pending transfer\n");
    send_device_status();
    request_transfer();
  }
  // "status":"ready" 已在上方首链处理(ready ack),此处不再重复匹配打日志
}

// Commands arrive on the BLE thread. Only the main thread changes clocks.
// Status probes and chunk acknowledgements must not extend an idle window.
volatile bool g_ble_interaction_seen = false;

bool interactive_control(const char *text) {
  char type[24];
  if (!parse_json_string_after(text, "type", type, sizeof(type))) return false;
  static const char *const actions[] = {
      "auth_begin", "auth", "pair_begin", "pair_commit", "pair_cancel", "sync_now", "ready",
      "wallpaper", "arm_ota", "storage_clear", "buzzer_config"};
  for (const char *action : actions) if (strcmp(type, action) == 0) return true;
  return false;
}

void on_control(const uint8_t *data, size_t len, void *user) {
  (void)user;
  if (is_wallpaper_image_frame(data, len)) {
    if (!auth_session_allowed()) {
      notify_auth_required();
      return;
    }
    g_ble_interaction_seen = true;
    handle_wallpaper_image_control(data, len);
    return;
  }
  char text[256];
  const size_t copy_len = len < sizeof(text) - 1 ? len : sizeof(text) - 1;
  memcpy(text, data, copy_len);
  text[copy_len] = 0;
  if (interactive_control(text)) g_ble_interaction_seen = true;
  handle_control_text(text);
}

void on_pcm(const int16_t *samples, size_t count, void *user) {
  (void)user;
  if (samples && capture_allowed() && g_recording_ready && !g_capture_paused) {
    uint32_t capture_tick_ms;
    const uint64_t capture_epoch_ms = micband_sf32_clock_sample_ms(&capture_tick_ms);
    for (size_t i = 0; i < count; i += 1) {
      pcm_ring_push_sample(samples[i]);
    }
    pcm_ring_update_time_anchor(capture_epoch_ms, capture_tick_ms);
  }
  if (g_pcm_sem) rt_sem_release(g_pcm_sem);
}

bool start_recording_pipeline(void) {
  if (g_recorder_running) return true;
  if (!micband_sf32_storage_mount(kStorageRoot)) {
    rt_kprintf("[micband] storage mount pending\n");
    return false;
  }
  g_storage_ready = true;
  micband_diag_start();
  // 绑定令牌就绪即加载:强制模式从启动确定生效,不留懒加载时序窗
  const bool auth_was_checked = g_auth_token_checked;
  auth_load_token();
  /* 正常路径会在首帧前预载令牌；若当时存储暂不可用、到这里才首次加载，
   * 未绑定设备必须主动把早先的 Waiting 纠正为设备号。已预载时不重复
   * request，避免墨水屏为同一帧再刷一次。 */
  if (!auth_was_checked && g_auth_token_checked && !g_auth_token_fault && !g_auth_token_valid) {
    micband_sf32_display_show_pairable_id();
  }
  if (!micband_sf32_storage_exists(kStorageSchemaMarker)) {
    rt_kprintf("[micband] initializing opus storage schema marker\n");
    micband_sf32_storage_write_text(kStorageSchemaMarker, "opus24\n");
  }
  restore_clock_from_storage();

  if (!g_pcm_sem) {
    g_pcm_sem = rt_sem_create("mbrpcm", 0, RT_IPC_FLAG_FIFO);
    if (!g_pcm_sem) {
      rt_kprintf("[micband] pcm sem create failed\n");
      return false;
    }
  }
  // VAD 门控初始化:配置恢复(kill-switch 持久化)+ 引擎创建(失败 fail-open 全录)
  restore_vad_config();
  restore_night_config(); /* 夜间自动关机开关(默认开) */
#ifdef MICBAND_HW_V2
  restore_buzzer_config();
#endif
#ifdef RT_USING_PM
  /* light-sleep 支持:PM 已编入但默认保持不睡,由 mbctl pm 开关控制;
   * 钉子是 RAM 态,重启自动恢复。 */
  rt_pm_request(PM_SLEEP_MODE_NONE);
  rt_kprintf("[micband] pm framework in, light-sleep pinned OFF (mbctl pm to A/B)\n");
#else
  /* PM 回退(弄坏 RTC 定时唤醒且收益为零),改挂裸 WFI 空闲钩子止住
   * 空闲忙等——对 RTC/休眠/录音透明,是当前无争议的省电底线。 */
  micband_sf32_idle_wfi_setup();
#endif
  // The worker also owns storage, sync, OTA and settings while unbound.
  g_recorder_running = true;
  if (!g_recorder_thread) {
    g_recorder_thread = rt_thread_create("mbrec",
                                         micband_recorder_worker,
                                         0,
                                         kRecorderWorkerStack,
                                         kRecorderWorkerPriority,
                                         kRecorderWorkerTick);
    if (!g_recorder_thread) {
      g_recorder_running = false;
      rt_kprintf("[micband] recorder thread create failed\n");
      return false;
    }
    if (rt_thread_startup(g_recorder_thread) != RT_EOK) {
      rt_thread_delete(g_recorder_thread);
      g_recorder_thread = RT_NULL;
      g_recorder_running = false;
      return false;
    }
  }
  return true;
}

// Only mbrec may seal files or discard input. Even a rapid re-pair must cross
// this boundary before the new stream can be opened.
static void capture_session_close() {
  // Do not recycle input storage while an old callback could still be running.
  if (!micband_sf32_audio_stop()) return;
  idea_cancel_pending_for_shutdown();
  if (g_recording_mark_open) idea_close("unpair");
  // Seal already accepted audio, never promote pending VAD decisions on unpair.
  vad_gate_close();
  if (g_segment.open && !close_segment()) {
    rt_kprintf("[micband] unpair: incomplete segment retained for recovery\n");
  }
  if (g_vad_inst) {
    WebRtcVad_Free(g_vad_inst);
    g_vad_inst = RT_NULL;
  }
  g_vad2_ready = false;
  if (g_vad2_thread) {
    g_vad2_reset_pending = true;
    rt_sem_release(g_vad2_sem);
  } else {
    micband_vad2_reset();
  }
  g_vad2_confirm_count = g_vad2_confirm_head = g_vad2_confirm_mark = 0;
  g_vad2_backfill_active = false;
  g_vad_frame_fill = g_vad_open_history = g_vad1_quiet_run = 0;
  g_vad_hpf_prev_in = g_vad_hpf_prev_out = 0;
  g_pcm_ring_count = g_pcm_ring_read = g_pcm_ring_write = 0;
  g_pcm_ring_first_sample_index = g_pcm_total_input_samples;
  g_pcm_time_anchor_sample = g_pcm_time_anchor_epoch_ms = 0;
  g_pcm_anchor_tick_ms = 0;
  g_resume_anchor_pending = false;
  memset(g_prior_anchors, 0, sizeof(g_prior_anchors));
  g_prior_head = 0;
  g_clock_step_sample = 0;
  g_silence_from_ms = g_last_seen_slot_ms = 0;
  g_sniff_paused = false;
  g_listen_tier = 0;
  g_storage_resume_retry_pending = false;
  g_ota_capture_paused = false;
  g_capture_paused = false;
  g_capture_cleanup_pending = false;
  update_display_recording_status(true);
}

static void capture_session_tick() {
  static uint32_t retry_at_ms;
  if (g_capture_cleanup_pending) {
    capture_session_close();
    retry_at_ms = 0;
  }
  if (g_recording_ready || !micband_sf32_capture_allowed() || g_vad2_reset_pending ||
      g_ota_seal_state != OTA_SEAL_IDLE || g_storage_operation_in_progress || g_sd_rail_off) return;
  const uint32_t now = micband_sf32_millis();
  if (retry_at_ms && static_cast<int32_t>(now - retry_at_ms) < 0) return;
  vad_setup();
  g_vad2_ready = micband_vad2_setup();
  if (g_vad2_ready && !g_vad2_thread) {
    if (!g_vad2_sem) g_vad2_sem = rt_sem_create("mbv2", 0, RT_IPC_FLAG_FIFO);
    if (g_vad2_sem) {
      g_vad2_thread = rt_thread_create("mbvad2",
                                       micband_vad2_worker,
                                       0,
                                       kVad2WorkerStack,
                                       kVad2WorkerPriority,
                                       kRecorderWorkerTick);
    }
    if (g_vad2_thread && rt_thread_startup(g_vad2_thread) == RT_EOK) {
      rt_kprintf("[micband] vad2 worker started (async, prio %lu)\n",
                 (unsigned long)kVad2WorkerPriority);
    } else {
      rt_kprintf("[micband] vad2 worker create failed; vad2 disabled\n");
      if (g_vad2_thread) rt_thread_delete(g_vad2_thread);
      g_vad2_thread = RT_NULL;
      g_vad2_ready = false;
    }
  }
  if (!micband_sf32_capture_allowed()) return;
  if (!micband_sf32_audio_start(micband::kSampleRate, 1, on_pcm, 0)) {
    retry_at_ms = now + kRecordingInitRetryMs;
    return;
  }
  retry_at_ms = 0;
  {
    const CriticalSectionScope critical;
    if (capture_allowed() && !g_capture_stopping && !g_shutdown_requested) {
      g_dvfs_want_high_asap = true;
      g_recording_ready = true;
    }
  }
  if (!g_recording_ready) {
    micband_sf32_audio_stop();
    return;
  }
  rt_kprintf("[micband] recording pipeline ready\n");
  update_display_recording_status(true);
}

void micband_recording_init_worker(void *parameter) {
  (void)parameter;
  rt_kprintf("[micband] fw " MICBAND_FW_VERSION " (built " __DATE__ " " __TIME__ ")\n");
  while (!g_recorder_running) {
    if (start_recording_pipeline()) break;
    rt_thread_mdelay(kRecordingInitRetryMs);
  }
}

// 应用存活哨兵线程:见 kAppStallResetMs 处的注释。硬件看门狗由 idle 钩子喂狗,
// 应用卡死但 idle 仍在运行时不会触发;此处独立计时,超时主动复位,
// 不修改硬件看门狗的喂狗逻辑。
void micband_app_watchdog_worker(void *parameter) {
  (void)parameter;
  while (true) {
    rt_thread_mdelay(kAppStallCheckMs);
    /* 方屏关机要先等正在进行的墨水屏波形，再完成最终白帧和 POF；两帧的
     * 合法总耗时可能超过 120s。此时系统正在有序关机，不是主循环卡死，
     * 绝不能由存活哨兵在 BUSY 中途复位并留下半帧/黑屏。 */
    if (micband_sf32_power_orderly_shutdown_in_progress()) continue;
    const uint32_t beat = g_app_heartbeat_ms;
    if (beat == 0) continue;  // 主循环还没起(如开机充电保持期最长 20 分钟),不布防
    const uint32_t stalled_ms = micband_sf32_millis() - beat;
    if (stalled_ms < kAppStallResetMs) continue;
    rt_kprintf("[micband] !!! app tick stalled %lums (>%lums), forcing reset !!!\n",
               (unsigned long)stalled_ms,
               (unsigned long)kAppStallResetMs);
    rt_thread_mdelay(50);  // 让日志出串口
    drv_reboot();
  }
}

// 充电器"不能排除在位"。charger_init 失败时 g_chg_ready 为假,
// vbus_present 只能返回 false —— 那是"不知道",不是"没插电"。而开机门在这
// 两种情况下的动作**完全相反**(继续充电保持 vs 立刻 hibernate),所以必须区分。
// 不确定时按"可能插着"处理:代价是最多多保持 kLowBattBootHoldMaxMs 且几乎零负载;
// 反过来误判成"没插电"的代价是——插着充电器却立刻 hibernate,外观与设备损坏无异,
// 而且 charge_poll 也被 !g_chg_ready 吞掉,连一行诊断都没有。
bool charger_maybe_present(void) {
  return !micband_sf32_power_charger_ready() || micband_sf32_power_vbus_present();
}

// "没插电,睡下等充电器"的统一出口。v1 纯 hibernate 即可——PMU 的 VBUS 插入
// 边沿会把它唤醒;v2 芯片 VBUS 悬空没有这条路(状态脚 PA05/06 又非 AON 脚),
// V2 通过 RTC 周期检查插电状态. 电压过低可停止轮询, 检测到插电后仍需通过开机检查.
// 注意:开机门的电源异常守卫不走本出口,它必须保持纯 hibernate。
static void hibernate_awaiting_charger(void) {
#ifdef MICBAND_HW_V2
  const uint32_t wake_ms = micband_sf32_power_v2_plug_poll_ms();
  if (!micband_sf32_power_v2_plug_poll_marker_store(wake_ms)) {
    rt_kprintf("[micband] plug-poll marker unavailable; next wake will fail open\n");
  }
  micband_sf32_power_shutdown_rewake(wake_ms);
#else
  micband_sf32_power_shutdown();
#endif
}

// 低压开机门槛:深放电池在预充阶段扛不住整机启动电流(BLE/录音峰值会把
// 电压拉垮成复位循环)。低于门槛时:没插电直接回 hibernate;插着电就只
// 充电等电压恢复,再继续正常启动。
void low_battery_boot_gate(void) {
  MicbandSf32BatteryStatus batt;
  // 首读失败处理:深放电时 read_battery 可能因电压越界返回 false,
  // 此时放行全量启动会导致电压塌陷和复位循环。改为有界重试;
  // 仍读不到时按保守策略:插着电进入保持,没插电休眠。
  bool have_reading = false;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (micband_sf32_power_read_battery(&batt) && batt.available) {
      have_reading = true;
      break;
    }
    rt_thread_mdelay(100);
  }
  if (!have_reading) {
    if (!charger_maybe_present()) {
      rt_kprintf("[micband] battery unreadable and no charger, hibernate (avoid brownout loop)\n");
      hibernate_awaiting_charger();
    }
    rt_kprintf("[micband] battery unreadable, charging hold (assume deeply discharged)\n");
  } else if (batt.millivolt >= kLowBattBootMinMv) {
    return;
  } else if (!charger_maybe_present()) {
    rt_kprintf("[micband] battery %umV below boot floor, no charger, hibernate\n",
               batt.millivolt);
    hibernate_awaiting_charger();
  } else {
    rt_kprintf("[micband] battery %umV low, charging hold until %umV\n",
               batt.millivolt, kLowBattBootResumeMv);
  }

  // 保持期加绝对上限,避免 ADC 异常时永久黑屏等待;
  // 超时后照常启动,运行期 poll_low_battery 会继续检查电压。
  const uint32_t hold_started_ms = micband_sf32_millis();
  /* 电源异常守卫用的基线电压:进门时读到的电压;读不到记 0,超时分流
   * 按"未知"保守走 RTC 重醒路径。 */
  const uint16_t hold_start_mv = have_reading ? batt.millivolt : 0;
  uint32_t last_report_ms = hold_started_ms;
  while (true) {
    rt_thread_mdelay(5000);
    micband_sf32_power_charge_poll();  // 保持期同样输出充电诊断(定性涓流/快充)
    const uint32_t now = micband_sf32_millis();
    if (now - hold_started_ms >= kLowBattBootHoldMaxMs) {
      const bool up = micband_sf32_power_read_battery(&batt) && batt.available &&
                      batt.millivolt >= kLowBattBootMinMv;
      if (up) {
        // 超时但已回到软关机线以上:照常启动(此时 poll_low_battery 不会立刻开火)
        rt_kprintf("[micband] charging hold timeout (%lus) at %umV, continue boot\n",
                   (unsigned long)((now - hold_started_ms) / 1000),
                   batt.millivolt);
        break;
      }
      // 零负载充电到 kLowBattBootHoldMaxMs 仍未达到软关机线,说明充电未生效。
      // 直接全量启动会拉垮电压并形成复位/开机循环,因此改为 hibernate;
      // 加 RTC 定时重醒:每次醒来重走本门,电压够即自动开机;仍不够则再保持/再休眠。
      /* 异常供电守卫:串口供电等弱电源可能让 charger_maybe_present 恒真
       * 却无法实际充电,形成"保持→超时→休眠→重醒"循环并持续净放电。
       * 判据:正常充电器从软关机线以下充 20min 至少抬升几十 mV;
       * 若基线可知且电压涨幅 ≤+20mV,进入不设 RTC 的休眠。
       * 两板都可按键唤醒,仅 V1 可由插电边沿唤醒;基线未知时保留 RTC 复查。 */
      const bool charger_ineffective =
          hold_start_mv > 0 && batt.available && batt.millivolt <= hold_start_mv + 20;
      if (charger_ineffective) {
        rt_kprintf("[micband] !!! charging hold timeout %lus, vbat %umV -> %umV (no rise); "
                   "charger ineffective, plain hibernate (no rtc rewake) !!!\n",
                   (unsigned long)((now - hold_started_ms) / 1000),
                   hold_start_mv,
                   batt.millivolt);
        micband_sf32_power_shutdown();
      }
      rt_kprintf("[micband] !!! charging hold timeout %lus but vbat=%umV still below %umV; "
                 "hibernate + rtc rewake to recheck !!!\n",
                 (unsigned long)((now - hold_started_ms) / 1000),
                 batt.available ? batt.millivolt : 0,
                 kLowBattBootMinMv);
#ifdef MICBAND_HW_V2
      if (!micband_sf32_power_v2_plug_poll_marker_store(kChargeRewakeMs)) {
        rt_kprintf("[micband] plug-poll marker unavailable; next wake will fail open\n");
      }
#endif
      micband_sf32_power_shutdown_rewake(kChargeRewakeMs);
    }
    const bool ok = micband_sf32_power_read_battery(&batt) && batt.available;
    // 越过点屏安全线就立刻亮屏(幂等),让屏幕在保持期显示"在充电";
    // 安全线以下保持全黑,把电流全给充电、也避免点屏把深放电压拉垮。
    if (ok && batt.millivolt >= kDisplaySafeMv) {
      // 亮了就带充电角标,屏幕可显示"在充、充到哪",而不是只有壁纸
      /* 低电恢复也必须先确定绑定态再点方屏；否则这里先画一遍默认连接态，
       * 退出充电门后 auth_load_token 又会排第二张 EPD 全刷。 */
      const bool display_prepared = prepare_boot_display_auth_state();
      /* 保持期每 5s 都可能跨过一次拔线边沿，不能因“这是充电门”就把显示
       * 永久写死为 true。用这一刻已消抖的 VBUS 真值；若启动完成前拔线，
       * 已经运行的显示线程会立即收到一次清 CHG/FULL 的最新快照。 */
      const bool display_vbus = micband_sf32_power_vbus_present();
      micband_sf32_display_set_charging(
          display_vbus,
          batt.percent,
          display_vbus && micband_sf32_power_charge_full());
      /* 先把充电快照装入显示状态，再启动方屏渲染线程。旧顺序会先刷一帧
       * 普通壁纸，随后 charging setter 再强制整刷一帧；两轮慢刷连起来看
       * 就像设备一直闪屏。setter 在显示 mutex 创建前可安全预置。 */
      if (display_prepared) start_prepared_boot_display();
    }
    if (ok && batt.millivolt >= kLowBattBootResumeMv) break;
    if (!charger_maybe_present()) {
      if (!ok || batt.millivolt < kLowBattBootMinMv) {
        rt_kprintf("[micband] charger removed at %umV, hibernate\n", ok ? batt.millivolt : 0);
        hibernate_awaiting_charger();
      }
      break;  // 已回到可开机区间,拔线也继续启动
    }
    if (now - last_report_ms >= 30000) {  // 每 30s 一行进度,便于串口判断是否在爬
      last_report_ms = now;
      rt_kprintf("[micband] charging hold %lus vbat=%umV target=%umV hw=%s\n",
                 (unsigned long)((now - hold_started_ms) / 1000),
                 ok ? batt.millivolt : 0,
                 kLowBattBootResumeMv,
                 micband_sf32_power_charge_hw_state_name(micband_sf32_power_charge_hw_state()));
    }
  }
  g_boot_hold_s = (micband_sf32_millis() - hold_started_ms) / 1000;
  rt_kprintf("[micband] battery %umV recovered after %lus hold, continue boot\n",
             batt.millivolt,
             (unsigned long)g_boot_hold_s);
}

// 充电/电量状态源:v2 的 GPIO 状态已在 charger_v2 连续稳定 1.5s 后提交;
// JDI 仍按硬件充电状态读取。充电时每 30s、未充电时每 60s 采样,插拔边沿
// 始终立即处理。App 上报保持 1500ms 状态;V2 角标另取同组 GPIO 的 250ms UI 状态。
void poll_charging_chip(void) {
  static uint32_t s_last_ms = 0;
  static bool s_initialized = false;
  static bool s_last_vbus = false;
  static uint8_t s_last_pct = 0xFF;
  static bool s_last_full = false;
  const bool vbus = micband_sf32_power_vbus_present();
  /* 电池状态保持纯中断；充电/JDI 活动期间补一条 PA34 实脚兜底，
   * 防止首次 DOWN 中断丢失后单击与双击一起永久无响应。 */
  micband_sf32_power_key_set_charging(vbus);
  const uint32_t now = micband_sf32_millis();
#ifdef MICBAND_HW_V2
  /* Consume UI edges before the 30/60s ADC early return. This state is separate
   * from s_last_vbus/full, which remain the 1500ms App/reporting truth. */
  static bool s_ui_initialized = false;
  static bool s_ui_vbus = false;
  static bool s_ui_full = false;
  bool ui_vbus = false;
  bool ui_full = false;
  bool ui_valid = micband_sf32_power_charge_ui_snapshot(&ui_vbus, &ui_full);
  if (!s_ui_initialized && !ui_valid) {
    /* First boot, including the low-battery gate that may already have started
     * the display: preserve the old trusted 1500ms initial snapshot. Subsequent
     * invalid/stale UI samples must NOT fall back and undo a faster edge. */
    ui_vbus = vbus;
    ui_full = vbus && micband_sf32_power_charge_full();
    ui_valid = true;
  }
  if (ui_valid) {
    /* Once FULL was shown, charging/recharge keeps FULL until a debounced idle
     * UI edge. App full reports below continue to expose the actual IC state. */
    ui_full = ui_vbus && (ui_full || (s_ui_initialized && s_ui_vbus && s_ui_full));
    if (!s_ui_initialized || ui_vbus != s_ui_vbus || ui_full != s_ui_full) {
      micband_sf32_display_set_charging(
          ui_vbus, s_last_pct == 0xFF ? 0 : s_last_pct, ui_full);
      s_ui_initialized = true;
      s_ui_vbus = ui_vbus;
      s_ui_full = ui_full;
    }
  }
#endif
  const bool edge = s_initialized && vbus != s_last_vbus;
  /* 每轮先检查满电状态变化, 有变化时立即采样, 无需等待下个 30s 周期. */
  const bool full_probe = vbus && micband_sf32_power_charge_full();
  const bool full_edge = s_initialized && full_probe != s_last_full;
  const uint32_t sample_interval_ms = vbus ? 30u * 1000u : 60u * 1000u;
  if (s_initialized && !edge && !full_edge && s_last_ms != 0 &&
      now - s_last_ms < sample_interval_ms) return;
  s_last_ms = now;

  MicbandSf32BatteryStatus batt;
  const bool available = micband_sf32_power_read_battery(&batt) && batt.available;
  const uint8_t percent = available ? batt.percent : s_last_pct;
  const bool full = full_probe;
  const bool percent_changed = available && percent != s_last_pct;
  const bool full_changed = s_initialized && full != s_last_full;
  const bool changed = !s_initialized || edge || percent_changed || full_changed;
  micband_diag_event(MICBAND_DIAG_CHARGE_SAMPLE,
      (vbus ? 1u : 0u) | (full ? 2u : 0u) | (available ? 4u : 0u) |
      (edge ? 8u : 0u) | (changed ? 16u : 0u),
      available ? batt.millivolt : 0, percent);

  if (changed) {
    queue_device_event(available, vbus, percent, full);
#ifdef MICBAND_HW_V2
    /* The V2 display was updated from its independent UI snapshot above.
     * Never overwrite it with this intentionally slower reporting state. */
#else
    /* JDI 无全刷代价:充电期间随采样更新电量；拔电调用同一入口触发重绘，
     * 由显示层同时隐藏电量和闪电。 */
    /* 拔电必须无条件清屏：即使这一次 ADC 恰好读取失败，也不能把上一帧
     * 的电量和闪电留在屏幕上。插电时仍要求有可信电量才显示百分比。 */
    if (available || !vbus) {
      micband_sf32_display_set_charging(vbus, available ? percent : 0, full);
    }
#endif
  }
  s_initialized = true;
  s_last_vbus = vbus;
  if (available) s_last_pct = percent;
  s_last_full = full;
}

// 运行期每 30s 检查低电. 三次有效低压读数确认后停止采集并封段,
// 可能插电时重启进入开机检查, 确认未插电时按板型休眠.
void poll_low_battery(void) {
  static uint32_t s_last_check_ms = 0;
  static uint32_t s_low_count = 0;
  const uint32_t now = micband_sf32_millis();
  if (s_last_check_ms != 0 && now - s_last_check_ms < kLowBattCheckIntervalMs) return;
  s_last_check_ms = now;

  MicbandSf32BatteryStatus batt;
  if (!micband_sf32_power_read_battery(&batt) || !batt.available) return;
  if (g_batt_drill_mv > 0) {
    /* 测试模式:顶替电压,其余逻辑(阈值/确认/分流)保持不变 */
    rt_kprintf("[micband] DRILL substituting vbat %umV -> %umV\n",
               batt.millivolt, (unsigned)g_batt_drill_mv);
    batt.millivolt = g_batt_drill_mv;
  }
  if (batt.millivolt >= kLowBattShutdownMv) {
    s_low_count = 0;
    return;
  }

  /* 充电通路有效时过滤软关机线附近的 ADC 假低压, 避免误重启打断录音.
   * 仍保留硬安全线及以下的保护. 低电测试绕过这层过滤. */
  if (g_batt_drill_mv == 0 && micband_sf32_power_charge_path_active() &&
      batt.millivolt > kLowBattChargingCriticalMv) {
    if (s_low_count != 0) {
      rt_kprintf("[micband] low ADC %umV ignored while charge path active state=%s\n",
                 batt.millivolt,
                 micband_sf32_power_charge_hw_state_name(
                     micband_sf32_power_charge_hw_state()));
    }
    s_low_count = 0;
    return;
  }
  if (g_batt_drill_mv == 0 && micband_sf32_power_charge_path_active()) {
    rt_kprintf("[micband] battery %umV at/below charging critical floor %umV; "
               "keep confirmed low-battery protection\n",
               batt.millivolt, kLowBattChargingCriticalMv);
  }
  s_low_count += 1;
  if (s_low_count < kLowBattConfirmCount) return;

  /*
   * 插着电也要处置:只要 VBUS 在位,旧条件会让低电保护整体失效,
   * 即使电压跌破软关机线也可能跌到保护板硬截止。
   * 处置分流:没插电=常规软关机(hibernate,等插电或按键唤醒);
   * 插着电=封段后重启(不能 hibernate,见 g_shutdown_reboot_instead),
   * 进入低电开机门,关闭屏幕并暂停 BLE/录音,把电流让给充电。
   */
  /* 分流口径使用 charger_maybe_present:充电器子系统未就绪时 vbus 恒 false,
   * 表示未知而非没插电;按可能插电走重启进入开机门,由门内保持/超时/RTC 重醒处理。 */
  const bool on_charger = charger_maybe_present();
  g_shutdown_reboot_instead = on_charger;
  if (on_charger) {
    rt_kprintf("[micband] !!! battery %umV below %umV WHILE ON CHARGER (net discharge); "
               "shedding load via reboot into charging gate !!!\n",
               batt.millivolt, kLowBattShutdownMv);
  } else {
    rt_kprintf("[micband] battery %umV below %umV, graceful shutdown\n",
               batt.millivolt, kLowBattShutdownMv);
  }
  micband_sf32_idle_deep_wfi_enable(false); /* 停音频前先灭深 WFI */
  g_capture_stopping = true;
  micband_sf32_audio_stop();  // 同步停采集,ring 不再增长
  if (g_recorder_running) {
    g_shutdown_requested = true;
    if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    // worker 封段后自行走 low_battery_finalize;这里只兜底 worker 卡死的情况
    rt_thread_mdelay(kLowBattWorkerCloseTimeoutMs);
    rt_kprintf("[micband] worker close timeout, force finalize\n");
  }
  low_battery_finalize();
}
// 功耗遥测·电力账单(功耗优化)。
// 每小时一行自报:窗口内电压/电量增量 + 各状态占空(说话编码/BLE 连接/传输/
// 插电)+ NS 帧数。串口消费,mAh 换算与占比分析在 PC 侧做(电量曲线非线性,
// 不在固件里硬编码斜率)。mbctl {"type":"power_ledger"} 随时打半窗快照不重置。
// 采样 1Hz(app_tick 内限频),窗口 3600s;插过电的窗口放电估算作废,靠 vbus 秒数甄别。
// 定义须在匿名 namespace 内:mbctl 解析与前向声明同域,app_tick(全局)按 TU 可见性调用。
struct PowerLedgerState {
  uint32_t window_start_ms;
  uint32_t last_sample_ms;
  uint16_t start_mv;
  uint8_t start_pct;
  bool start_valid;
  uint32_t speech_s;
  uint32_t conn_s;
  uint32_t xfer_s;
  uint32_t vbus_s;
  uint16_t iv_min;
  uint16_t iv_max;
  uint32_t ns_frames_base;
  /* (分析):LCPU(BLE 控制器)睡眠占空。52x 控制器睡不睡由
   * ROM 默认决定,工程从未配置也从未验证——若不睡是 1-3mA 级常量泄漏。
   * 1Hz 采 SLP_CTRL:SLEEP_STATUS(bit4)=此刻在睡,BT_WKUP(bit6)=BT 唤醒请求。 */
  uint32_t lcpu_slp_s;
  uint32_t lcpu_bt_wkup_s;
  /* DVFS 低频/嗅探分层占空(A/B 验证与收益核算) */
  uint32_t dvfs_lo_s;
  uint32_t tier1_s;
  uint32_t tier2_s;
};
PowerLedgerState g_pwr;

void power_ledger_reset(uint32_t now_ms) {
  memset(&g_pwr, 0, sizeof(g_pwr));
  g_pwr.window_start_ms = now_ms ? now_ms : 1u; /* 0 作"未初始化"哨兵,避开 */
  g_pwr.last_sample_ms = now_ms;
  g_pwr.iv_min = 0xFFFF;
  g_pwr.ns_frames_base = micband_sf32_audio_ns_frames();
  MicbandSf32BatteryStatus batt;
  if (micband_sf32_power_read_battery(&batt) && batt.available) {
    g_pwr.start_mv = batt.millivolt;
    g_pwr.start_pct = batt.percent;
    g_pwr.start_valid = true;
  }
}

void power_ledger_print(const char *tag, uint32_t now_ms) {
  MicbandSf32BatteryStatus batt;
  const bool end_ok = micband_sf32_power_read_battery(&batt) && batt.available;
  const uint32_t span_s = (now_ms - g_pwr.window_start_ms) / 1000u;
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  rt_kprintf("[micband] power link(%s) gen=%lu conn=%u iv=%u latency=%u pending=%u\n",
             tag, (unsigned long)ble.conn_generation, ble.connected,
             ble.connected ? ble.conn_interval : 0, ble.connected ? ble.conn_latency : 0,
             transfer_work_pending());
  const uint32_t ns_frames = micband_sf32_audio_ns_frames() - g_pwr.ns_frames_base;
  /* 单行超过 RT_CONSOLEBUF_SIZE(128)会被截断;拆两行输出,第二行同 tag 配对。 */
  rt_kprintf(
      "[micband] power ledger(%s) %lus: vbat %u->%umV pct %u->%u vbus %lus | "
      "speech %lus xfer %lus conn %lus iv %u..%u\n",
      tag,
      (unsigned long)span_s,
      g_pwr.start_valid ? g_pwr.start_mv : 0,
      end_ok ? batt.millivolt : 0,
      g_pwr.start_valid ? g_pwr.start_pct : 0,
      end_ok ? batt.percent : 0,
      (unsigned long)g_pwr.vbus_s,
      (unsigned long)g_pwr.speech_s,
      (unsigned long)g_pwr.xfer_s,
      (unsigned long)g_pwr.conn_s,
      g_pwr.iv_min == 0xFFFF ? 0 : g_pwr.iv_min,
      g_pwr.iv_max);
  rt_kprintf(
      "[micband] power ledger2(%s): ns %luk pm %d lcpu slp %lus wk %lus | "
      "lo %lus q1 %lus q2 %lus\n",
      tag,
      (unsigned long)(ns_frames / 1000u),
      g_pm_experiment_on ? 1 : 0,
      (unsigned long)g_pwr.lcpu_slp_s,
      (unsigned long)g_pwr.lcpu_bt_wkup_s,
      (unsigned long)g_pwr.dvfs_lo_s,
      (unsigned long)g_pwr.tier1_s,
      (unsigned long)g_pwr.tier2_s);
}

void power_ledger_tick(void) {
  const uint32_t now = micband_sf32_millis();
  if (g_pwr.window_start_ms == 0) {
    power_ledger_reset(now);
    return;
  }
  if (now - g_pwr.last_sample_ms < 1000u) return;
  g_pwr.last_sample_ms = now;
  MicbandSf32BleStatus ble;
  micband_sf32_ble_get_status(&ble);
  if (ble.connected) {
    g_pwr.conn_s += 1;
    if (ble.conn_interval) {
      if (ble.conn_interval < g_pwr.iv_min) g_pwr.iv_min = ble.conn_interval;
      if (ble.conn_interval > g_pwr.iv_max) g_pwr.iv_max = ble.conn_interval;
    }
  }
  if (g_transfer_state.active && g_transfer_state.start_acked) g_pwr.xfer_s += 1;
  if (micband_sf32_power_vbus_present()) g_pwr.vbus_s += 1;
  if (g_vad_voiced) g_pwr.speech_s += 1;
  if (g_lcpu_probe_enabled) {
    /* 1Hz 点采默认关闭:跨域读取可能有总线风险,且影响连接建立。
     * 需要时通过 mbctl {"type":"lcpu_probe","enabled":1} 受控开启。 */
    const uint32_t slp = micband_sf32_lcpu_slp_ctrl();
    if (slp & (1u << 4)) g_pwr.lcpu_slp_s += 1;      /* SLEEP_STATUS */
    if (slp & (1u << 6)) g_pwr.lcpu_bt_wkup_s += 1;  /* BT_WKUP */
  }
  if (micband_sf32_dvfs_is_low()) g_pwr.dvfs_lo_s += 1;
  if (g_listen_tier == 1) g_pwr.tier1_s += 1;
  else if (g_listen_tier == 2) g_pwr.tier2_s += 1;
  if (now - g_pwr.window_start_ms >= 3600u * 1000u) {
    power_ledger_print("hourly", now);
    power_ledger_reset(now);
  }
}
// 定时自动关机:按保存的关机/开机时刻执行,默认 23:00-07:00。
// 每秒检查配置和手机当地时段. 写设置, OTA, 配对, 实际传输, 保存确认,
// 存储操作或速记副本打开时延后关机. 长标记关闭副本后不再阻止关机.
// 先核验 RTC 和持久化唤醒记录, 再停采集并封段. 提前启动只豁免与记录
// 匹配的本轮窗口, 不恢复旧的 30 分钟开机豁免.
// drill:mbctl {"type":"drill_night"} 跳过窗口等检查,rewake 120s 验全链。
// 插着电也照常关机:两板休眠时都由硬件继续
// 充电(v1 片内 PMU,v2 LGS4056),到点由 RTC 叫醒,不依赖插电边沿。v1 睡着后
// 再插电会被充电边沿叫醒,按提前唤醒处理,本窗口内不再自动关机。
void night_initiate_shutdown(uint32_t rewake_ms, const char *why) {
  if (strcmp(why, "scheduled") == 0) {
    if (!wallpaper_seal_for_sleep()) return;
    if (!micband_sf32_power_night_begin(g_night_start_minute, g_night_end_minute)) {
      wallpaper_cancel_sleep(true); // RTC or durable intent unavailable. Keep recording.
      return;
    }
  }
  rt_kprintf("[micband] night shutdown (%s), rewake in %lus\n",
             why, (unsigned long)(rewake_ms / 1000u));
  g_shutdown_rewake_ms = rewake_ms;
  micband_sf32_idle_deep_wfi_enable(false); /* 停音频前先灭深 WFI */
  g_capture_stopping = true;
  micband_sf32_audio_stop(); /* 与低电门路径同序:先停采集,ring 不再增长 */
  if (g_recorder_running) {
    g_shutdown_requested = true;
    if (g_pcm_sem) rt_sem_release(g_pcm_sem);
    /* worker 封段后自行走 low_battery_finalize(带 rewake);这里只兜底卡死 */
    rt_thread_mdelay(kLowBattWorkerCloseTimeoutMs);
    rt_kprintf("[micband] night: worker close timeout, force finalize\n");
  }
  low_battery_finalize();
}

void night_shutdown_tick(void) {
  static uint32_t s_last_check_ms = 0;
  const uint32_t now = micband_sf32_millis();
  if (now - s_last_check_ms < 1000u) return;
  s_last_check_ms = now;

  if (g_night_drill_at_ms && now >= g_night_drill_at_ms) {
    g_night_drill_at_ms = 0;
    night_initiate_shutdown(120u * 1000u, "drill");
    return; /* 不返回也行,initiate 不归 */
  }

  uint32_t rewake_ms = 0;
  const auto check_window = [&]() {
    if (!g_night_config_ready || !g_night_shutdown_enabled) return;
    if (g_night_operation.pending || g_night_operation.in_progress) return;
    if (micband_ota_session_active()) return;
#ifdef MICBAND_HW_V2
    if (g_buzzer_operation.pending || g_buzzer_operation.in_progress) return;
#endif
    const uint64_t epoch = micband_sf32_clock_epoch_ms();
    if (epoch < kNightClockSanityMs) return;
    const uint32_t now_s = (uint32_t)(epoch / 1000u);
    const uint32_t deadline = micband_night_window_end(
        now_s, g_night_start_minute, g_night_end_minute);
    const bool in_window = deadline > now_s && deadline - now_s <= 86400u;
    if (micband_sf32_power_night_override(epoch, g_night_start_minute,
                                         g_night_end_minute)) return;
    if (!in_window) return;
    MicbandSf32BleStatus ble;
    micband_sf32_ble_get_status(&ble);
    const bool real_transfer = g_transfer_state.active ||
        (g_transfer_requested && ble.connected && auth_transfer_allowed());
    if (real_transfer || pending_ack_busy() || g_storage_operation_in_progress) return;
    const bool pair_window_open =
        (g_pair_deadline_ms != 0 && (int32_t)(g_pair_deadline_ms - now) > 0) ||
        g_button_pairing.active;
    if (pair_window_open) return;
    if (g_idea.open) return; /* 速记进行中不打断 */

    rewake_ms = (deadline - now_s) * 1000u;
  };
  check_window();
  if (!rewake_ms) {
    wallpaper_cancel_sleep();
    return;
  }
  night_initiate_shutdown(rewake_ms, "scheduled");
}
// 聆听档位机(档位骨架 + 嗅探 + DVFS,约 1s 漏音):
// 语音, 录音标记, 插电和链路交互等活动重置静默计时. 满 60s 可请求 96MHz,
// 连接空闲时仍保持全采. 断连后单独计算离线时长, 不能沿用连接期的静默时长.
// 静默和离线都满 5min 时进入 Q1(每秒采 500ms), 都满 15min 时进入 Q2(每秒采 200ms).
// 主循环收到语音命中或新连接等活动后请求 240MHz 并恢复采集.
// 暂停期间漏掉的声音无法从预录补回. 恢复交样时按实际时刻另起采集时间段.
void pcm_ring_inject_gap_ms(uint32_t ms) {
  if (!ms) return;
  // kept ring indices contiguous when data was queued. Pre-roll and
  // partial VAD frames need the same rule. The next input gives the resume time.
  rt_enter_critical();
  g_resume_anchor_pending = true;
  rt_exit_critical();
}

struct LinkActivity {
  bool connected;
  bool cpu_busy;
  bool pairing;
};

LinkActivity link_profile_tick(uint32_t now) {
  static uint32_t last_generation, connected_at, interaction_at;
  static bool connecting, interacting;
  MicbandSf32BleStatus ble = {};
  micband_sf32_ble_get_status(&ble);
  const bool fresh = ble.connected && ble.conn_generation != last_generation;
  if (fresh) {
    last_generation = ble.conn_generation;
    connected_at = now;
    connecting = true;
    interacting = false;
  }
  // A cold connection needs CPU immediately, even after hours of offline sniffing.
  if (!ble.connected || now - connected_at >= 15000u) connecting = false;
  const rt_base_t lock = rt_hw_interrupt_disable();
  const bool command = g_ble_interaction_seen;
  g_ble_interaction_seen = false;
  rt_hw_interrupt_enable(lock);

  const bool pairing = g_button_pairing.active || g_pair_reset_in_progress ||
      (g_pair_deadline_ms && (int32_t)(g_pair_deadline_ms - now) > 0);
  const bool installing = micband_ota_session_active() || g_ota_seal_state != OTA_SEAL_IDLE;
  // A peer that never acknowledges file_start must not pin the fast profile
  // throughout the 1/2/4/8/16/30 second retry series.
  const bool transfer = transfer_work_pending() &&
      (g_transfer_state.active
          ? (g_transfer_state.start_acked ? !transfer_window_full()
                                          : g_transfer_state.start_retry_count <= 1u)
          : !g_last_transfer_done_wait_ms);
  // Bridge short ACK gaps without oscillating the connection parameters.
  if (command || transfer) {
    interacting = true;
    interaction_at = now;
  }
  if (!ble.connected || now - interaction_at >= 3000u) interacting = false;
  const bool work = pairing || installing || transfer || g_wallpaper_save.busy ||
      g_pending_sync_now.generation != 0;
  if (ble.connected)
    micband_sf32_ble_set_link_profile(ble.conn_generation, connecting || interacting || work);
  return {ble.connected, fresh || command || work, pairing};
}

void listen_tier_tick(uint32_t now, LinkActivity link) {
  static uint32_t last_full_sample_ms;
  // The worker only raises a flag. A timestamp from a later worker tick
  // subtracted from 'now' would look like weeks of silence at this boundary.
  const rt_base_t lock = rt_hw_interrupt_disable();
  const bool voice_hit = g_dvfs_want_high_asap;
  g_dvfs_want_high_asap = false;
  rt_hw_interrupt_enable(lock);
  const bool busy_now = voice_hit || link.cpu_busy || g_vad_voiced || g_vad2_phase != VAD2_IDLE ||
      g_recording_mark_open || g_idea.open || g_idea_toggle_requested ||
      g_idea_toggle_in_progress || g_storage_operation_in_progress ||
      micband_sf32_power_vbus_present();
  if (busy_now || g_listen_last_voice_ms == 0) g_listen_last_voice_ms = now;
  const uint32_t quiet_ms = now - g_listen_last_voice_ms;
  micband_sf32_dvfs_request(quiet_ms >= 60000u);
  // Keep the CPU/link policy independent from permission to sample.
  if (!g_recording_ready || !capture_allowed() || g_capture_stopping || g_capture_paused ||
      g_ota_seal_state != OTA_SEAL_IDLE || g_storage_operation_in_progress) {
    last_full_sample_ms = now;
    return;
  }

  // Connected idle permits 96 MHz but keeps all samples. Start a separate
  // offline clock so disconnecting after a long quiet link cannot skip Q1.
  if (link.connected || busy_now || !last_full_sample_ms) last_full_sample_ms = now;
  const uint32_t offline_ms = now - last_full_sample_ms;
  uint8_t tier = 0;
  if (g_sniff_enabled && !g_sd_rail_off) {
    if (quiet_ms >= 900000u && offline_ms >= 900000u) tier = 2;
    else if (quiet_ms >= 300000u && offline_ms >= 300000u) tier = 1;
  }
  if (tier != g_listen_tier) {
    g_listen_tier = tier;
    rt_kprintf("[micband] listen tier -> %u (quiet %lus)\n", tier,
               (unsigned long)(quiet_ms / 1000u));
  }

  if (!g_sniff_enabled || tier == 0 || g_sd_rail_off) {
    if (g_sniff_paused) {
      /* 恢复前标记断点, 首批样本按新时刻定位. */
      pcm_ring_inject_gap_ms(now - g_sniff_pause_started_ms);
      if (micband_sf32_audio_resume()) g_sniff_paused = false;
    }
    g_sniff_phase_start_ms = now;
    return;
  }

  /* 嗅探节拍:开窗 on_ms 采样,关窗到满 1s 周期 */
  const uint32_t on_ms = (tier == 2) ? 200u : 500u;
  const uint32_t phase = now - g_sniff_phase_start_ms;
  if (!g_sniff_paused) {
    if (phase >= on_ms) {
      if (micband_sf32_audio_pause()) {
        g_sniff_paused = true;
        g_sniff_pause_started_ms = now;
      }
    }
  } else if (phase >= 1000u) {
    pcm_ring_inject_gap_ms(now - g_sniff_pause_started_ms);
    if (micband_sf32_audio_resume()) {
      g_sniff_paused = false;
      g_sniff_phase_start_ms = now;
    }
  }
}

}  // namespace

#ifdef MICBAND_HW_V2
extern "C" bool micband_sf32_app_wallpaper_cleanup_allowed(void) {
  const uint32_t now = micband_sf32_millis();
  if (!g_night_config_ready || g_night_shutdown_enabled ||
      g_night_operation.pending || g_night_operation.in_progress ||
      g_shutdown_requested || micband_sf32_power_orderly_shutdown_in_progress() ||
      micband_ota_session_active() || transfer_work_pending() ||
      g_storage_operation_in_progress || pending_ack_busy() ||
      g_pair_reset_in_progress || g_button_pairing.active ||
      (g_pair_deadline_ms && (int32_t)(g_pair_deadline_ms - now) > 0) || g_idea.open ||
      !micband_epd_cleanup_window_day(micband_sf32_clock_epoch_ms())) return false;
  {
    CriticalSectionScope lock;
    if (g_wallpaper_save.busy || wallpaper_receiving_locked()) return false;
  }
  MicbandSf32BatteryStatus battery = {};
  return micband_sf32_power_read_battery(&battery) && battery.available &&
      battery.millivolt >= kLowBattBootResumeMv;
}
#endif

extern "C" bool micband_sf32_app_init(void) {
  memset(&g_segment, 0, sizeof(g_segment));
  memset(&g_wallpaper_transfer, 0, sizeof(g_wallpaper_transfer));
  memset(g_pcm_ring, 0, sizeof(g_pcm_ring));
  g_pcm_ring_read = 0;
  g_pcm_ring_write = 0;
  g_pcm_ring_count = 0;
  g_pcm_ring_dropped = 0;
  g_pcm_write_gap_samples = 0;
  g_recorder_stats_last_ms = 0;
  g_crc32.init();
  micband_policy::business_usability_reset(&g_business_usability);

  if (!micband_sf32_platform_init()) return false;
  /* 按键从平台就绪起生效. SD 挂载前的重新配对请求先禁用采集. */
  micband_sf32_power_key_set_double_click_handler(pair_reset_request_handler);
  micband_sf32_power_key_set_click_handler(power_key_single_click_handler);
  /* Restore this scheduled-off window's manual-wake override. This no longer
   * re-hibernates midway through boot or accumulates bootguard relay counts. */
  micband_sf32_power_night_gate();
#ifdef MICBAND_HW_V2
  /* 插电轮询门:RTC 轮询醒且没插电 → 在一切重活(壁纸/屏/BLE/录音)之前
   * 直接回睡,整轮近零负载;插着电或按键醒则照常往下走。不返回时内部 hibernate。 */
  micband_sf32_power_v2_plug_poll_gate();
#endif
  /* 调度记账钩子(RT_USING_HOOK 已启用;钩子内零打印零锁) */
  rt_scheduler_sethook(micband_cpu_acct_hook);
  // Only a RAM fallback: restore saved wallpaper before either boot path starts the screen.
  install_factory_wallpaper();
  // 低压保持期"安全了才点屏":由 gate 内部根据电压决定是否点亮,
  // 电压爬过点屏安全线才点(幂等),之前保持全黑全力快充,
  // 避免深放电池先点屏导致电压塌陷成复位循环。
  low_battery_boot_gate();
  /* 通过低电开机检查后清除 bootguard 计数. 连续第 3 次启动仍未清零时,
   * V1 按片内充电状态决定保持或休眠, V2 清计数并休眠等待按键. */
  micband_sf32_power_boot_guard_clear();
  // Start the radio in parallel with storage and wallpaper restore. Service
  // registration and advertising remain on the main thread after token load.
  if (!micband_sf32_ble_start(micband::kBleDeviceName,
                              micband::kBleServiceUuid,
                              micband::kBleNotifyUuid,
                              micband::kBleControlUuid,
                              on_control,
      0)) {
    return false;
  }
  g_ble_started = true;
  /* 首帧前先确定“已有绑定令牌/欢迎配对”。旧顺序是先启动显示线程、再由
   * mbinit 异步加载 token：方屏会先耗约 21s 画一遍错误 Waiting，随后再补
   * 设备号，正是 repair 后/开机后设备号显得特别慢的一个软件时序原因。
   * mount 在夜间门通常已完成且幂等；失败时由 start_recording_pipeline 重试。 */
  const bool display_prepared = prepare_boot_display_auth_state();
  if (display_prepared) micband_sf32_ble_poll_control();
#ifdef MICBAND_HW_V2
  /* Unreadable configuration stays silent, never guesses over a saved mute. */
  if (display_prepared) restore_buzzer_config();
  /* 在渲染线程启动前先采一次已过 1.5s 消抖的充电真值,把壁纸、设备号/
   * 绑定态和充电态合进同一张首帧,避免开机首帧和充电帧拆成两次整刷。 */
  poll_charging_chip();
#endif
  if (display_prepared) start_prepared_boot_display(); // Never show a guessed factory first frame.
#ifdef MICBAND_HW_V2
  // 仅有物理按键正证据时播放开机音。RTC、自恢复、异常/未知重启默认静音；
  // 启动分类及原始寄存器指纹已由 platform_init 输出。
  if (micband_sf32_buzzer_init()) {
    if (micband_sf32_boot_sound_allowed()) {
      micband_sf32_buzzer_play_tagged(MICBAND_BUZZ_BOOT,
                                      "user-power-on");
    } else {
      rt_kprintf("[micband][buzz] boot sound suppressed: non-user/unknown boot\n");
    }
  } else g_buzzer_config_ready = false;
#endif
  // Keep wallpaper writes off the BLE callback and key/power main loop.
  const rt_thread_t wall = rt_thread_create("mbwall", wallpaper_save_worker, 0, 4096, 28, 10);
  if (wall && rt_thread_startup(wall) == RT_EOK) {
    CriticalSectionScope lock;
    g_wallpaper_save_thread = wall;
  } else {
    rt_kprintf("[micband] wallpaper save worker unavailable\n");
  }
  g_recording_init_thread = rt_thread_create("mbinit",
                                             micband_recording_init_worker,
                                             0,
                                             kRecordingInitWorkerStack,
                                             kRecordingInitWorkerPriority,
                                             kRecordingInitWorkerTick);
  if (g_recording_init_thread) {
    rt_thread_startup(g_recording_init_thread);
  } else {
    rt_kprintf("[micband] recording init thread create failed\n");
  }
  g_app_watchdog_thread = rt_thread_create("mbwdog",
                                           micband_app_watchdog_worker,
                                           0,
                                           kAppWatchdogWorkerStack,
                                           kAppWatchdogWorkerPriority,
                                           kAppWatchdogWorkerTick);
  if (g_app_watchdog_thread) {
    rt_thread_startup(g_app_watchdog_thread);
    rt_kprintf("[micband] app stall sentinel armed (%lus)\n",
               (unsigned long)(kAppStallResetMs / 1000));
  } else {
    // 创建失败不阻断启动,但要吼一声:此时又退回"应用卡死无人管"的老状态。
    rt_kprintf("[micband] !!! app stall sentinel create FAILED, hang recovery unavailable !!!\n");
  }
  return true;
}

extern "C" void micband_sf32_app_tick(void) {
  /* 深 WFI 默认永久禁用:显示线程发起 LCD DMA 后阻塞等待完成中断,
   * CPU 空闲时裸钩子无条件 SLEEPDEEP 会降频并抽走 DMA 时钟,导致显示线程永卡。
   * SDK 入口(bf0_pm.c sifli_enter_idle)有硬件设备/ipc_queue/BLE 核三重门,
   * 无 PM 构建下无法复刻。保留普通 WFI,深 WFI 的启用请求也会被拒绝。 */
  /* repair 优先于 BLE mailbox/功耗/充电等常规维护，同步满载也不得拖延。 */
  poll_recovery_gesture();
  power_ledger_tick();  /* 功耗优化 1Hz 占空采样与整点账单 */
  const uint32_t tick_ms = micband_sf32_millis();
  const LinkActivity link = link_profile_tick(tick_ms);
  listen_tier_tick(tick_ms, link);
  micband_sf32_ble_adv_tier_tick(link.pairing);
  apply_pending_phone_zone();
  night_shutdown_tick(); /* 按保存的窗口优雅关机 + RTC 定时自醒 */
#ifdef MICBAND_HW_V2
  {
    static uint32_t checked_day;
    static uint32_t last_ms;
    const uint32_t now = micband_sf32_millis();
    if (now - last_ms >= 1000u) {
      last_ms = now;
      const uint32_t day = micband_epd_cleanup_window_day(micband_sf32_clock_epoch_ms());
      if (day > checked_day) {
        checked_day = day; // Skip a busy night; never make it up during rollover.
        if (micband_sf32_app_wallpaper_cleanup_allowed()) {
          micband_sf32_display_request_wallpaper_cleanup();
        }
      }
    }
  }
#endif
  if (g_ble_started) micband_sf32_ble_poll_control();
  poll_button_pairing();
  /* ADV_STARTED 由上面的 BLE poll/回调确认后立即重开配对门；pair_begin 自身
   * 也会调用同一判定，覆盖手机抢在下个主循环 tick 前接入的竞态。 */
  if (g_pair_reset_in_progress) pair_reset_allows_pairing();
  // 传输意图告知空闲节流器:有待传/在途时保持 20ms 快节拍,
  // 空闲时才允许拉长到 100~200ms,避免省电影响传输启动时延。
  micband_sf32_power_set_transfer_pending(transfer_work_pending());
  poll_auth_lifecycle();
  business_usability_tick();
  flush_pending_protocol_event();
  poll_low_battery();
  micband_sf32_power_charge_poll();  // V1 维护片内充电器, V2 采样 CHRG/DONE.
  poll_charging_chip();              // 更新按键轮询, 充电角标和电量事件.
  flush_device_event();              // 充电/电量变化独立上报;BLE 忙时保留到下轮
  status_bundle_tick();              // 最低优先级小帧状态束；按键/关机/设备边沿均先执行
  // 整点切段由录音 worker 自己的线程驱动(见 apply_pending_clock_segment_reschedule),
  // 主循环无需为它定时唤醒;request_background_work 机制保留在平台层供其他唤醒需求使用。
  // 心跳盖在 enter_idle **之前**:enter_idle 最长睡 200ms,盖在它之后会把睡眠
  // 计进停滞时长。此处代表"本轮 tick 的所有轮询都跑完了"。
  g_app_heartbeat_ms = micband_sf32_millis();
  {
    static uint32_t diag_last_heartbeat_ms;
    if ((uint32_t)(g_app_heartbeat_ms - diag_last_heartbeat_ms) >= 5000u) {
      diag_last_heartbeat_ms = g_app_heartbeat_ms;
      micband_diag_event(MICBAND_DIAG_HEARTBEAT, g_rec_loop_stage,
          (g_idea_display_on ? 1u : 0u) | (g_idea_toggle_requested ? 2u : 0u) |
          (g_pair_reset_requested ? 4u : 0u) | (g_transfer_state.active ? 8u : 0u),
          g_rec_loop_beat_ms);
    }
  }
  micband_sf32_power_enter_idle();
}

extern "C" void micband_sf32_app_on_pcm_samples(const int16_t *samples, size_t count) {
  if (!g_recording_ready || !samples) return;
  on_pcm(samples, count, 0);
}

extern "C" void micband_sf32_app_on_control(const uint8_t *data, size_t len) {
  if (!data) return;
  on_control(data, len, 0);
}
