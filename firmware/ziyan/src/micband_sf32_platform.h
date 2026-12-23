#pragma once

/* MICBAND_HW_V2 等板级宏出自构建生成的 rtconfig.h;本头是多数源文件的首个
 * include,必须自含,否则文首的 v1/v2 分叉在宏可见之前就被展开(实錯)。 */
#include "rtconfig.h"

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*MicbandSf32PcmCallback)(const int16_t *samples, size_t count, void *user);
typedef void (*MicbandSf32ControlCallback)(const uint8_t *data, size_t len, void *user);

typedef enum MicbandSf32BleNotifyResult {
  MICBAND_SF32_BLE_NOTIFY_OK = 0,
  MICBAND_SF32_BLE_NOTIFY_BUSY = 1,
  MICBAND_SF32_BLE_NOTIFY_ERROR = 2
} MicbandSf32BleNotifyResult;

typedef struct MicbandSf32File {
  void *impl;
} MicbandSf32File;

typedef struct MicbandSf32FileInfo {
  char name[64];
  uint32_t size;
  uint32_t crc32;
  uint64_t start_ts;
  char start_ts_source[24];
  uint32_t duration_ms;
  uint32_t rec_gap_ms;
  uint32_t dropped_samples;
  uint32_t clipping_ppm;
  uint16_t p95_q15;
  uint16_t peak_q15;
  uint64_t quality_samples;
  uint64_t limiter_samples;
} MicbandSf32FileInfo;
typedef bool (*MicbandSf32FileSkipCallback)(const MicbandSf32FileInfo *info,
                                            void *context);

typedef enum MicbandSf32AudioScanResult {
  MICBAND_SF32_AUDIO_SCAN_ERROR,
  MICBAND_SF32_AUDIO_FOUND,
  MICBAND_SF32_AUDIO_EMPTY,
  MICBAND_SF32_AUDIO_SKIPPED  // Reached EOF with unreadable or filtered candidates.
} MicbandSf32AudioScanResult;

typedef struct MicbandSf32StorageInfo {
  uint32_t files;
  uint32_t unsynced;
  uint64_t bytes;
  uint64_t identity_xor;
  uint64_t identity_sum;
  uint64_t growing_bytes;
  bool growing_present;
  char growing_name[64];
} MicbandSf32StorageInfo;

typedef struct MicbandSf32StorageClearResult {
  uint32_t deleted;
  uint32_t failed;
  uint64_t bytes_deleted;
  bool authorization_lost;
} MicbandSf32StorageClearResult;

typedef struct MicbandSf32BleStatus {
  bool connected;
  bool notify_enabled;
  uint16_t mtu;
  uint16_t conn_interval;
  uint16_t conn_latency;
  uint32_t tx_rate_x10_kbps;
  uint32_t queue_full_count;
  /* 每次连接建立单调 +1。认证会话复位靠此代号,不靠 bool connected——
   * 一个轮询间隔内快速断→重连会合并成 bool 无跳变而漏复位,代号变化必被捕获。 */
  uint32_t conn_generation;
  uint8_t peer_address[6];
  uint8_t peer_address_type;
  uint8_t conn_index;
} MicbandSf32BleStatus;

typedef struct MicbandSf32RecordingStatus {
  bool ready;
  bool recording;
  bool capture_paused;
  bool transfer_active;
  char current_file[64];
  char transfer_file[64];
  uint32_t hour_audio_ms;
  uint32_t dropped_samples;
} MicbandSf32RecordingStatus;

typedef struct MicbandSf32BatteryStatus {
  bool available;
  uint16_t millivolt;
  uint8_t percent;
  bool charging;
} MicbandSf32BatteryStatus;

/* 灵感记录(按键新语义):单击开关;显示层据此画外圈高亮 */
bool micband_sf32_idea_recording_active(void);
/* 真实速记文件正在写入/收尾；与是否画光圈解耦，供重启数据保护使用。 */
bool micband_sf32_idea_recording_data_active(void);
/** 设备是否已有绑定令牌(显示层据此区分"待重置"与"欢迎配对")。 */
bool micband_sf32_auth_bound(void);
/** 近 3 分钟内是否发生过"绑定被拒(already_bonded)"(事件驱动浮窗)。
 * 只有这时才提示 Need repair;普通断连显示 Waiting。 */
bool micband_sf32_bind_rejected_recently(void);
void micband_sf32_display_kick(void);
/* Freeze new frames without blanking/powering off; wait for the current frame. */
bool micband_sf32_display_prepare_ota(uint32_t timeout_ms);
void micband_sf32_display_resume_after_ota(void);
void micband_sf32_power_key_set_click_handler(void (*handler)(void));
/* 快速双击(450ms 判别窗,与单击互斥):清配对令牌物理自救(app 层注册) */
void micband_sf32_power_key_set_double_click_handler(void (*handler)(void));
/* 充电/JDI 活动偶发掩蔽 PA34 边沿；VBUS 在位时启用真实引脚兜底采样。 */
void micband_sf32_power_key_set_charging(bool charging);
uint32_t micband_sf32_power_key_last_single_click_ms(void);
/* Valid only inside an actual, classified GPIO single-click callback. */
bool micband_sf32_power_key_single_press_ms(uint32_t *pressed_ms);

/* 低电软关机阈值(app 层关机判定与屏显虚拟电量共用同一权威值)。
 * 3460mV 约对应 15% 电量;预留关机后的存量消耗(hibernate 静态电流、
 * RTC 重醒复检、弱 VBUS 假充电场景的净放电),避免触及保护板截止。 */
#define MICBAND_LOW_BATT_SHUTDOWN_MV 3460

/* 壁纸状态(MBWP 下发的表盘图与文案) */
typedef struct MicbandSf32WallpaperStatus {
  bool active;
  bool restored_from_storage; // Boot must present this image, not retain a shutdown white frame.
  char category[32];
  char title[32];
  char mark[12];
  char subtitle[48];
  char image_path[128];
  const uint16_t *image_pixels;
  uint16_t image_width;
  uint16_t image_height;
  uint32_t image_bytes;
  uint32_t image_crc32;
  uint64_t epoch_ms;
} MicbandSf32WallpaperStatus;

bool micband_sf32_platform_init(void);
uint64_t micband_sf32_clock_epoch_ms(void);
/* The returned wall time and optional monotonic tick describe the same instant. */
uint64_t micband_sf32_clock_sample_ms(uint32_t *sample_tick_ms);
bool micband_sf32_clock_set_epoch_ms(uint64_t epoch_ms);
uint32_t micband_sf32_millis(void);

bool micband_sf32_storage_mount(const char *root);
bool micband_sf32_storage_open_write(const char *path, MicbandSf32File *file);
bool micband_sf32_storage_open_append(const char *path, MicbandSf32File *file);
bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *file);
bool micband_sf32_storage_write(MicbandSf32File *file, const void *data, size_t len);
int32_t micband_sf32_storage_read(MicbandSf32File *file, void *data, size_t len);
bool micband_sf32_storage_seek(MicbandSf32File *file, uint32_t offset);
bool micband_sf32_storage_sync(MicbandSf32File *file);
bool micband_sf32_storage_close(MicbandSf32File *file);
bool micband_sf32_storage_remove(const char *path);
bool micband_sf32_storage_rename(const char *from, const char *to);
bool micband_sf32_storage_exists(const char *path);
// Same status, with an exact length on success. Pass NULL for presence only.
int micband_sf32_storage_path_size(const char *path, uint32_t *size);
int micband_sf32_storage_path_status(const char *path); // 1 exists, 0 absent, -1 unavailable
bool micband_sf32_storage_write_text(const char *path, const char *text);
bool micband_sf32_storage_mark_acked(const char *name);
int micband_sf32_storage_acked_name_status(const char *root, const char *name); // 1 ACKed, 0 absent, -1 unavailable
MicbandSf32AudioScanResult micband_sf32_storage_scan_pending_audio(
    const char *root, const char *active_name, const char *active_idea,
    MicbandSf32FileSkipCallback skip, void *context, MicbandSf32FileInfo *info);
bool micband_sf32_storage_find_pending_audio(const char *root,
                                             const char *active_name,
                                             MicbandSf32FileInfo *info);
bool micband_sf32_storage_find_pending_audio_ex(
    const char *root,
    const char *active_name,
    MicbandSf32FileSkipCallback skip,
    void *context,
    MicbandSf32FileInfo *info,
    bool *scan_complete);
bool micband_sf32_storage_next_recording_mark(const char *root,
                                             uint64_t *start, uint64_t *end);
bool micband_sf32_storage_get_info(const char *root,
                                   const char *growing_name,
                                   MicbandSf32StorageInfo *info);
/* authorized runs under the storage lock just before O_TRUNC. State reads only. */
bool micband_sf32_storage_clear_recordings(
    const char *root, uint32_t generation, bool (*authorized)(uint32_t),
    MicbandSf32StorageClearResult *result);
// Use an empty output handle. mbrec verifies the entire prefix before resuming
// or closing a recovered stream. A public CRC always bars reopening.
bool micband_sf32_storage_open_recording(const char *audio_path, uint32_t prefix_bytes,
                                         MicbandSf32File *file);
typedef enum MicbandSf32PublishResult {
  MICBAND_SF32_PUBLISH_FAILED,
  MICBAND_SF32_PUBLISHED,
  MICBAND_SF32_PUBLISH_DEFERRED
} MicbandSf32PublishResult;
// After closing audio, proof and start. DEFERRED leaves all three for a later boot.
MicbandSf32PublishResult micband_sf32_storage_publish_recording(
    const char *audio_path, uint32_t expected_bytes, uint32_t crc32);
// Recovery only. mbrec must first verify the marker, exact public start
// bytes, name, slot and every audio page. Only an existing empty CRC may be
// filled. Never use as a publication retry in the boot that failed to commit.
bool micband_sf32_storage_finish_recording_publication(const char *audio_path,
                                                       uint32_t expected_bytes,
                                                       uint32_t crc32);
// Name checks run under the storage mutex. No callback may access storage.
// A successful claim reserves the name through unlink and sidecar cleanup.
typedef enum MicbandSf32PruneOrder {
  MICBAND_PRUNE_KEEP = 0, MICBAND_PRUNE_NORMAL, MICBAND_PRUNE_DEFER
} MicbandSf32PruneOrder;
typedef struct {
  bool (*take_changes)(void);
  MicbandSf32PruneOrder (*order)(const char *name);
  bool (*claim)(const char *name);
  void (*release)(void);
} MicbandSf32PrunePolicy;
bool micband_sf32_storage_ensure_free_ex(const char *root, uint32_t min_free_bytes,
                                         const MicbandSf32PrunePolicy *protected_name);
// Read only. 1 enough, 0 low, -1 unavailable.
int micband_sf32_storage_space_status(const char *root, uint32_t min_free_bytes);
// Separate input/output names. 1 candidate, 0 exhausted, -1 scan failure.
int micband_sf32_storage_next_recording_wip(const char *root, const char *after_name,
                                            char *name, size_t name_len);

bool micband_sf32_ble_start(const char *device_name,
                            const char *service_uuid,
                            const char *notify_uuid,
                            const char *control_uuid,
                            MicbandSf32ControlCallback on_control,
                            void *user);
bool micband_sf32_ble_notify(const uint8_t *data, size_t len);
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify(const uint8_t *data, size_t len);
/* Fail closed if the link changed before the actual GATT write. This is used
 * for replies that carry a connection-scoped nonce/token. */
MicbandSf32BleNotifyResult micband_sf32_ble_try_notify_generation(
    const uint8_t *data, size_t len, uint32_t expected_generation);
bool micband_sf32_ble_is_connected(void);
size_t micband_sf32_ble_payload_max(void);
void micband_sf32_ble_poll_control(void);
void micband_sf32_ble_get_status(MicbandSf32BleStatus *status);
/* 清 BLE 协议栈层 bond(配合双击 pair-reset 两层一起清)。 */
void micband_sf32_ble_clear_bonds(void);
/* 设备状态变化时确保断线设备正在广播，供手机后台扫描立即拉起连接。 */
void micband_sf32_ble_ensure_advertising(void);
/* 双击 Re-pair 专用恢复：清残留链路并重播；15s 仍失败最多整机重启一次。 */
void micband_sf32_ble_recover_after_pair_reset(void);
/* 仅在本轮 Re-pair 的新广播/连接已真正恢复后为 true。调用方据此重开配对门。 */
bool micband_sf32_ble_pair_reset_ready(void);
/* 功耗优化 链路档位。fast=7.5ms/latency0(传输/配对);slow=30-50ms/
 * latency4(空闲,唤醒 ~200ms 一次)。按实际参数有界重试, 新连接回 fast。 */
void micband_sf32_ble_set_link_profile(uint32_t generation, bool fast);

/* 电量/充电屏显:JDI 只在充电时显示百分比+图标;墨水屏只显示充电/满电。
 * 墨水屏刷新节奏由调用方限制为插入、拔出、满电状态变化。 */
void micband_sf32_display_set_charging(bool active, uint8_t percent, bool full);

bool micband_sf32_display_start(void);
void micband_sf32_display_update_recording(const MicbandSf32RecordingStatus *status);
void micband_sf32_display_set_wallpaper(const MicbandSf32WallpaperStatus *status);
bool micband_sf32_display_wallpaper_buffer_in_use(const uint16_t *pixels);
/* 中央临时提示:6 位配对码或 Re-pair;NULL/空串=回到连接状态对应的显示。 */
void micband_sf32_display_set_pairing_code(const char *code);
/* JDI repair 手势的原子视觉提交：同一把显示锁内切到未连接并发布 Re-pair，
 * 避免主循环分步更新时出现旧验证码/中间连接帧。V2 不生成中间帧。 */
void micband_sf32_display_show_repair_notice(void);
/* JDI: first successful full-frame presentation of the current code request.
 * 0 means not presented (or superseded). Repainting must not restart its clock.
 * V2 does not use the temporary Re-pair presentation timer. */
uint32_t micband_sf32_display_pairing_presented_at_ms(const char *code);
/* 解绑或双击 repair 后立即进入可配对态;v2 会跳过普通 EPD 节流,
 * 优先显示设备后四位,不经过短暂的 Re-pair 中间画面。 */
void micband_sf32_display_show_pairable_id(void);
/* 已认证连接丢失后, V1 延迟 10s 显示 Waiting. V2 的 W 由应用单独控制,
 * 设备号由 show_pairable_id 请求显示. */
void micband_sf32_display_set_bound_connection(bool active);
void micband_sf32_display_set_business_warning(bool visible);

/* Pure read. No storage or BLE calls while the audio driver lock is held. */
bool micband_sf32_capture_allowed(void);
bool micband_sf32_audio_start(uint32_t sample_rate,
                              uint8_t channels,
                              MicbandSf32PcmCallback on_pcm,
                              void *user);
bool micband_sf32_audio_stop(void);

bool micband_sf32_power_read_battery(MicbandSf32BatteryStatus *status);
/* 功耗优化 NS 降噪已处理帧总数(电力账单占空用;10ms/帧,只增不清)。 */
uint32_t micband_sf32_audio_ns_frames(void);
/* 功耗优化 静音帧跳 NS 的能量门开关(默认开;mbctl ns_gate 可关)。 */
void micband_sf32_audio_set_ns_gate(bool enabled);
bool micband_sf32_audio_ns_gate(void);
/* 登记"最晚何时必须再跑一轮 app_tick",供 enter_idle 收敛睡眠长度。 */
void micband_sf32_power_request_background_work(uint32_t wake_after_ms);
/* 空闲节流:按连接/充电/广播状态自适应休眠,取代 main 里固定的 mdelay(20)。 */
void micband_sf32_power_enter_idle(void);
/* 有在途传输意图时置位,避免空闲被拉长影响传输启动时延。 */
void micband_sf32_power_set_transfer_pending(bool pending);
/* 休眠前关闭显示. V1 关闭 JDI 面板, V2 等待波形结束后让墨水屏深睡. */
void micband_sf32_display_power_off(void);
/* 关电池 ADC 通道。read_battery 每次 enable 却从无 disable —— 睡前关掉这路偏置电流。 */
void micband_sf32_power_release_battery_adc(void);

/* (已移除)物理恢复原监听 KEY1/PA10——本板该脚位无实体按键,功能从未生效;
 * 起双击重置配对改由电源键(PA34)驱动层判定,见 power_key API。 */

/* 充电与低压电源动作. V1 使用片内 PMU, V2 使用外部 LGS4056 的 GPIO 状态. */
bool micband_sf32_charger_init(void);
bool micband_sf32_power_vbus_present(void);
bool micband_sf32_power_charge_full(void);
#ifdef MICBAND_HW_V2
/* UI-only 250ms snapshot from the existing GPIO poll. False means retain UI;
 * never use this faster state for power safety, battery policy or App reports. */
bool micband_sf32_power_charge_ui_snapshot(bool *vbus, bool *full);
#endif
/* 未就绪时低电检查按可能插电处理. V1 初始化失败先快速重试 10 次,
 * 之后每 10 分钟重试一次. V2 配置 GPIO 后就绪. */
bool micband_sf32_power_charger_ready(void);
/* device_diag.chg_ovp 表示 V1 过压闭锁状态, V2 固定为 false. */
bool micband_sf32_power_charge_ovp_latched(void);
/* V1 返回片内 CHG_STATE, 可区分 PRECC/CC/CV/EOC.
 * V2 返回已消抖的 idle/charging/full, 无法细分充电阶段. */
uint8_t micband_sf32_power_charge_hw_state(void);
const char *micband_sf32_power_charge_hw_state_name(uint8_t state);
/* 充电硬件已进入有效供电/满电状态，用来过滤充电器噪声下的 ADC 假低压。 */
bool micband_sf32_power_charge_path_active(void);
/* V1 返回 HAL 配置的恒流值. V2 插电时返回标称 400 mA, 其余返回 0. */
uint32_t micband_sf32_power_charge_cc_applied_ma(void);
/* 主循环调用. V1 维护充电器和过压恢复, V2 更新 GPIO 消抖状态, 两板均记录诊断. */
void micband_sf32_power_charge_poll(void);
/* 不设 RTC 的休眠. 两板可按键唤醒, 仅 V1 可被插电边沿唤醒. */
void micband_sf32_power_shutdown(void);
/* rewake_ms=0 等价于 shutdown. 充电复查使用相对延时, 定时关机则按
 * 持久化的 UTC 截止时间重算剩余时长. 两板都会在唤醒后重新检查开机条件. */
void micband_sf32_power_shutdown_rewake(uint32_t rewake_ms);
/* True from the moment an intentional hibernate sequence starts. The square
 * EPD may legitimately spend longer than the app-stall timeout finishing the
 * current waveform and its final white frame, so watchdogs must not turn that
 * orderly shutdown into a mid-waveform reset. */
bool micband_sf32_power_orderly_shutdown_in_progress(void);
/* 复位风暴断路器计数清零(配对 bootloader bootguard;应用开机成功时调)。 */
void micband_sf32_power_boot_guard_clear(void);
/* 旧版夜间窗口常量. 当前默认时段及已保存的起止分钟由应用层管理. */
#define MICBAND_NIGHT_START_HOUR 23u
#define MICBAND_NIGHT_END_HOUR 7u
#define MICBAND_NIGHT_CLOCK_SANITY_MS 1767225600000ull /* minimum trusted UTC epoch */
/* 普通低电/充电轮询沿用亚秒 256Hz 的 1000s 限制。
 * 定时关机独立使用 1Hz 秒模式，18位计数器足够覆盖完整一天，无中途夜链。 */
#define MICBAND_REWAKE_MAX_MS (1000u * 1000u)
/* 恢复定时休眠意图：截止前提前启动，整轮窗口保持开机；不直接回睡。 */
void micband_sf32_power_night_gate(void);
bool micband_sf32_power_night_begin(uint16_t start_minute, uint16_t end_minute);
bool micband_sf32_power_night_override(uint64_t epoch_ms,
                                     uint16_t start_minute, uint16_t end_minute);
/* After slow screen/audio shutdown, before SD/PSRAM power-off. */
bool micband_sf32_power_rewake_prepare(uint32_t requested_ms,
                                      uint32_t *remaining_ms,
                                      uint32_t *prepared_at_ms, bool *night);
/* Final IRQ-disabled stage: 1Hz WUT, no logging or filesystem/RTOS calls. */
bool micband_sf32_rtc_wut_arm_seconds_raw(uint32_t seconds);
/* 空闲 WFI 钩子:无 PM 框架时空闲线程忙等,钩子使 CPU 进入 WFI;
 * app_init 调一次注册;PM 编入时为空实现(PM 自管)。 */
void micband_sf32_idle_wfi_setup(void);
/* RTC WUT 醒态自检(诊断):武装 WUT sec 秒不休眠,sec+5 秒后串口自报
 * 寄存器,区分"没计数/计了没中断/全通"。mbctl {"type":"rtc_test","sec":30}。 */
void micband_sf32_rtc_selftest(uint32_t sec);
/* RTC WUT 裸武装/解除:绕开 HAL 直接写 CR/WUTR 并回读验证,
 * 避免链接到不写寄存器的 ROM 版本。
 * ms 按 256Hz 亚秒折算,18 位上限 1024s(调用方先按 MICBAND_REWAKE_MAX_MS
 * 钳位)。irq_enable:休眠唤醒路径 true,醒态自检 false。 */
bool micband_sf32_rtc_wut_arm_raw(uint32_t ms, bool irq_enable);
void micband_sf32_rtc_wut_disarm_raw(void);
/* 深 WFI 已因 LCD DMA 半帧/冻屏风险永久禁用；enabled=true 会被明确拒绝，
 * 空闲线程始终使用普通 WFI。保留接口只为兼容既有诊断命令。 */
void micband_sf32_idle_deep_wfi_enable(bool enabled);
/* 时钟漂移检查:tick 推算 epoch 与 RTC 真值,毫秒(正=tick 快)。
 * RTC 秒粒度,|值|<1500ms 视为噪声。mbctl {"type":"drift_check"}。 */
int32_t micband_sf32_clock_drift_ms(void);
/* V1 音频 PLL 默认保持 HAL 的 START 配置. false 仅用于关断调试,
 * 改回 true 不主动恢复寄存器. V2 使用 PDM, 此调用无操作. */
void micband_sf32_audio_pll_keep(bool keep_on);
/* LCPU 睡眠占空测量默认关闭. 开启后电力账单每秒抽样一次 SLP_CTRL. */
uint32_t micband_sf32_lcpu_slp_ctrl(void);
/* V1 的 ADC2 默认保持 HAL 配置, false 仅用于关断调试. V2 无操作. */
void micband_sf32_audio_adc2_keep(bool keep_on);
/* low=true 请求 96MHz, false 请求 240MHz. enable(false) 只阻止新的
 * 降频请求, 已处于低频时需等应用请求升频. */
void micband_sf32_dvfs_request(bool low);
bool micband_sf32_dvfs_is_low(void);
void micband_sf32_dvfs_enable(bool enabled);
/* 间歇采样用 STOP/START 保留线程与设备句柄, 恢复时两板均丢弃两帧瞬态.
 * V1 重新应用 PLL 和 ADC2 策略, 默认保留 HAL 配置. */
bool micband_sf32_audio_pause(void);
bool micband_sf32_audio_resume(void);
/* SD 电源轨控制:只动电源轨;off 后 FS 不可用,调试完
 * 重启恢复。mbctl {"type":"sd_gate","off":0/1}。 */
void micband_sf32_storage_rail(bool on);
/* 主循环每轮检查广播间隔. 未连接时先用 30ms, 满 30s 后切到 300ms.
 * keep_fast 会重置计时, 已连接时预配快档供下次断连使用. */
void micband_sf32_ble_adv_tier_tick(bool keep_fast);
/* 充电态电压虚高补偿(mV):按硬件充电阶段返回应扣除量,用于百分比换算。
 * 电流在内阻上抬高端电压,不扣的话充电中百分比虚胖、一拔线掉一截。
 * 数值为估计值,待设备标定(对拔线前后各读一次即可校)。 */
uint16_t micband_sf32_power_charge_comp_mv(void);

/* 硬件版本(device_status 的 hw 字段;App 端 OTA 按板分发镜像的依据) */
#ifdef MICBAND_HW_V2
#define MICBAND_HW_REV 2
#define MICBAND_HW_REV_STR "2"
#else
#define MICBAND_HW_REV 1
#define MICBAND_HW_REV_STR "1"
#endif

#ifdef MICBAND_HW_V2
/* ===== v2 墨水屏版专属(SCH_v2.0;v1 构建不含以下任何符号) ===== */

typedef enum {
  MICBAND_V2_PLUG_POLL_MARKER_MATCH = 0,
  MICBAND_V2_PLUG_POLL_MARKER_MISSING,
  MICBAND_V2_PLUG_POLL_MARKER_CLOCK_INVALID,
  MICBAND_V2_PLUG_POLL_MARKER_OFF_SCHEDULE,
  MICBAND_V2_PLUG_POLL_MARKER_INVALID,
  MICBAND_V2_PLUG_POLL_MARKER_IO_ERROR,
} MicbandV2PlugPollMarkerResult;

/* 插电轮询哨兵:相关休眠路径在 shutdown_rewake 前用 wake_after_ms
 * 写入预期 RTC 唤醒时刻；启动门读后即删，只有实际时刻落在 ±90s 窗口内
 * 才认作自动 plug-poll 醒。返回 false 时调用方仍可休眠，但下次启动会因
 * marker 缺失而保守放行，不会把按键/异常启动误判成自动轮询。 */
bool micband_sf32_power_v2_plug_poll_marker_store(uint32_t wake_after_ms);
MicbandV2PlugPollMarkerResult micband_sf32_power_v2_plug_poll_marker_consume(
    int64_t *wake_delta_s);

/* app_init 早期检查 .plugpoll. 仅在时刻匹配且未插电时回睡.
 * 若此时测得电压低于 3000 mV, 停止轮询, 否则续写标记并设置 RTC. */
void micband_sf32_power_v2_plug_poll_gate(void);
uint32_t micband_sf32_power_v2_plug_poll_ms(void);

/* V2 GDEH0154E01 驱动. 显示线程通过 platform_port 调用, 仅启用
 * FinSH 的调试构建可使用 epd 串口命令. */
bool micband_sf32_epd_init(void);
typedef enum {
  MICBAND_SF32_EPD_PRESENTED = 0,
  MICBAND_SF32_EPD_THROTTLED,
  MICBAND_SF32_EPD_LOCK_BUSY,
  MICBAND_SF32_EPD_IO_FAILED,
  MICBAND_SF32_EPD_CONTENT_UNKNOWN,
  MICBAND_SF32_EPD_UNSUPPORTED,
} MicbandSf32EpdFlushResult;
/* V2 wallpaper and status rendering. Status-only calls never initiate a full redraw. */
bool micband_sf32_epd_flush_fast_ui(const uint16_t *fb, uint16_t width, uint16_t height,
                                   bool force, bool status_only, bool pair_qr, uint8_t charge,
                                   bool warning, const char *id);
bool micband_sf32_epd_fast_id_state(bool *visible);
#ifdef MICBAND_HW_V2
bool micband_sf32_display_hide_pairable_id(void);
void micband_sf32_display_request_wallpaper_cleanup(void);
bool micband_sf32_app_wallpaper_cleanup_allowed(void);
bool micband_sf32_epd_clean_wallpaper(void);
#endif
/* RGB565 整帧 → 六色量化 → 整屏刷新。阻塞直到面板 BUSY 结束(十几秒量级),
 * 只允许显示线程调用。force=false 时受最小刷新间隔与内容变更检测节流,
 * 返回 true=目标内容已在屏上（含 CRC 相同），false=暂未呈现。失败原因由
 * last_flush_result 区分，以便上层选择短重试、等待冷却或面板级恢复。 */
bool micband_sf32_epd_flush_rgb565(const uint16_t *fb, uint16_t width, uint16_t height,
                                   bool force);
bool micband_sf32_epd_flush_rgb565_status(const uint16_t *fb, uint16_t width,
                                         uint16_t height, bool force, bool warning_visible);
bool micband_sf32_epd_flush_rgb565_overlays(const uint16_t *fb, uint16_t width,
                                          uint16_t height, bool force, bool warning_visible,
                                          bool allow_partial, bool legacy_overlay);
/* V2 charge_state: 0=none, 1=CHG, 2=FULL. Applied after clean quantization. */
bool micband_sf32_epd_flush_rgb565_overlays_with_charge(
    const uint16_t *fb, uint16_t width, uint16_t height, bool force,
    bool warning_visible, bool allow_partial, bool legacy_overlay, uint8_t charge_state);
MicbandSf32EpdFlushResult micband_sf32_epd_flush_warning(bool visible);
MicbandSf32EpdFlushResult micband_sf32_epd_last_flush_result(void);
/* Display-thread query after THROTTLED: remaining physical cooldown, in ms. */
uint32_t micband_sf32_epd_retry_after_ms(void);
/* 深睡 + 引脚置模拟(防 LDO2 断电后经保护二极管反向供电)。与刷新共用
 * lifecycle mutex；hibernate 前必调，重复调用幂等。 */
void micband_sf32_epd_power_off(void);
/* 原子关机事务：等待当前波形结束，按需清白，随后在同一把锁内深睡并释放
 * 引脚；shutdown latch 会拒绝同一运行周期内晚到的显示帧。 */
bool micband_sf32_epd_clear_white_and_power_off(void);
/* 兼容旧调用链。现在等价于上面的原子清白+关屏；其后的 power_off 幂等。 */
bool micband_sf32_epd_clear_white(void);
bool micband_sf32_epd_available(void);

/* 蜂鸣器(PA33→NMOS→4kHz,GPTIM2/pwmt2)。pattern 异步播放,不阻塞调用方。 */
bool micband_sf32_buzzer_init(void);
/* 0=off, 1=low (reduced PWM duty), 2=normal; applies to every pattern. */
bool micband_sf32_buzzer_set_level(uint8_t level);
uint8_t micband_sf32_buzzer_level(void);
typedef enum {
  MICBAND_BUZZ_BOOT = 0,     /* 开机完成:短-短 */
  MICBAND_BUZZ_SHUTDOWN,     /* 关机/低电关机:长 */
  MICBAND_BUZZ_PAIRING,      /* 配对码亮出:短-短-短 */
  MICBAND_BUZZ_BOUND,        /* 绑定/认证成功:短 */
  MICBAND_BUZZ_LOW_BATT,     /* 低电告警:长-长 */
  MICBAND_BUZZ_IDEA_ON,      /* 速记开始:两短(v2 墨水屏替代光圈提示) */
  MICBAND_BUZZ_IDEA_OFF,     /* 速记结束:一短促 */
  MICBAND_BUZZ_REPAIR,       /* 双击 repair 已受理:单次明显长音 */
  MICBAND_BUZZ_WARNING,      /* 业务连续不可用:每轮单短音 */
} MicbandBuzzPattern;
void micband_sf32_buzzer_play(MicbandBuzzPattern pattern);
/* 生产调用使用 tagged 版本,串口输出 seq/time/pattern/source 便于追踪触发源;
 * 播放请求由蜂鸣器模块串行排队。 */
void micband_sf32_buzzer_play_tagged(MicbandBuzzPattern pattern, const char *source);
/* 同步版:播完才返回(仅关机路径用,防 hibernate 把还没响的提示吞掉) */
void micband_sf32_buzzer_play_blocking(MicbandBuzzPattern pattern);
void micband_sf32_buzzer_play_blocking_tagged(MicbandBuzzPattern pattern,
                                              const char *source);
/* 只有明确检测到物理电源键唤醒/仍按下时返回 true；RTC、自动恢复、异常及
 * 无法分类的启动一律 false（静音优先）。platform_init 会先打印原始指纹。 */
bool micband_sf32_boot_sound_allowed(void);
#endif /* MICBAND_HW_V2 */

#ifdef __cplusplus
}
#endif
