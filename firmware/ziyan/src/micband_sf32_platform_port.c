#include "micband_sf32_platform.h"
#include "micband_link_policy.h"
#include "micband_ack_ledger.h"
#include "micband_charge_diag.h"
#include "micband_night_config.h"
#include "micband_night_wake.h"
#include "micband_storage_clear_policy.h"
#include "micband_device_id.h"
#include "micband_pair_qr.h"
#include "micband_sf32_auth.h"
extern int micband_ota_session_active(void);
#include "bsp_board.h"

#include <rtdevice.h>
#include <rtthread.h>
#ifndef MICBAND_HW_V2
#include "drv_lcd.h"
#endif

#include <dfs_fs.h>
#include <dfs_posix.h>
#include <drivers/audio.h>
#include <drivers/adc.h>
#include <errno.h>
#include <fcntl.h>
#include <stdarg.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#include "bf0_hal.h"
#include "bf0_hal.h"
#include "mem_section.h"
#include "att.h"
#include "bf0_ble_common.h"
#ifdef BSP_BLE_SERIAL_TRANSMISSION
#include "bf0_sibles_serial_trans_service.h"  // BLE OTA:DFU 承载传输
#endif
#include "bf0_ble_gap.h"
#include "bf0_ble_gatt.h"
#include "bf0_hal_audcodec.h"
#include "bf0_hal_audprc.h"
#ifdef PKG_USING_WEBRTC
// 设备端实时降噪:WebRTC ANS 定点版(SDK external/WebRTC_audio_processing)。
// 采集线程逐 10ms/160 采样帧过 WebRtcNsx_Process 后再交 Opus 编码;只编 NS
// (AGC 关避免远场抽气感,AEC_NULL——录音无回放无回声),见 proj.conf。
#include "webrtc/modules/audio_processing/ns/include/noise_suppression_x.h"
#endif
#include "bf0_sibles.h"
#include "bf0_sibles_advertising.h"
#include "bf0_sibles_nvds.h"
#include "ble_connection_manager.h"
#include "bf0_sibles_internal.h"

#define LOG_TAG "micband"
#include "log.h"

/* Production V2 iOS 18 discovery compatibility: advertise as generally
 * discoverable while preserving the existing UUID/name split and GATT wire
 * protocol. */
uint8_t sibles_advertising_disc_mode_get(void) {
  return GAPM_ADV_MODE_GEN_DISC;
}

#define SERIAL_UUID_16(x) {((uint8_t)((x) & 0xff)), ((uint8_t)((x) >> 8))}
#define MICBAND_AUDIO_CODEC_DEVICE_NAME "audcodec"
#define MICBAND_AUDIO_PRC_DEVICE_NAME "audprc"
#define MICBAND_AUDIO_READ_SAMPLES 160
// 8K:WebRtcNsx_Process 内部谱分析栈上局部数组较大,4K 会溢(随 ANS 加倍)
#define MICBAND_AUDIO_THREAD_STACK 8192
#define MICBAND_AUDIO_THREAD_PRIORITY 18
#define MICBAND_AUDIO_THREAD_TICK 10
// 录音增益:仅使用数字音量 g_adc_volume=30dB。
// 不要修改模拟 PGA:ADC1_CFG1.GC 的 3 位段编码无公开数据手册,
// 写入未验证值会切断/失配 ADC 前端;如需调整模拟增益,应在硬件上逐值验证。
// 数字 30dB 为可听配置;近讲峰值偶有削顶,远场佩戴是主场景。
// 量程 g_adc_volume -36..+54;每次启动覆写,压过 audio-para 加载。
#define MICBAND_MIC_CODEC_GAIN_DB 30
extern int8_t g_adc_volume; // SDK rtos/rtthread/bsp/sifli/drivers/drv_audprc.c
#ifdef MICBAND_HW_V2
/* v2:双 PDM 麦(LMD4737T261)共线,drv_pdm_audio 注册的 rt-audio 设备。
 * 阶段1 只采左声道 = 主麦(L/R 接地,右下位);右声道降噪麦留给双麦算法阶段2。 */
#define MICBAND_AUDIO_PDM_DEVICE_NAME "pdm1"
/* PDM 数字增益(dB;驱动 AUDIO_CTL_SETVOLUME 语义,范围 -30..+90,内部换算
 * HAL 0-255 码)。新麦 LMD4737T261 灵敏度 -26dBFS/SNR 60dB,与 v1 模拟链路不同。
 * 当前取 70dB(reg=100,约占量程 83%),上限 90;纯数字路径,不涉及模拟 PGA。 */
#define MICBAND_MIC_PDM_GAIN_DB 70
#endif
#define MICBAND_SD_DEVICE_NAME "sd0"
#define MICBAND_SD_MOUNT_POINT "/"
#define MICBAND_SD_RECOVERY_WAIT_MS 100
#define MICBAND_BLE_CHUNK_DELAY_MS 0
#define MICBAND_BLE_QUEUE_RETRY_DELAY_MS 1
#define MICBAND_BLE_QUEUE_TIMEOUT_MS 5000
#define MICBAND_BLE_STATS_INTERVAL_MS 2000
#define MICBAND_BLE_NOTIFY_SPACING_MS 2
#define MICBAND_DISPLAY_REFRESH_MS 3000
#define MICBAND_DISPLAY_THREAD_STACK 4096
#ifdef MICBAND_HW_V2
#define MICBAND_DISPLAY_THREAD_PRIORITY 27
#else
/* This RT-Thread restores mutex.original_priority at unlock, even after an
 * explicit CHANGE_PRIORITY while a mutex is held. A dynamic boost ledger can
 * therefore disagree with the scheduler. JDI uses fixed priority 19, equal to
 * the encoder: RTOS time slicing gives both runnable threads CPU time. Audio
 * capture stays strictly higher at 18; its short driver pipe is not protected
 * by the larger app-level recording ring. Display blocks on render_sem when
 * idle, yields between frames, and backs off on failure. */
#define MICBAND_DISPLAY_THREAD_PRIORITY 19
#if MICBAND_DISPLAY_THREAD_PRIORITY <= MICBAND_AUDIO_THREAD_PRIORITY
#error "JDI display must stay below audio capture priority (larger RTOS number)"
#endif
#endif
/* Preserve the existing V2 interaction boost/return-to-27 policy. */
#define MICBAND_DISPLAY_BOOST_PRIORITY 17
#define MICBAND_DISPLAY_THREAD_TICK 10
#define MICBAND_DISPLAY_MIN_WIDTH 120
#define MICBAND_DISPLAY_MIN_HEIGHT 80
#define MICBAND_DISPLAY_BUFFER_LINES 16
#define MICBAND_RGB565(r, g, b) \
  (uint16_t)((((uint16_t)(r) & 0xf8) << 8) | (((uint16_t)(g) & 0xfc) << 3) | ((uint16_t)(b) >> 3))
#define MICBAND_MIN_VALID_EPOCH_MS 1704067200000ULL
#define MICBAND_MAX_VALID_EPOCH_MS 4102444800000ULL
#define MICBAND_BATTERY_ADC_DEVICE_NAME "bat1"
#define MICBAND_BATTERY_ADC_CHANNEL 7
#define MICBAND_BATTERY_VBAT_FACTOR_X100 201

#ifdef RT_USING_SPI_MSD
extern int rt_spi_msd_init(void);
#endif

enum MicbandAttIndex {
  MICBAND_ATT_SERVICE,
  MICBAND_ATT_NOTIFY_CHAR,
  MICBAND_ATT_NOTIFY_VALUE,
  MICBAND_ATT_NOTIFY_CCCD,
  MICBAND_ATT_CONTROL_CHAR,
  MICBAND_ATT_CONTROL_VALUE,
  MICBAND_ATT_COUNT
};

static uint8_t g_service_uuid[ATT_UUID_128_LEN] = {
    0xf0, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
    0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12,
};

static struct attm_desc_128 g_att_db[MICBAND_ATT_COUNT] = {
    {SERIAL_UUID_16(ATT_DECL_PRIMARY_SERVICE), BLE_GATT_PERM_READ_ENABLE, 0, 0},
    {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), BLE_GATT_PERM_READ_ENABLE, 0, 0},
    {{0xf1, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
      0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12},
     BLE_GATT_PERM_READ_ENABLE | BLE_GATT_PERM_NOTIFY_ENABLE,
     BLE_GATT_VALUE_PERM_UUID_128 | BLE_GATT_VALUE_PERM_RI_ENABLE,
     244},
    {SERIAL_UUID_16(ATT_DESC_CLIENT_CHAR_CFG),
     BLE_GATT_PERM_READ_ENABLE | BLE_GATT_PERM_WRITE_REQ_ENABLE,
     BLE_GATT_VALUE_PERM_RI_ENABLE,
     2},
    {SERIAL_UUID_16(ATT_DECL_CHARACTERISTIC), BLE_GATT_PERM_READ_ENABLE, 0, 0},
    {{0xf2, 0xde, 0xbc, 0x9a, 0x78, 0x56, 0x34, 0x12,
      0x78, 0x56, 0x34, 0x12, 0x78, 0x56, 0x34, 0x12},
     BLE_GATT_PERM_READ_ENABLE | BLE_GATT_PERM_WRITE_REQ_ENABLE |
         BLE_GATT_PERM_WRITE_COMMAND_ENABLE,
     BLE_GATT_VALUE_PERM_UUID_128 | BLE_GATT_VALUE_PERM_RI_ENABLE,
     244},
};

typedef enum {
  MICBAND_ADV_IDLE = 0,
  MICBAND_ADV_STARTING,
  MICBAND_ADV_ACTIVE,
  MICBAND_ADV_STOPPING,
  MICBAND_ADV_AUTO_RESTART_WAIT,
} MicbandAdvertisingState;

typedef struct {
  bool power_on;
  bool connected;
  bool notify_enabled;
  uint8_t conn_idx;
  uint8_t peer_address[6];
  uint8_t peer_address_type;
  uint16_t mtu;
  uint16_t conn_interval;
  uint16_t conn_latency;
  uint32_t notify_success_count;
  uint32_t notify_queue_full_count;
  uint32_t notify_last_log_ms;
  uint32_t next_notify_ms;
  uint32_t tx_window_start_ms;
  uint32_t tx_window_bytes;
  uint32_t tx_last_success_ms;
  uint32_t tx_rate_x10_kbps;
  sibles_hdl service_handle;
  rt_mailbox_t mailbox;
  MicbandSf32ControlCallback on_control;
  void *control_user;
  char device_name[32];
  /* 设备 ID 尾缀:与 BLE 名同源的最后两字节,紧凑显示为 4 位十六进制
   * (如 1265/B587),便于未绑定时直接识别要在手机上选择的设备。 */
  char id_suffix[8];
  bool advertising_initialized;
  /* 广播自愈:跟踪真实广播态 + 看门狗节流。App 异常终止时广播可能未恢复,
   * 看门狗负责重新拉起重播,避免设备无法被发现。 */
  volatile bool advertising_active;
  /* start/stop 均为异步操作。bool 无法区分“尚未开始”“正在启停”和“等待 SDK
   * 自动恢复”，会让 repair、充电上报与看门狗重复发射频命令。 */
  volatile MicbandAdvertisingState advertising_state;
  uint32_t advertising_state_since_ms;
  uint32_t adv_watchdog_last_ms;
  /* 断链看门狗:对端异常消失(App 被杀/手机重启)时协议栈可能收不到断链事件,
   * connected 恒真会挡住广播看门狗,设备无法被发现,传输泵持续收到 queue-full。 */
  uint32_t notify_try_last_ms;   /* 最近一次真实发送尝试(判"泵仍在推") */
  /* 断链判定需要链路确实失效的证据:健康空闲连接本来就可能长时间没有成功发送。
   * 中心仍在写控制帧说明链路活着,这是比"发不出去"更可靠的活性证据。 */
  uint32_t rx_last_ms;           /* 最近一次收到中心控制帧的时刻 */
  uint32_t cccd_wait_since_ms;   /* 已连接但 CCCD 未使能的起点(0=已使能/未连) */
  uint32_t cccd_disconnect_requested_ms; /* BT LINK 断链请求发出时刻(0=未请求) */
  uint32_t connected_since_ms;   /* 本次连接建立时刻(连接后从未成功过的基线) */
  uint32_t zombie_kick_last_ms;  /* 主动断链节流 */
  uint32_t conn_generation;      /* 每连接建立 +1,认证会话据此复位 */
  /* 断链恢复:ble_gap_disconnect 对"控制器侧已断、host 态残留"无效时,
   * 转为本地 resync;普通广播异常只节流重试并告警,不触发整机重启。 */
  uint32_t zombie_kick_count;    /* 连续主动断链次数(达上限转本地 resync) */
  uint32_t adv_stuck_since_ms;   /* 广播持续起不来的起点(超阈值只告警;0=不卡) */
  uint32_t adv_retry_interval_ms; /* 重拉间隔,失败即翻倍(0=用基础值;见下方退避说明) */
} MicbandBleEnv;

typedef struct {
  volatile bool running;
  volatile bool thread_alive;
  rt_device_t prc_device;
  rt_device_t codec_device;
  rt_thread_t thread;
  rt_sem_t ready;
  int prc_stream;
  int codec_stream;
  MicbandSf32PcmCallback on_pcm;
  void *user;
  /* 嗅探暂停恢复:resume 后丢弃的帧数——codec 重启有 pop/直流
   * 瞬态,喂给能量门会假命中。2 帧=20ms,远小于 1s 嗅探周期。 */
  volatile uint8_t discard_frames;
  int16_t read_buf[MICBAND_AUDIO_READ_SAMPLES];
} MicbandAudioEnv;

typedef struct {
  bool running;
  bool available;
  rt_device_t lcd;
  rt_thread_t thread;
  rt_mutex_t mutex;
  rt_sem_t lcd_flush_sem;
  rt_sem_t render_sem;
  struct rt_device_graphic_info info;
  uint16_t *buffer;
  uint16_t width;
  uint16_t height;
  uint16_t buffer_lines;
  uint16_t render_y;
  uint16_t render_lines;
  bool rotate;  /* 整屏 CCW 90°(方形面板才启用;JDI 无硬件旋转位) */
  MicbandSf32RecordingStatus recording;
  MicbandSf32WallpaperStatus wallpaper;
  const uint16_t *rendering_wallpaper_pixels;
  bool wallpaper_dirty;
  /* 只有当前连接已经通过绑定认证时才隐藏中央提示。未绑定、未连接或认证尚未
   * 完成均显示设备后四位；pairing_message 非空时优先显示配对码/Re-pair。 */
  bool bound_connection_active;
  /* Only V1 delays the Waiting overlay. Authentication is cleared immediately. */
  bool bound_disconnect_pending;
  uint32_t bound_disconnect_since_ms;
  /* v2 墨水屏断电保留上一帧。绑定设备冷启动且没有安排首帧时，逻辑上
   * 先进入重连宽限不代表物理屏已经是“无浮层”的当前画面；首次认证成功
   * 必须清一次旧 Waiting/CHG。已有最新帧排队或在刷时与其合并，避免二刷。 */
  bool retained_frame_unverified;
  bool business_warning_visible;
  char pairing_message[12];
  /* Only the rendering thread owns the encoded symbol and its cache key. */
  MicbandPairQr pair_qr;
  char qr_id[5];
  /* 充电角标:仅插电时显示电量/充电态,拔电后下一帧立即清除。 */
  bool charging_active;
  bool battery_status_available;
  uint8_t charging_percent;
  bool charging_full;
  bool status_dirty;
  /* EPD 请求合并:状态始终只保留最新快照;reason/代号用于串口诊断。 */
  bool force_refresh;
  uint32_t refresh_reason_mask;
  uint32_t desired_generation;
  uint32_t presented_generation;
  bool frame_in_progress;
  bool ota_paused;
  /* Every panel gets a bounded retry budget for the exact frame generation
   * that physically failed. A newer state change starts a fresh generation so
   * an old charging frame can never park a later repair/pairing request. */
  uint32_t render_retry_generation;
  uint8_t render_retry_count;
  bool render_retry_parked;
#ifdef MICBAND_HW_V2
  /* Explicit ID intent is separate from authentication and physical output. */
  bool pairable_id_requested;
  bool pairable_id_presented;
  bool pairable_id_inflight;
  bool pair_qr_may_show; /* Includes in-flight/uncertain panels until a known clear. */
  bool pairable_id_dismissed;
  bool wallpaper_cleanup_pending;
  /* Pair/repair is not a historical frame queue: it is a persistent promise
   * that the latest composed state must reach the physical EPD. */
  uint32_t urgent_generation;
  uint8_t urgent_retry_count;
  bool urgent_retry_parked;
  uint8_t io_recovery_attempts;
  bool io_recovery_scheduled;
  uint32_t io_recovery_due_ms;
#else
  uint32_t pairing_generation;
  uint32_t pairing_presented_at_ms;
#endif
} MicbandDisplayEnv;

#define MICBAND_DISPLAY_REASON_WALLPAPER (1u << 0)
#define MICBAND_DISPLAY_REASON_PAIRING   (1u << 1)
#define MICBAND_DISPLAY_REASON_LINK      (1u << 2)
#define MICBAND_DISPLAY_REASON_CHARGE    (1u << 3)
#define MICBAND_DISPLAY_REASON_INTERACT  (1u << 4)
#define MICBAND_DISPLAY_REASON_WARNING   (1u << 5)
#define MICBAND_DISPLAY_REASON_BOOT      (1u << 6)
#define MICBAND_DISPLAY_REASON_ID        (1u << 7)
#define MICBAND_JDI_WAITING_GRACE_MS     10000u
/* The SDK itself allows a draw to run for 500ms. The outer owner wait must not
 * time out first and convert a valid completion into a late callback. */
#define MICBAND_JDI_LCD_WAIT_MS          650u
#define MICBAND_JDI_TIMEOUT_MODE         2u
#define MICBAND_JDI_RECOVERY_COOLDOWN_MS 250u
#define MICBAND_JDI_RECOVERY_MAX         3u
#define MICBAND_JDI_AUTO_RETRY_MAX       6u
#define MICBAND_V2_IO_RETRY_MAX           2u
#define MICBAND_V2_IO_RECOVERY_MAX        3u
#define MICBAND_V2_LOCK_RETRY_MS          1000u

/* 整屏旋转影子帧:内容照常按带渲染进此整帧(PSRAM),末带后按
 * CCW 映射 dst(x,yd)=src(W-1-yd, x) 转置回带缓冲送屏。内容层零改动,
 * 壁纸/文字/配对码/灵感圈全部自动跟随。 */
#define MICBAND_DISPLAY_SHADOW_MAX_PIXELS (240 * 240)
static uint16_t g_display_shadow[MICBAND_DISPLAY_SHADOW_MAX_PIXELS]
    L2_RET_BSS_SECT(micband_display_shadow);
/* 整帧一次性刷屏输出缓冲:flush_rotated 先把整个影子帧转置到这里
 * (纯 CPU 无 LCD 交互),再大块连续 DMA 刷出——消除逐带"转置+DMA等待"交替
 * 造成的可见扫描拖沓,琥珀圈四边近乎同时亮/灭。+115KB PSRAM(8MB 充裕)。
 * v2 墨水屏不走转置 DMA 路径(EPD 模块自带 4bpp 帧缓冲),不编译此缓冲。 */
#ifndef MICBAND_HW_V2
static uint16_t g_display_rot_out[MICBAND_DISPLAY_SHADOW_MAX_PIXELS]
    L2_RET_BSS_SECT(micband_display_rot_out);
#endif
/* 每次 DMA 刷屏的最大行数:80 行 = 38.4KB,3 块覆盖 240 行,均在 16 位 DMA
 * 计数上限内;块间无 CPU 间隙,整屏 ~一次快速扫描内更新。 */
#define MICBAND_DISPLAY_FLUSH_LINES 80

static MicbandBleEnv g_ble;
static MicbandAudioEnv g_audio;
static rt_mutex_t g_audio_lock;
static MicbandDisplayEnv g_display;
#ifndef MICBAND_HW_V2
typedef enum {
  MICBAND_JDI_DRIVER_HEALTHY = 0,
  MICBAND_JDI_DRIVER_RECOVERY_NEEDED,
  MICBAND_JDI_DRIVER_PARKED,
} MicbandJdiDriverState;

static MicbandJdiDriverState g_jdi_driver_state;
static uint8_t g_jdi_draw_query_failures;
static uint8_t g_jdi_recovery_attempts;
static uint32_t g_jdi_recovery_last_ms;
/* close/open is only allowed after the SDK has reported DRAW_ERR. That proves
 * its 500ms draw wait has ended; otherwise a synchronous close could sit behind
 * an actually stuck LCD task and starve the whole system. */
static bool g_jdi_recovery_safe;
static bool g_jdi_lcd_open;
#endif
#ifdef MICBAND_HW_V2
static int g_boot_power_mode_snapshot;
static uint32_t g_boot_wsr_snapshot;
static uint32_t g_boot_wer_snapshot;
static uint32_t g_boot_rtc_isr_snapshot;
static int g_boot_power_key_level_snapshot;
static bool g_boot_user_initiated;
#endif
/* 只有一次物理 Re-pair 手势能武装一次整机重启；普通 waiting/广播故障不重启。 */
static uint32_t g_pair_repair_started_ms;
static bool g_pair_repair_reboot_armed;
/* repair 恢复必须跟随真实 BLE 事件：已连接先等 DISCONNECTED；已广播先
 * stop，等 STOPPED 后再由主线程 start。禁止伪造 host 状态后重复 start。 */
static bool g_pair_repair_disconnect_pending;
static uint32_t g_pair_repair_disconnect_requested_ms;
static bool g_pair_repair_adv_restart_pending;
static bool g_pair_repair_adv_stop_observed;
static uint32_t g_pair_repair_adv_stop_requested_ms;
typedef enum {
  MICBAND_PAIR_BOND_CLEAR_IDLE = 0,
  MICBAND_PAIR_BOND_CLEAR_PENDING,
  MICBAND_PAIR_BOND_CLEAR_CONFIRMED,
  MICBAND_PAIR_BOND_CLEAR_FAILED,
} MicbandPairBondClearState;
/* connection-manager completion arrives on the BLE event thread; repair-ready
 * is polled by the app thread, so the cross-thread state must not be cached. */
static volatile MicbandPairBondClearState g_pair_repair_bond_clear_state =
    MICBAND_PAIR_BOND_CLEAR_IDLE;
/* 15s 到点时若正在速记或 EPD 正处于真实整帧，只记一次延后日志；
 * 安全条件恢复后的下一个 BLE 维护 tick 执行本次唯一的重启兜底。 */
static bool g_pair_repair_reboot_deferred_for_recording;
static bool g_pair_repair_reboot_deferred_for_display;
SIBLES_ADVERTISING_CONTEXT_DECLAR(g_micband_advertising_context);

static bool micband_pair_repair_complete_if_ready(void);

static void micband_advertising_state_set(MicbandAdvertisingState state) {
  g_ble.advertising_state = state;
  const uint32_t now_ms = rt_tick_get_millisecond();
  g_ble.advertising_state_since_ms = now_ms == 0 ? 1 : now_ms;
}

#ifndef MICBAND_HW_V2
static bool micband_display_pairing_ack_matches(uint32_t frame_generation,
                                                uint32_t current_generation,
                                                const char *frame_code,
                                                const char *current_code) {
  return frame_generation != 0 && frame_generation == current_generation &&
         frame_code[0] != 0 && strcmp(frame_code, current_code) == 0;
}

#endif

/* The display mutex protects both parts of the published visual ID. */
static bool micband_display_qr_ready(void) {
  return g_display.width == 240 && g_display.height == 240 &&
      g_ble.id_suffix[4] == 0 && strspn(g_ble.id_suffix, "0123456789ABCDEF") == 4u &&
      memcmp(g_ble.device_name, "Micband-", 8u) == 0 &&
      memcmp(g_ble.device_name + 8, g_ble.id_suffix, 5u) == 0;
}

static void micband_display_request_locked(uint32_t reason, bool force) {
  /* A new user/link/charge request gets a fresh bounded attempt after an old
   * generation was parked. It does not re-enable the old 1Hz failure loop. */
  if (g_display.render_retry_parked) {
    g_display.render_retry_parked = false;
    g_display.render_retry_count = 0;
  }
#ifndef MICBAND_HW_V2
  if (g_jdi_driver_state == MICBAND_JDI_DRIVER_PARKED) {
    g_jdi_driver_state = MICBAND_JDI_DRIVER_RECOVERY_NEEDED;
    g_jdi_recovery_attempts = 0;
  }
#endif
  g_display.status_dirty = true;
  g_display.refresh_reason_mask |= reason;
  g_display.force_refresh = g_display.force_refresh || force;
  g_display.desired_generation += 1u;
  if (g_display.desired_generation == 0) g_display.desired_generation = 1;
#ifdef MICBAND_HW_V2
  g_display.io_recovery_attempts = 0;
  g_display.io_recovery_scheduled = false;
  g_display.render_retry_generation = 0;
  g_display.render_retry_count = 0;
  g_display.urgent_retry_count = 0;
  /* An exhausted urgent generation is parked so it cannot retry forever.
   * A genuinely newer state (including a later plug/unplug/full edge) must not
   * be blocked behind that historical promise: retire the old urgent promise,
   * then let the newly composed frame use the normal bounded I/O budget. The
   * urgent wrapper below will immediately establish a fresh urgent promise for
   * repair/pairing/wallpaper/link events, so their priority is unchanged. */
  if (g_display.urgent_retry_parked && g_display.urgent_generation != 0 &&
      g_display.desired_generation != g_display.urgent_generation) {
    g_display.urgent_generation = 0;
    g_display.urgent_retry_count = 0;
    g_display.urgent_retry_parked = false;
  }
#endif
  micband_diag_event(MICBAND_DIAG_FRAME_REQUEST, reason,
                    g_display.desired_generation, force);
}

#ifdef MICBAND_HW_V2
static void micband_display_request_urgent_locked(uint32_t reason) {
  /* Only QR entry/replacement or removal needs a new pairing foundation.
   * The ordinary four-digit overlay remains status-only. */
  if ((reason & MICBAND_DISPLAY_REASON_ID) &&
      (g_display.pair_qr_may_show ||
       (g_display.pairable_id_requested && micband_display_qr_ready()))) {
    reason |= MICBAND_DISPLAY_REASON_PAIRING;
  }
  micband_display_request_locked(reason, true);
  /* Only a new urgent event may reopen an urgent generation that exhausted
   * its physical EPD retry budget. An ordinary charge/link sample must not
   * accidentally replay a failed repair frame another six times. */
  g_display.urgent_generation = g_display.desired_generation;
  g_display.urgent_retry_count = 0;
  g_display.urgent_retry_parked = false;
}

/* Generation zero is reserved as "none". desired_generation skips zero on
 * wrap, so signed deltas give correct ordering across UINT32_MAX -> 1. */
static bool micband_display_generation_after(uint32_t a, uint32_t b) {
  return (int32_t)(a - b) > 0;
}

static bool micband_display_generation_at_or_after(uint32_t a, uint32_t b) {
  return (int32_t)(a - b) >= 0;
}

static void micband_display_v2_priority(bool urgent) {
  if (!g_display.running || !g_display.thread) return;
  rt_uint8_t priority = urgent
      ? MICBAND_DISPLAY_BOOST_PRIORITY
      : MICBAND_DISPLAY_THREAD_PRIORITY;
  rt_thread_control(g_display.thread, RT_THREAD_CTRL_CHANGE_PRIORITY, &priority);
}

static uint32_t micband_display_v2_retry_delay(uint8_t attempt) {
  static const uint16_t delays_ms[] = {100u, 250u, 500u, 1000u};
  const uint8_t count = (uint8_t)(sizeof(delays_ms) / sizeof(delays_ms[0]));
  const uint8_t index = attempt == 0 ? 0 : (attempt - 1u < count ? attempt - 1u : count - 1u);
  return delays_ms[index];
}

static uint32_t micband_display_v2_recovery_delay(uint8_t attempt) {
  static const uint32_t delays_ms[MICBAND_V2_IO_RECOVERY_MAX] = {
      30000u, 120000u, 600000u};
  return delays_ms[attempt];
}
#endif

static uint64_t g_epoch_base_ms;
static uint32_t g_epoch_base_tick_ms;
static rt_mutex_t g_storage_mutex;

static rt_adc_device_t g_battery_adc;

/* 空闲节流:有在途传输意图时不拉长空闲,见 enter_idle。 */
static volatile bool g_transfer_pending_hint = false;

typedef struct {
  uint16_t millivolt;
  uint8_t percent;
} MicbandBatteryPoint;

static const MicbandBatteryPoint k_battery_curve[] = {
    {4250, 100}, {4150, 95}, {4050, 88}, {3950, 78}, {3850, 66},
    {3780, 55},  {3710, 45}, {3650, 35}, {3570, 25}, {3450, 14},
    {3300, 7},   {3100, 3},  {2750, 0},
};

static uint8_t battery_percent_from_mv(uint16_t millivolt) {
  const size_t count = sizeof(k_battery_curve) / sizeof(k_battery_curve[0]);
  if (millivolt >= k_battery_curve[0].millivolt) return 100;
  if (millivolt <= k_battery_curve[count - 1].millivolt) return 0;

  for (size_t i = 1; i < count; ++i) {
    const MicbandBatteryPoint high = k_battery_curve[i - 1];
    const MicbandBatteryPoint low = k_battery_curve[i];
    if (millivolt <= high.millivolt && millivolt >= low.millivolt) {
      const uint32_t span_mv = high.millivolt - low.millivolt;
      const uint32_t span_pct = high.percent - low.percent;
      if (span_mv == 0) return low.percent;
      const uint32_t pct =
          low.percent + ((uint32_t)(millivolt - low.millivolt) * span_pct + span_mv / 2) / span_mv;
      return pct > 100 ? 100 : (uint8_t)pct;
    }
  }
  return 0;
}

/* STORAGE_SLOW operation: 1=open-write, 2=open-append, 3=open-read, 4=write,
 * 5=read, 6=seek, 7=sync, 8=close, 9=remove, 10=rename, 11=exists,
 * 12=pending-audio scan, 13=space cleanup. Bit 8 marks the display thread.
 * wait and hold are wall times (hold includes I/O and any scheduler delay),
 * not a claim that all elapsed time was spent on the physical SD bus. */
#ifndef MICBAND_HW_V2
static uint32_t g_storage_diag_op;
static uint32_t g_storage_diag_wait_ms;
static uint32_t g_storage_diag_acquired_ms;
static uint32_t g_storage_diag_depth;
#endif

static bool storage_lock(uint32_t op) {
  if (!g_storage_mutex) return true;
#ifndef MICBAND_HW_V2
  const uint32_t requested_ms = rt_tick_get_millisecond();
#else
  (void)op;
#endif
  if (rt_mutex_take(g_storage_mutex, RT_WAITING_FOREVER) != RT_EOK) return false;
#ifndef MICBAND_HW_V2
  if (g_storage_diag_depth++ == 0) {
    g_storage_diag_acquired_ms = rt_tick_get_millisecond();
    g_storage_diag_wait_ms = g_storage_diag_acquired_ms - requested_ms;
    g_storage_diag_op = op | (rt_thread_self() == g_display.thread ? 0x100u : 0u);
  }
#endif
  return true;
}

static void storage_unlock(void) {
  if (!g_storage_mutex) return;
#ifndef MICBAND_HW_V2
  const uint32_t op = g_storage_diag_op;
  const uint32_t wait_ms = g_storage_diag_wait_ms;
  const uint32_t hold_ms = rt_tick_get_millisecond() - g_storage_diag_acquired_ms;
  const bool outermost = g_storage_diag_depth != 0 && --g_storage_diag_depth == 0;
#endif
  rt_mutex_release(g_storage_mutex);
#ifndef MICBAND_HW_V2
  if (outermost && (wait_ms > 50u || hold_ms > 50u)) {
    micband_diag_event(MICBAND_DIAG_STORAGE_SLOW, op, wait_ms, hold_ms);
  }
#endif
}

/* 存储断路器:SPI 连续失败时保护主循环。drv_spi 解卡补丁
 * (patch-sdk-spi-unwedge)修复 HAL 锁泄漏;本层处理其他连续失败:
 * streak≥16 开闸,冷却期内所有存储调用立即失败、不碰总线,保证
 * poll_low_battery/night_shutdown 等主循环任务仍可运行。
 * 冷却 30s 后半开放行一次探测,成功即闭合,再失败翻倍(封顶 10min)。
 * 只有写路径/已开句柄的 IO 失败计入 streak;open_read/exists 的 ENOENT
 * 是正常业务,不计。 */
static volatile uint32_t g_storage_fail_streak = 0;
static volatile uint32_t g_storage_breaker_until_ms = 0;
static uint32_t g_storage_breaker_cooldown_ms = 0;
static uint32_t g_storage_breaker_trips = 0;

static bool storage_breaker_blocked(void) {
  const uint32_t until = g_storage_breaker_until_ms;
  if (until == 0) return false;
  if ((int32_t)(until - micband_sf32_millis()) > 0) return true;
  g_storage_breaker_until_ms = 0; /* 半开:放行探测,若又连续失败会再跳闸 */
  g_storage_fail_streak = 0;
  rt_kprintf("[micband] storage breaker half-open (trip #%lu)\n",
             (unsigned long)g_storage_breaker_trips);
  return false;
}

static void storage_note_result(bool ok) {
  if (ok) {
    g_storage_fail_streak = 0;
    g_storage_breaker_cooldown_ms = 0; /* 真实成功=痊愈,冷却档位复位 */
    return;
  }
  g_storage_fail_streak += 1;
  if (g_storage_fail_streak < 16 || g_storage_breaker_until_ms != 0) return;
  g_storage_breaker_cooldown_ms =
      g_storage_breaker_cooldown_ms == 0
          ? 30u * 1000u
          : (g_storage_breaker_cooldown_ms >= 5u * 60u * 1000u
                 ? 10u * 60u * 1000u
                 : g_storage_breaker_cooldown_ms * 2u);
  uint32_t until = micband_sf32_millis() + g_storage_breaker_cooldown_ms;
  if (until == 0) until = 1;
  g_storage_breaker_until_ms = until;
  g_storage_breaker_trips += 1;
  rt_kprintf("[micband] storage breaker OPEN %lums (trip #%lu)\n",
             (unsigned long)g_storage_breaker_cooldown_ms,
             (unsigned long)g_storage_breaker_trips);
}

static int fd_from_file(MicbandSf32File *file) {
  if (!file || !file->impl) return -1;
  return (int)((intptr_t)file->impl - 1);
}

static void set_file_fd(MicbandSf32File *file, int fd) {
  if (file) file->impl = (void *)(intptr_t)(fd + 1);
}

static void mkdir_if_needed(const char *path) {
  if (!path || !path[0]) return;
  if (access(path, 0) != 0) {
    mkdir(path, 0);
  }
}

static void format_path(char *out, size_t out_len, const char *pattern, ...);

static bool free_bytes_for_path(const char *path, uint64_t *bytes) {
  struct statfs fs = {0};
  if (!path || statfs(path, &fs) != 0 || !fs.f_bsize) return false;
  *bytes = (uint64_t)fs.f_bfree * (uint64_t)fs.f_bsize;
  return true;
}

static bool ends_with(const char *text, const char *suffix) {
  if (!text || !suffix) return false;
  size_t text_len = strlen(text);
  size_t suffix_len = strlen(suffix);
  return text_len >= suffix_len && strcmp(text + text_len - suffix_len, suffix) == 0;
}

static bool read_text_file(const char *path, char *out, size_t out_len) {
  if (!path || !out || out_len == 0) return false;
  int fd = open(path, O_RDONLY | O_BINARY, 0);
  if (fd < 0) return false;
  int n = read(fd, out, out_len - 1);
  if (close(fd) != 0 || n < 0) { errno = EIO; return false; }
  out[n] = 0;
  return true;
}

static bool parse_json_u64(const char *text, const char *key, uint64_t *value) {
  if (!text || !key || !value) return false;
  const char *p = strstr(text, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == '"' || *p == ':' || *p == '=') p++;
  uint64_t parsed = 0;
  bool saw_digit = false;
  while (*p >= '0' && *p <= '9') {
    saw_digit = true;
    parsed = parsed * 10 + (uint64_t)(*p - '0');
    p++;
  }
  if (!saw_digit) return false;
  *value = parsed;
  return true;
}

static bool parse_json_string(const char *text, const char *key, char *out, size_t out_len) {
  if (!text || !key || !out || out_len == 0) return false;
  const char *p = strstr(text, key);
  if (!p) return false;
  p += strlen(key);
  while (*p == ' ' || *p == '"' || *p == ':') p++;
  if (*p == '"') p++;
  size_t written = 0;
  while (*p && *p != '"' && *p != ',' && *p != '}' && written + 1 < out_len) {
    out[written++] = *p++;
  }
  out[written] = 0;
  return written > 0;
}

static uint8_t micband_font_row(char c, uint8_t row) {
  static const uint8_t digits[10][7] = {
      {0x0e, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0e},
      {0x04, 0x0c, 0x04, 0x04, 0x04, 0x04, 0x0e},
      {0x0e, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1f},
      {0x1f, 0x02, 0x04, 0x02, 0x01, 0x11, 0x0e},
      {0x02, 0x06, 0x0a, 0x12, 0x1f, 0x02, 0x02},
      {0x1f, 0x10, 0x1e, 0x01, 0x01, 0x11, 0x0e},
      {0x06, 0x08, 0x10, 0x1e, 0x11, 0x11, 0x0e},
      {0x1f, 0x01, 0x02, 0x04, 0x08, 0x08, 0x08},
      {0x0e, 0x11, 0x11, 0x0e, 0x11, 0x11, 0x0e},
      {0x0e, 0x11, 0x11, 0x0f, 0x01, 0x02, 0x0c},
  };
  static const uint8_t letters[26][7] = {
      {0x0e, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11},
      {0x1e, 0x11, 0x11, 0x1e, 0x11, 0x11, 0x1e},
      {0x0e, 0x11, 0x10, 0x10, 0x10, 0x11, 0x0e},
      {0x1e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x1e},
      {0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x1f},
      {0x1f, 0x10, 0x10, 0x1e, 0x10, 0x10, 0x10},
      {0x0e, 0x11, 0x10, 0x17, 0x11, 0x11, 0x0e},
      {0x11, 0x11, 0x11, 0x1f, 0x11, 0x11, 0x11},
      {0x0e, 0x04, 0x04, 0x04, 0x04, 0x04, 0x0e},
      {0x01, 0x01, 0x01, 0x01, 0x11, 0x11, 0x0e},
      {0x11, 0x12, 0x14, 0x18, 0x14, 0x12, 0x11},
      {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x1f},
      {0x11, 0x1b, 0x15, 0x15, 0x11, 0x11, 0x11},
      {0x11, 0x19, 0x15, 0x13, 0x11, 0x11, 0x11},
      {0x0e, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e},
      {0x1e, 0x11, 0x11, 0x1e, 0x10, 0x10, 0x10},
      {0x0e, 0x11, 0x11, 0x11, 0x15, 0x12, 0x0d},
      {0x1e, 0x11, 0x11, 0x1e, 0x14, 0x12, 0x11},
      {0x0f, 0x10, 0x10, 0x0e, 0x01, 0x01, 0x1e},
      {0x1f, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04},
      {0x11, 0x11, 0x11, 0x11, 0x11, 0x11, 0x0e},
      {0x11, 0x11, 0x11, 0x11, 0x11, 0x0a, 0x04},
      {0x11, 0x11, 0x11, 0x15, 0x15, 0x15, 0x0a},
      {0x11, 0x0a, 0x04, 0x04, 0x04, 0x0a, 0x11},
      {0x11, 0x0a, 0x04, 0x04, 0x04, 0x04, 0x04},
      {0x1f, 0x01, 0x02, 0x04, 0x08, 0x10, 0x1f},
  };
  if (row >= 7) return 0;
  if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
  if (c >= '0' && c <= '9') return digits[c - '0'][row];
  if (c >= 'A' && c <= 'Z') return letters[c - 'A'][row];
  switch (c) {
    case ':': {
      static const uint8_t glyph[7] = {0x00, 0x04, 0x04, 0x00, 0x04, 0x04, 0x00};
      return glyph[row];
    }
    case '.': {
      static const uint8_t glyph[7] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x0c, 0x0c};
      return glyph[row];
    }
    case '/': {
      static const uint8_t glyph[7] = {0x01, 0x02, 0x02, 0x04, 0x08, 0x08, 0x10};
      return glyph[row];
    }
    case '-': {
      static const uint8_t glyph[7] = {0x00, 0x00, 0x00, 0x1f, 0x00, 0x00, 0x00};
      return glyph[row];
    }
    case '%': {
      static const uint8_t glyph[7] = {0x18, 0x19, 0x02, 0x04, 0x08, 0x13, 0x03};
      return glyph[row];
    }
    case '(': {
      static const uint8_t glyph[7] = {0x02, 0x04, 0x08, 0x08, 0x08, 0x04, 0x02};
      return glyph[row];
    }
    case ')': {
      static const uint8_t glyph[7] = {0x08, 0x04, 0x02, 0x02, 0x02, 0x04, 0x08};
      return glyph[row];
    }
    default:
      return 0;
  }
}

static void micband_display_fill(uint16_t color) {
  if (!g_display.buffer) return;
  const uint16_t lines = g_display.render_lines ? g_display.render_lines : g_display.buffer_lines;
  const uint32_t pixels = (uint32_t)g_display.width * (uint32_t)lines;
  for (uint32_t i = 0; i < pixels; ++i) g_display.buffer[i] = color;
}

static void micband_display_fill_rect(int x, int y, int w, int h, uint16_t color) {
  if (!g_display.buffer || w <= 0 || h <= 0) return;
  const int band_y0 = (int)g_display.render_y;
  const int band_h = g_display.render_lines ? (int)g_display.render_lines
                                            : (int)g_display.buffer_lines;
  const int band_y1 = band_y0 + band_h;
  for (int yy = 0; yy < h; ++yy) {
    const int py = y + yy;
    if (py < 0 || py >= g_display.height) continue;
    if (py < band_y0 || py >= band_y1) continue;
    for (int xx = 0; xx < w; ++xx) {
      const int px = x + xx;
      if (px < 0 || px >= g_display.width) continue;
      const uint32_t local_y = (uint32_t)(py - band_y0);
      g_display.buffer[local_y * g_display.width + (uint32_t)px] = color;
    }
  }
}

/*
 * 贴屏缘完整圆环(录音光圈):圆心为屏幕中心,外径为短边半径,厚度 10px;
 * 逐行计算环带跨度,行段交给 fill_rect 复用分带裁剪。圆屏上矩形描边四角
 * 会落在可视区外,因此使用圆环;整数平方比较,不引 math.h,旋转影子帧模式不受影响。
 */
static void micband_display_fill_ring(int thickness, uint16_t color) {
  if (!g_display.buffer || thickness <= 0) return;
  const int w = (int)g_display.width;
  const int h = (int)g_display.height;
  /* 以 2 倍坐标做整数几何:圆心 (w-1, h-1)、直径=短边,避免浮点与半像素偏心 */
  const int cx2 = w - 1;
  const int cy2 = h - 1;
  const int r_out2 = (w < h ? w : h);           /* 2×外半径 */
  const int r_in2 = r_out2 - 2 * thickness;      /* 2×内半径 */
  if (r_in2 < 0) return;
  const long out_sq = (long)r_out2 * r_out2;
  const long in_sq = (long)r_in2 * r_in2;
  const int band_y0 = (int)g_display.render_y;
  const int band_h = g_display.render_lines ? (int)g_display.render_lines
                                            : (int)g_display.buffer_lines;
  int band_y1 = band_y0 + band_h;
  if (band_y1 > h) band_y1 = h;
  for (int py = band_y0; py < band_y1; ++py) {
    const long dy2 = 2L * py - cy2;
    const long dy_sq = dy2 * dy2;
    if (dy_sq > out_sq) continue;
    int run_x0 = -1;
    for (int px = 0; px < w; ++px) {
      const long dx2 = 2L * px - cx2;
      const long d_sq = dx2 * dx2 + dy_sq;
      const bool in_ring = d_sq <= out_sq && d_sq >= in_sq;
      if (in_ring && run_x0 < 0) run_x0 = px;
      if ((!in_ring || px == w - 1) && run_x0 >= 0) {
        const int run_x1 = in_ring ? px : px - 1;
        micband_display_fill_rect(run_x0, py, run_x1 - run_x0 + 1, 1, color);
        run_x0 = -1;
      }
    }
  }
}

static void micband_display_draw_char(int x, int y, char c, uint16_t color, uint8_t scale) {
  for (uint8_t row = 0; row < 7; ++row) {
    const uint8_t bits = micband_font_row(c, row);
    for (uint8_t col = 0; col < 5; ++col) {
      if (bits & (uint8_t)(1u << (4 - col))) {
        micband_display_fill_rect(x + col * scale, y + row * scale, scale, scale, color);
      }
    }
  }
}

static void micband_display_draw_text(int x, int y, const char *text, uint16_t color, uint8_t scale) {
  if (!text) return;
  int cursor = x;
  while (*text && cursor < g_display.width) {
    micband_display_draw_char(cursor, y, *text, color, scale);
    cursor += (6 * scale);
    text++;
  }
}

static int micband_display_text_width(const char *text, uint8_t scale) {
  return text ? (int)strlen(text) * 6 * (int)scale : 0;
}

/* ============ 壁纸渲染 ============ */

static uint16_t micband_display_blend_rgb565(uint16_t base, uint16_t overlay, uint8_t alpha) {
  const uint32_t inv = 255u - (uint32_t)alpha;
  const uint32_t br = ((base >> 11) & 0x1f) * 255u / 31u;
  const uint32_t bg = ((base >> 5) & 0x3f) * 255u / 63u;
  const uint32_t bb = (base & 0x1f) * 255u / 31u;
  const uint32_t or_ = ((overlay >> 11) & 0x1f) * 255u / 31u;
  const uint32_t og = ((overlay >> 5) & 0x3f) * 255u / 63u;
  const uint32_t ob = (overlay & 0x1f) * 255u / 31u;
  const uint32_t r = (br * inv + or_ * alpha + 127u) / 255u;
  const uint32_t g = (bg * inv + og * alpha + 127u) / 255u;
  const uint32_t b = (bb * inv + ob * alpha + 127u) / 255u;
  return MICBAND_RGB565(r, g, b);
}

static void micband_display_blend_rect(int x, int y, int w, int h, uint16_t color, uint8_t alpha) {
  if (!g_display.buffer || w <= 0 || h <= 0 || alpha == 0) return;
  if (alpha == 255) {
    micband_display_fill_rect(x, y, w, h, color);
    return;
  }
  const int band_y0 = (int)g_display.render_y;
  const int band_h = g_display.render_lines ? (int)g_display.render_lines
                                            : (int)g_display.buffer_lines;
  const int band_y1 = band_y0 + band_h;
  for (int yy = 0; yy < h; ++yy) {
    const int py = y + yy;
    if (py < 0 || py >= g_display.height) continue;
    if (py < band_y0 || py >= band_y1) continue;
    const uint32_t local_y = (uint32_t)(py - band_y0);
    uint16_t *row = g_display.buffer + local_y * g_display.width;
    for (int xx = 0; xx < w; ++xx) {
      const int px = x + xx;
      if (px < 0 || px >= g_display.width) continue;
      row[(uint32_t)px] = micband_display_blend_rgb565(row[(uint32_t)px], color, alpha);
    }
  }
}

static void micband_display_draw_char_blend(int x,
                                            int y,
                                            char c,
                                            uint16_t color,
                                            uint8_t scale,
                                            uint8_t alpha) {
  for (uint8_t row = 0; row < 7; ++row) {
    const uint8_t bits = micband_font_row(c, row);
    for (uint8_t col = 0; col < 5; ++col) {
      if (bits & (uint8_t)(1u << (4 - col))) {
        micband_display_blend_rect(x + col * scale, y + row * scale, scale, scale, color, alpha);
      }
    }
  }
}

static void micband_display_draw_text_blend(int x,
                                            int y,
                                            const char *text,
                                            uint16_t color,
                                            uint8_t scale,
                                            uint8_t alpha) {
  if (!text) return;
  int cursor = x;
  while (*text && cursor < g_display.width) {
    micband_display_draw_char_blend(cursor, y, *text, color, scale, alpha);
    cursor += (6 * scale);
    text++;
  }
}

/* V2 W is composed in native 4bpp after dithering by the EPD driver. */

static void micband_display_draw_centered_text_in(int x,
                                                  int y,
                                                  int w,
                                                  const char *text,
                                                  uint16_t color,
                                                  uint8_t scale) {
  if (w <= 0) return;
  const int text_width = micband_display_text_width(text, scale);
  const int text_x = text_width < w ? x + (w - text_width) / 2 : x;
  micband_display_draw_text(text_x, y, text, color, scale);
}

static uint8_t micband_display_fit_scale(const char *text,
                                         int max_width,
                                         uint8_t preferred,
                                         uint8_t minimum) {
  if (minimum > preferred) minimum = preferred;
  while (preferred > minimum && micband_display_text_width(text, preferred) > max_width) {
    preferred -= 1;
  }
  return preferred;
}

static int micband_min_int(int a, int b) {
  return a < b ? a : b;
}

static void micband_display_fill_circle(int cx, int cy, int radius, uint16_t color) {
  if (radius <= 0) return;
  const int band_y0 = (int)g_display.render_y;
  const int band_h = g_display.render_lines ? (int)g_display.render_lines
                                            : (int)g_display.buffer_lines;
  const int band_y1 = band_y0 + band_h;
  const int radius_sq = radius * radius;
  for (int dy = -radius; dy <= radius; ++dy) {
    const int py = cy + dy;
    if (py < band_y0 || py >= band_y1) continue;
    const int row_sq = radius_sq - dy * dy;
    int span = 0;
    while ((span + 1) * (span + 1) <= row_sq) span += 1;
    micband_display_fill_rect(cx - span, py, span * 2 + 1, 1, color);
  }
}

typedef struct MicbandWallpaperPalette {
  uint16_t background;
  uint16_t card;
  uint16_t accent;
  uint16_t text;
  uint16_t muted;
} MicbandWallpaperPalette;

static uint32_t micband_wallpaper_hash(const char *text) {
  uint32_t hash = 2166136261u;
  if (!text) return hash;
  while (*text) {
    hash ^= (uint8_t)*text++;
    hash *= 16777619u;
  }
  return hash;
}

static uint8_t micband_wallpaper_variant(const char *category) {
  uint32_t value = 0;
  bool saw_digit = false;
  const char *p = category;
  while (p && *p) {
    if (*p >= '0' && *p <= '9') {
      saw_digit = true;
      value = value * 10u + (uint32_t)(*p - '0');
    }
    p += 1;
  }
  if (!saw_digit) value = micband_wallpaper_hash(category);
  return (uint8_t)((value == 0 ? 0 : value - 1) % 5u) + 1u;
}

static void micband_wallpaper_palette(const char *category, MicbandWallpaperPalette *palette) {
  if (!palette) return;
  palette->background = MICBAND_RGB565(18, 17, 14);
  palette->card = MICBAND_RGB565(218, 214, 197);
  palette->accent = MICBAND_RGB565(241, 236, 220);
  palette->text = MICBAND_RGB565(29, 27, 22);
  palette->muted = MICBAND_RGB565(118, 111, 96);

  if (category && strstr(category, "pet")) {
    palette->background = MICBAND_RGB565(18, 16, 10);
    palette->card = MICBAND_RGB565(247, 198, 88);
    palette->accent = MICBAND_RGB565(255, 247, 220);
    palette->muted = MICBAND_RGB565(112, 85, 35);
  } else if (category && strstr(category, "anime")) {
    palette->background = MICBAND_RGB565(22, 16, 34);
    palette->card = MICBAND_RGB565(191, 165, 232);
    palette->accent = MICBAND_RGB565(247, 223, 255);
    palette->muted = MICBAND_RGB565(83, 61, 116);
  } else if (category && strstr(category, "avatar")) {
    palette->background = MICBAND_RGB565(10, 22, 28);
    palette->card = MICBAND_RGB565(157, 222, 236);
    palette->accent = MICBAND_RGB565(228, 251, 255);
    palette->muted = MICBAND_RGB565(42, 94, 108);
  } else if (category && strstr(category, "landscape")) {
    palette->background = MICBAND_RGB565(12, 25, 17);
    palette->card = MICBAND_RGB565(103, 137, 112);
    palette->accent = MICBAND_RGB565(224, 238, 206);
    palette->muted = MICBAND_RGB565(37, 70, 45);
  } else if (category && strstr(category, "today")) {
    palette->background = MICBAND_RGB565(33, 25, 20);
    palette->card = MICBAND_RGB565(236, 211, 190);
    palette->accent = MICBAND_RGB565(255, 244, 225);
    palette->muted = MICBAND_RGB565(120, 88, 67);
  } else if (category && strstr(category, "ai")) {
    palette->background = MICBAND_RGB565(18, 19, 22);
    palette->card = MICBAND_RGB565(214, 211, 196);
    palette->accent = MICBAND_RGB565(245, 246, 239);
    palette->muted = MICBAND_RGB565(91, 94, 100);
  }
}

static void micband_display_render_wallpaper_pattern(uint8_t variant,
                                                     const MicbandWallpaperPalette *palette) {
  const int w = (int)g_display.width;
  const int h = (int)g_display.height;
  if (!palette) return;

  if (variant == 1) {
    micband_display_fill_rect(w * 3 / 4, 0, w / 4, h, palette->muted);
    micband_display_fill_rect(0, h * 4 / 5, w, h / 5, palette->muted);
  } else if (variant == 2) {
    for (int y = h / 8; y < h; y += h / 4) {
      micband_display_fill_rect(0, y, w, h / 18 + 2, palette->muted);
    }
  } else if (variant == 3) {
    const int block = micband_min_int(w, h) / 5;
    micband_display_fill_rect(0, 0, block * 2, block, palette->muted);
    micband_display_fill_rect(w - block, 0, block, block * 2, palette->muted);
    micband_display_fill_rect(0, h - block * 2, block, block * 2, palette->muted);
    micband_display_fill_rect(w - block * 2, h - block, block * 2, block, palette->muted);
  } else if (variant == 4) {
    const int stripe_w = micband_min_int(w, h) / 12 + 2;
    for (int i = -2; i < 7; ++i) {
      const int x = i * stripe_w * 3;
      micband_display_fill_rect(x, 0, stripe_w, h, palette->muted);
      micband_display_fill_rect(x + stripe_w, h / 2, stripe_w, h / 2, palette->accent);
    }
  } else {
    const int dot = micband_min_int(w, h) / 28 + 2;
    const int step = dot * 5;
    for (int y = dot * 2; y < h; y += step) {
      for (int x = dot * 2; x < w; x += step) {
        micband_display_fill_rect(x, y, dot, dot, palette->muted);
      }
    }
  }
}

#define MICBAND_WALLPAPER_MAX_DIM 512u

static bool micband_display_wallpaper_image_valid(
    const MicbandSf32WallpaperStatus *wallpaper) {
  if (!wallpaper || wallpaper->image_width == 0 || wallpaper->image_height == 0 ||
      wallpaper->image_width > MICBAND_WALLPAPER_MAX_DIM ||
      wallpaper->image_height > MICBAND_WALLPAPER_MAX_DIM) {
    return false;
  }
  const uint32_t required = (uint32_t)wallpaper->image_width *
                            (uint32_t)wallpaper->image_height * sizeof(uint16_t);
  return wallpaper->image_bytes == required &&
         (wallpaper->image_pixels != RT_NULL || wallpaper->image_path[0] != 0);
}

static bool micband_display_render_wallpaper_image(const MicbandSf32WallpaperStatus *wallpaper) {
  /* The renderer used to trust a pointer and dimensions independently. A torn
   * or corrupted status could then read beyond PSRAM while composing a frame,
   * presenting as a black-screen/watchdog reboot. Reject the whole image before
   * touching its pixels and fall back to the built-in pattern. */
  if (!micband_display_wallpaper_image_valid(wallpaper)) {
    return false;
  }

  const uint16_t src_w = wallpaper->image_width;
  const uint16_t src_h = wallpaper->image_height;
  const uint16_t dst_w = g_display.width;
  const uint16_t dst_h = g_display.height;
  if (wallpaper->image_pixels) {
    for (uint16_t line = 0; line < g_display.render_lines; line += 1) {
      const uint16_t dst_y = (uint16_t)(g_display.render_y + line);
      const uint16_t src_y = (uint16_t)(((uint32_t)dst_y * (uint32_t)src_h) / (uint32_t)dst_h);
      uint16_t *dst = g_display.buffer + ((uint32_t)line * (uint32_t)dst_w);
      for (uint16_t x = 0; x < dst_w; x += 1) {
        const uint16_t src_x = (uint16_t)(((uint32_t)x * (uint32_t)src_w) / (uint32_t)dst_w);
        dst[x] = wallpaper->image_pixels[(uint32_t)src_y * (uint32_t)src_w + src_x];
      }
    }
    return true;
  }

  if (!wallpaper->image_path[0]) return false;

  MicbandSf32File file;
  memset(&file, 0, sizeof(file));
  if (!micband_sf32_storage_open_read(wallpaper->image_path, &file)) {
    return false;
  }

  uint16_t *src_row = (uint16_t *)rt_malloc((uint32_t)src_w * sizeof(uint16_t));
  if (!src_row) {
    micband_sf32_storage_close(&file);
    return false;
  }

  bool ok = true;
  for (uint16_t line = 0; line < g_display.render_lines && ok; line += 1) {
    const uint16_t dst_y = (uint16_t)(g_display.render_y + line);
    const uint16_t src_y = (uint16_t)(((uint32_t)dst_y * (uint32_t)src_h) / (uint32_t)dst_h);
    const uint32_t offset = ((uint32_t)src_y * (uint32_t)src_w) * sizeof(uint16_t);
    if (!micband_sf32_storage_seek(&file, offset)) {
      ok = false;
      break;
    }
    const int32_t read_bytes =
        micband_sf32_storage_read(&file, src_row, (uint32_t)src_w * sizeof(uint16_t));
    if (read_bytes != (int32_t)((uint32_t)src_w * sizeof(uint16_t))) {
      ok = false;
      break;
    }
    uint16_t *dst = g_display.buffer + ((uint32_t)line * (uint32_t)dst_w);
    for (uint16_t x = 0; x < dst_w; x += 1) {
      const uint16_t src_x = (uint16_t)(((uint32_t)x * (uint32_t)src_w) / (uint32_t)dst_w);
      dst[x] = src_row[src_x];
    }
  }

  rt_free(src_row);
  micband_sf32_storage_close(&file);
  return ok;
}

static void micband_display_render_wallpaper(const MicbandSf32WallpaperStatus *wallpaper) {
  if (micband_display_render_wallpaper_image(wallpaper)) {
    return;
  }

  MicbandWallpaperPalette palette;
  micband_wallpaper_palette(wallpaper ? wallpaper->category : "", &palette);

  const int w = (int)g_display.width;
  const int h = (int)g_display.height;
  const int radius = micband_min_int(w, h) / 2 - micband_min_int(w, h) / 12;
  const int cx = w / 2;
  const int cy = h / 2;
  const int inner_radius = radius > 10 ? radius - micband_min_int(w, h) / 28 - 3 : radius;
  const int max_text_width = inner_radius * 2 - 12;
  const uint8_t title_scale = micband_display_fit_scale(wallpaper->title, max_text_width, w >= 320 ? 3 : 2, 1);
  const uint8_t mark_scale = micband_display_fit_scale(wallpaper->mark, max_text_width, w >= 320 ? 8 : 5, 2);
  const uint8_t sub_scale = micband_display_fit_scale(wallpaper->subtitle, max_text_width, w >= 320 ? 3 : 2, 1);
  const uint8_t category_scale = micband_display_fit_scale(wallpaper->category, w - 12, w >= 320 ? 2 : 1, 1);
  const uint8_t variant = micband_wallpaper_variant(wallpaper->category);
  char footer[48];
  snprintf(footer, sizeof(footer), "%s", wallpaper->category[0] ? wallpaper->category : "wallpaper");

  micband_display_fill(palette.background);
  micband_display_render_wallpaper_pattern(variant, &palette);
  micband_display_fill_circle(cx, cy, radius, palette.accent);
  micband_display_fill_circle(cx, cy, inner_radius, palette.card);

  const int title_y = cy - inner_radius / 2;
  const int mark_y = cy - (int)(7 * mark_scale) / 2;
  const int sub_y = cy + inner_radius / 3;
  micband_display_draw_centered_text_in(cx - inner_radius,
                                        title_y,
                                        inner_radius * 2,
                                        wallpaper->title,
                                        palette.text,
                                        title_scale);
  micband_display_draw_centered_text_in(cx - inner_radius,
                                        mark_y,
                                        inner_radius * 2,
                                        wallpaper->mark,
                                        palette.text,
                                        mark_scale);
  micband_display_draw_centered_text_in(cx - inner_radius,
                                        sub_y,
                                        inner_radius * 2,
                                        wallpaper->subtitle,
                                        palette.muted,
                                        sub_scale);
  micband_display_draw_centered_text_in(0,
                                        h - (int)(9 * category_scale) - 4,
                                        w,
                                        footer,
                                        palette.accent,
                                        category_scale);
}

/*
 * 中央连接提示:
 *   未绑定:设备号, 与广播名称一致时另画选机二维码
 *   手机发起绑定:按键确认提示或旧版配对码
 *   设备双击重置:Re-pair
 * 正常绑定且认证连接后完全不画浮窗。面板按文本宽度自适应,字体沿用旧调试层
 * 的 5x7/scale=2 与琥珀色,但不再显示 BT/REC/时长/电量等调试信息。
 */
static void micband_display_resolve_connection_overlay(bool bound_connection_active,
                                                       const char *pairing_message, const char *id,
                                                       char *frame_text, size_t text_size,
                                                       char *frame_hint, size_t hint_size) {
  const char *text = 0;
  /* 副行(可空):补充操作提示。字库是 5x7 点阵、按单字节取字模,
   * 只支持 ASCII,故使用英文短句。 */
  const char *hint = 0;
  if (pairing_message && pairing_message[0]) {
    text = pairing_message;
    if (strcmp(text, "Click once") == 0) hint = "to pair";
  } else if (!bound_connection_active) {
    /*
     * 区分"从未绑定"与"已绑定但当前未认证":
     * 有令牌 = 已有绑定,需要双击重置,直接显示操作提示;
     * 无令牌 = 欢迎配对,显示设备后四位供核对。
     */
    if (micband_sf32_auth_bound()) {
      /*
       * 只有发生"绑定被拒(already_bonded)"后 3 分钟内才提示
       * "Need repair / 2x click";其余时间稳态显示等待连接,
       * 避免普通断连(手机走远/App 被杀/设备重启)也提示重置。
       * 稳态文本拆成主行+副行,避免 18 字符 x scale 2 在 240 圆屏上进入裁切区。
       */
      if (micband_sf32_bind_rejected_recently()) {
        text = "Need repair";
        hint = "2x click";
      } else {
        text = "Waiting";
        hint = "for phone";
      }
    } else {
      text = id[0] ? id : "----";
    }
  }
  snprintf(frame_text, text_size, "%s", text ? text : "");
  snprintf(frame_hint, hint_size, "%s", hint ? hint : "");
}

static void micband_display_draw_pair_qr(const MicbandPairQr *qr, const char *id) {
  const unsigned origin = MICBAND_QR_ORIGIN;
  const unsigned start = origin + MICBAND_QR_MARGIN * MICBAND_QR_SCALE;
  for (unsigned line = 0; line < g_display.render_lines; ++line) {
    const unsigned y = g_display.render_y + line;
    if (y < origin || y >= origin + MICBAND_QR_SIZE) continue;
    uint16_t *row = g_display.buffer + line * g_display.width;
    memset(row + origin, 0xff, MICBAND_QR_SIZE * sizeof(*row));
    if (y < start || y >= start + MICBAND_QR_SIDE * MICBAND_QR_SCALE) continue;
    for (unsigned x = 0; x < MICBAND_QR_SIDE; ++x) {
      if (micband_pair_qr_dark(qr, x, (y - start) / MICBAND_QR_SCALE))
        memset(row + start + x * MICBAND_QR_SCALE, 0, MICBAND_QR_SCALE * sizeof(*row));
    }
  }
  /* Keep the manual ID outside the four-module quiet zone and inside the ring. */
  micband_display_fill_rect(88, 194, 64, 20, 0xffff);
  micband_display_draw_text_blend((240 - micband_display_text_width(id, 2)) / 2,
                                  197, id, 0, 2, 255);
}

static void micband_display_draw_connection_overlay(const char *text, const char *hint) {
  if (!text || !text[0]) return;
  if (!hint || !hint[0]) hint = 0;

  const uint8_t scale = 2;
  const uint8_t hint_scale = 1;
  const int text_w = micband_display_text_width(text, scale);
  const int hint_w = hint ? micband_display_text_width(hint, hint_scale) : 0;
  const int text_h = 7 * scale;
  const int hint_h = hint ? 7 * hint_scale : 0;
  const int hint_gap = hint ? 5 : 0;
  const int padding_x = 14;
  const int padding_y = 9;
  const int content_w = text_w > hint_w ? text_w : hint_w;
  int panel_w = content_w + padding_x * 2;
  const int max_panel_w = (int)g_display.width - 24;
  if (panel_w > max_panel_w) panel_w = max_panel_w;
  const int panel_h = text_h + hint_gap + hint_h + padding_y * 2;
  const int panel_x = ((int)g_display.width - panel_w) / 2;
  const int panel_y = ((int)g_display.height - panel_h) / 2;
  const int text_x = ((int)g_display.width - text_w) / 2;
  const int text_y = panel_y + padding_y;

  micband_display_blend_rect(
      panel_x, panel_y, panel_w, panel_h, MICBAND_RGB565(10, 10, 10), 76);
  micband_display_blend_rect(
      panel_x, panel_y + panel_h - 2, panel_w, 2, MICBAND_RGB565(244, 203, 76), 82);
  micband_display_draw_text_blend(
      text_x + 1, text_y + 1, text, MICBAND_RGB565(0, 0, 0), scale, 120);
  micband_display_draw_text_blend(
      text_x, text_y, text, MICBAND_RGB565(244, 203, 76), scale, 245);
  if (hint) {
    const int hint_x = ((int)g_display.width - hint_w) / 2;
    const int hint_y = text_y + text_h + hint_gap;
    micband_display_draw_text_blend(
        hint_x + 1, hint_y + 1, hint, MICBAND_RGB565(0, 0, 0), hint_scale, 110);
    micband_display_draw_text_blend(
        hint_x, hint_y, hint, MICBAND_RGB565(236, 226, 205), hint_scale, 230);
  }
}

#ifdef MICBAND_HW_V2
/* The slow panel is rendered in 16-line bands before one physical EPD flush.
 * Accept a frame-start snapshot here: re-reading auth while drawing each band
 * can otherwise produce a mixed old/new frame when repair lands mid-render. */
static void micband_display_render_connection_overlay(const char *text,
                                                      const char *hint) {
  micband_display_draw_connection_overlay(text, hint);
}
#endif

/* ============ 壁纸渲染结束 ============ */

static uint16_t micband_display_aligned_width(uint16_t width, uint16_t align) {
  if (align <= 1) return width;
  const uint16_t aligned = (uint16_t)(width - (width % align));
  return aligned >= MICBAND_DISPLAY_MIN_WIDTH ? aligned : width;
}

/* Frame/DMA diagnostics retained from the charger-only reproduction. Late
 * callbacks remain visible; FRAME_END success now requires a complete frame. */
static uint32_t g_diag_frame_id;
static volatile uint32_t g_diag_lcd_frame_id;
static volatile uint32_t g_diag_lcd_y;
static uint32_t g_diag_submitted_lines;
#ifndef MICBAND_HW_V2
static void micband_display_jdi_recovery_needed(uint32_t why, uint32_t detail) {
  if (g_jdi_driver_state == MICBAND_JDI_DRIVER_HEALTHY) {
    g_jdi_driver_state = MICBAND_JDI_DRIVER_RECOVERY_NEEDED;
  }
  micband_diag_event(MICBAND_DIAG_LCD_WAIT_FAIL, g_diag_frame_id, why, detail);
}

static bool micband_display_draw_driver_healthy(void) {
  if (g_jdi_driver_state != MICBAND_JDI_DRIVER_HEALTHY) return false;
  uint8_t draw_error = 0xffu;
  const rt_err_t result =
      rt_device_control(g_display.lcd, SF_GRAPHIC_CTRL_GET_DRAW_ERR, &draw_error);
  if (result != RT_EOK) {
    if (g_jdi_draw_query_failures < 0xffu) ++g_jdi_draw_query_failures;
    micband_diag_event(MICBAND_DIAG_LCD_WAIT_FAIL, g_diag_frame_id,
                      4u, (uint32_t)result);
    /* A query failure is not proof that the SDK draw wait ended. Keep the
     * driver open and retry the status read with the latest frame; close/open
     * is authorized only by a real nonzero DRAW_ERR below. */
    if (g_jdi_draw_query_failures == 2u) {
      LOG_W("JDI draw status failed twice; retry without driver reset");
    }
    return false;
  }
  g_jdi_draw_query_failures = 0;
  if (draw_error != 0) {
    /* Mode 2 reports the timeout instead of asserting. GET_DRAW_ERR is the
     * recovery safety proof: the SDK draw wait has ended and its LCD task can
     * now drain a synchronous close. */
    g_jdi_recovery_safe = true;
    micband_display_jdi_recovery_needed(5u, draw_error);
    LOG_E("JDI draw error %u; bounded LCD recovery requested", draw_error);
    return false;
  }
  return true;
}

static bool micband_display_jdi_recover_driver(void) {
  if (g_jdi_driver_state == MICBAND_JDI_DRIVER_HEALTHY) return true;
  if (g_jdi_driver_state == MICBAND_JDI_DRIVER_PARKED || !g_display.lcd ||
      !g_jdi_recovery_safe) {
    return false;
  }
  const uint32_t now = rt_tick_get_millisecond();
  if (g_jdi_recovery_last_ms != 0 &&
      (uint32_t)(now - g_jdi_recovery_last_ms) < MICBAND_JDI_RECOVERY_COOLDOWN_MS) {
    return false;
  }
  g_jdi_recovery_last_ms = now ? now : 1u;
  if (g_jdi_recovery_attempts >= MICBAND_JDI_RECOVERY_MAX) {
    g_jdi_driver_state = MICBAND_JDI_DRIVER_PARKED;
    return false;
  }
  ++g_jdi_recovery_attempts;

  /* DRAW_ERR proves the SDK has already left draw_core. CLOSE is synchronous:
   * when it returns, every older draw/callback in the LCD queue is drained and
   * only then may the shared output buffer and semaphore be reused. */
  if (g_jdi_lcd_open) {
    const rt_err_t close_result = rt_device_close(g_display.lcd);
    if (close_result != RT_EOK) {
      LOG_E("JDI LCD close failed ret=%d attempt=%u/%u",
            close_result, g_jdi_recovery_attempts, MICBAND_JDI_RECOVERY_MAX);
      if (g_jdi_recovery_attempts >= MICBAND_JDI_RECOVERY_MAX) {
        g_jdi_driver_state = MICBAND_JDI_DRIVER_PARKED;
      }
      return false;
    }
    g_jdi_lcd_open = false;
  }
  rt_device_set_tx_complete(g_display.lcd, RT_NULL);
  if (g_display.lcd_flush_sem) {
    rt_sem_control(g_display.lcd_flush_sem, RT_IPC_CMD_RESET, (void *)0);
  }

  bool recovered = rt_device_open(g_display.lcd, RT_DEVICE_OFLAG_RDWR) == RT_EOK;
  struct rt_device_graphic_info info;
  if (recovered) {
    g_jdi_lcd_open = true;
    /* OPEN itself is asynchronous. This synchronous control is queued after it,
     * so it is also the barrier that proves re-open completed before any draw.
     * JDI has no TimeoutReset hook: mode 0 and the SDK default mode 1 can both
     * assert; mode 2 is the only safe policy for this panel. */
    recovered = rt_device_control(
        g_display.lcd, SF_GRAPHIC_CTRL_ASSERT_IF_DRAWTIMEOUT,
        (void *)(uintptr_t)MICBAND_JDI_TIMEOUT_MODE) == RT_EOK;
  }
  if (recovered) {
    recovered = rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_GET_INFO, &info) == RT_EOK &&
                info.width == g_display.info.width &&
                info.height == g_display.info.height;
  }
  if (recovered) {
    uint16_t color_format = RTGRAPHIC_PIXEL_FORMAT_RGB565;
    recovered = rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_SET_BUF_FORMAT,
                                  &color_format) == RT_EOK;
  }
  if (recovered) {
    recovered = rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_POWERON, RT_NULL) == RT_EOK;
  }
  if (recovered) {
    uint8_t brightness = 100;
    recovered = rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_SET_BRIGHTNESS,
                                  &brightness) == RT_EOK;
  }
  if (recovered) {
    /* Consume the timeout bit that authorized this recovery. A later frame must
     * only react to a new draw failure. */
    uint8_t stale_draw_error = 0;
    recovered = rt_device_control(g_display.lcd, SF_GRAPHIC_CTRL_GET_DRAW_ERR,
                                  &stale_draw_error) == RT_EOK;
  }
  if (recovered) {
    if (g_display.lcd_flush_sem) {
      rt_sem_control(g_display.lcd_flush_sem, RT_IPC_CMD_RESET, (void *)1);
    }
    g_jdi_driver_state = MICBAND_JDI_DRIVER_HEALTHY;
    g_jdi_draw_query_failures = 0;
    g_jdi_recovery_attempts = 0;
    g_jdi_recovery_safe = false;
    LOG_I("JDI LCD recovery completed");
    return true;
  }

  LOG_E("JDI LCD recovery failed attempt %u/%u",
        g_jdi_recovery_attempts, MICBAND_JDI_RECOVERY_MAX);
  if (g_jdi_recovery_attempts >= MICBAND_JDI_RECOVERY_MAX) {
    g_jdi_driver_state = MICBAND_JDI_DRIVER_PARKED;
    LOG_E("JDI LCD recovery parked until a new display request");
  }
  return false;
}
#endif

static rt_err_t micband_display_lcd_done(rt_device_t dev, void *buffer) {
  (void)dev;
  micband_diag_event(MICBAND_DIAG_LCD_DONE, g_diag_lcd_frame_id, g_diag_lcd_y,
                     (uint32_t)(uintptr_t)buffer);
  if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
  return RT_EOK;
}

static bool micband_display_wait_lcd_ready(void) {
#ifdef MICBAND_HW_V2
  const uint32_t lcd_wait_ms = 200u;
#else
  const uint32_t lcd_wait_ms = MICBAND_JDI_LCD_WAIT_MS;
#endif
  if (g_display.lcd_flush_sem &&
      rt_sem_take(g_display.lcd_flush_sem,
                  rt_tick_from_millisecond(lcd_wait_ms)) != RT_EOK) {
    micband_diag_event(MICBAND_DIAG_LCD_WAIT_FAIL, g_diag_frame_id, 1, g_diag_lcd_y);
#ifndef MICBAND_HW_V2
    /* Never manufacture a ready token here. Normally SDK mode 2 completes and
     * invokes our callback within 530ms. Only nonzero DRAW_ERR proves the SDK
     * draw has ended and authorizes bounded close/open recovery. GET_BUSY=false
     * is not sufficient: the SDK LCD worker can dequeue a request before taking
     * its API lock, so queue-empty has a real in-flight race. */
    uint8_t draw_error = 0;
    const rt_err_t draw_result =
        rt_device_control(g_display.lcd, SF_GRAPHIC_CTRL_GET_DRAW_ERR,
                          &draw_error);
    if (draw_result == RT_EOK && draw_error != 0) {
      g_jdi_recovery_safe = true;
      micband_display_jdi_recovery_needed(1u, draw_error);
    }
#endif
    return false;
  }
  bool lcd_busy = false;
  const rt_err_t busy_result =
      rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_GET_BUSY, &lcd_busy);
#ifndef MICBAND_HW_V2
  if (busy_result != RT_EOK) {
    micband_diag_event(MICBAND_DIAG_LCD_WAIT_FAIL, g_diag_frame_id, 3,
                      (uint32_t)busy_result);
    if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
    return false;
  }
#endif
  if (busy_result == RT_EOK && lcd_busy) {
    micband_diag_event(MICBAND_DIAG_LCD_WAIT_FAIL, g_diag_frame_id, 2, g_diag_lcd_y);
#ifdef MICBAND_HW_V2
    if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
#else
    /* The callback already returned the only token; no App-owned transfer is
     * pending, so BUSY/query failure must return it for a later bounded retry. */
    if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
#endif
    return false;
  }
#ifndef MICBAND_HW_V2
  if (!micband_display_draw_driver_healthy()) {
    if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
    return false;
  }
#endif
  return true;
}

static bool micband_display_flush_band(uint16_t y, uint16_t lines) {
  if (!g_display.lcd || !g_display.buffer || lines == 0) return false;
  const uint16_t y2 = (uint16_t)(y + lines - 1);
  g_diag_lcd_frame_id = g_diag_frame_id;
  g_diag_lcd_y = y;
  g_diag_submitted_lines += lines;
  micband_diag_event(MICBAND_DIAG_LCD_SUBMIT, g_diag_frame_id, y, lines);
  rt_device_set_tx_complete(g_display.lcd, micband_display_lcd_done);
  rt_graphix_ops(g_display.lcd)->set_window(0, y, g_display.width - 1, y2);
  rt_graphix_ops(g_display.lcd)->draw_rect_async((const char *)g_display.buffer,
                                                 0,
                                                 y,
                                                 g_display.width - 1,
                                                 y2);
  return true;
}

/* 整帧一次性刷屏:先把整个影子帧按 CCW 90° 转置进 g_display_rot_out
 * (纯 CPU,列步进读 PSRAM ~57K 次,整帧 <15ms,不碰 LCD、无带间等待),再按
 * ≤80 行大块连续 DMA 刷出——块间无 CPU 转置间隙,整屏在一次快速扫描内更新,
 * 消除逐带扫描拖沓(琥珀圈四边近乎同时亮/灭)。output(yd,x)=shadow(x,w-1-yd)。 */
static bool micband_display_flush_rotated(bool force, bool warning_visible,
                                          bool status_only, const char *id,
                                          bool pair_qr, uint8_t charge_state) {
#ifdef MICBAND_HW_V2
  /* V2: RGB shadow -> six-colour quantization -> QR correction -> status glyphs.
   * Failures retain the latest dirty state; THROTTLED retries at its deadline. */
  if (!micband_sf32_epd_flush_fast_ui(g_display_shadow, g_display.width,
      g_display.height, force, status_only, pair_qr, charge_state, warning_visible, id)) {
    /* 调用方在拿到 false 后持锁放回 dirty/reason/force；这里不能无锁写
     * g_display，否则会和 setter/下一轮快照竞争。 */
    return false;
  }
#else
  (void)force;
  (void)warning_visible;
  (void)status_only;
  (void)id;
  (void)pair_qr;
  (void)charge_state;
  const uint16_t w = g_display.width;
  const uint16_t h = g_display.height;
  /* Never reset/release the completion semaphore here: a previous DMA may still
   * own rot_out. Only the SDK completion callback, or a DRAW_ERR-authorized
   * close/open recovery, can create the ready token for the next transfer. */
  if (!micband_display_wait_lcd_ready()) return false;
  if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
  /* 1) 整帧转置到独立输出缓冲(与 DMA 源分离,转置期间不碰 LCD) */
  for (uint16_t yd = 0; yd < h; ++yd) {
    const uint16_t src_col = (uint16_t)(w - 1U - yd);
    uint16_t *dst = g_display_rot_out + (uint32_t)yd * w;
    const uint16_t *src = g_display_shadow + src_col;
    for (uint16_t x = 0; x < w; ++x) {
      dst[x] = src[(uint32_t)x * w];
    }
  }
  /* 2) 大块连续刷屏:块内一次 DMA,块间仅等上一块 DMA 完成(无 CPU 间隙) */
  bool all_submitted = true;
  for (uint16_t y = 0; y < h; y = (uint16_t)(y + MICBAND_DISPLAY_FLUSH_LINES)) {
    uint16_t lines = (uint16_t)(h - y);
    if (lines > MICBAND_DISPLAY_FLUSH_LINES) lines = MICBAND_DISPLAY_FLUSH_LINES;
    if (!micband_display_wait_lcd_ready()) {
      all_submitted = false;
      break;
    }
    const uint16_t y2 = (uint16_t)(y + lines - 1);
    g_diag_lcd_frame_id = g_diag_frame_id;
    g_diag_lcd_y = y;
    g_diag_submitted_lines += lines;
    micband_diag_event(MICBAND_DIAG_LCD_SUBMIT, g_diag_frame_id, y, lines);
    const void *dma_buffer = g_display_rot_out + (uint32_t)y * w;
    rt_device_set_tx_complete(g_display.lcd, micband_display_lcd_done);
    rt_graphix_ops(g_display.lcd)->set_window(0, y, w - 1, y2);
    rt_graphix_ops(g_display.lcd)->draw_rect_async(
        (const char *)dma_buffer, 0, y, w - 1, y2);
  }
  /* 收尾排空:等末块 DMA 完成再返回,防下一轮 render 转置覆写 rot_out
   * 时踩在途 DMA;take 到 sem 后放回,保持取/放平衡。 */
  const bool drained = micband_display_wait_lcd_ready();
  if (drained && g_display.lcd_flush_sem) {
    rt_sem_release(g_display.lcd_flush_sem);
  }
  return all_submitted && drained && g_diag_submitted_lines == h;
#endif /* MICBAND_HW_V2 */
  return true;
}

static bool micband_display_render(bool force, bool status_only) {
#ifndef MICBAND_HW_V2
  (void)status_only;
#endif
  MicbandSf32WallpaperStatus wallpaper;
  bool bound_connection_active = false;
  bool charging_active = false;
  bool battery_status_available = false;
  uint8_t charging_percent = 0;
  bool charging_full = false;
  bool business_warning_visible = false;
  char pairing_message[sizeof(g_display.pairing_message)];
  char connection_text[12], connection_hint[12];
  char pairable_id[sizeof(g_ble.id_suffix)] = {0};
#ifndef MICBAND_HW_V2
  bool ring_active = false;
  uint32_t frame_generation = 0;
  uint32_t pairing_generation = 0;
#endif
  memset(&wallpaper, 0, sizeof(wallpaper));
  memset(pairing_message, 0, sizeof(pairing_message));

  /* 显示线程只在这里取一次完整快照。不能在 10ms 取锁失败后拿全 false 的
   * 默认值继续整刷，否则一次短暂争锁就会把验证码/充电态错误地清到屏上。 */
  if (!g_display.mutex ||
      rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display snapshot lock failed; skip frame");
    return false;
  }
  wallpaper = g_display.wallpaper;
  g_display.rendering_wallpaper_pixels = wallpaper.image_pixels;
  bound_connection_active = g_display.bound_connection_active;
  charging_active = g_display.charging_active;
  battery_status_available = g_display.battery_status_available;
  charging_percent = g_display.charging_percent;
  charging_full = g_display.charging_full;
  business_warning_visible = g_display.business_warning_visible;
  snprintf(pairing_message, sizeof(pairing_message), "%s", g_display.pairing_message);
  bool show_qr = !bound_connection_active && !pairing_message[0] && micband_display_qr_ready();
#ifdef MICBAND_HW_V2
  /* Never render the unresolved "----" placeholder or infer an ID from a
   * disconnected link. The real persisted suffix is published under this lock. */
  if (g_display.pairable_id_requested && !bound_connection_active && !pairing_message[0] &&
      g_ble.id_suffix[4] == 0 &&
      strspn(g_ble.id_suffix, "0123456789ABCDEFabcdef") == 4u) {
    memcpy(pairable_id, g_ble.id_suffix, 4u);
  }
  g_display.pairable_id_inflight = pairable_id[0] != 0;
  show_qr = show_qr && g_display.pairable_id_inflight;
  if (show_qr) g_display.pair_qr_may_show = true;
#else
  memcpy(pairable_id, g_ble.id_suffix, sizeof(pairable_id) - 1u);
  ring_active = micband_sf32_idea_recording_active();
  frame_generation = g_display.desired_generation;
  pairing_generation = g_display.pairing_generation;
#endif
  rt_mutex_release(g_display.mutex);

  /* Auth/repair can change while wallpaper I/O yields between image bands.
   * Resolve even the fallback Waiting/ID/hint before drawing the first band.
   * Do not hold the display mutex across auth lookup (which may consult storage).
   * Later state updates keep their own dirty generation for the next frame. */
#ifdef MICBAND_HW_V2
  const unsigned board = 2;
  if (show_qr && micband_sf32_auth_bound()) {
    show_qr = false;
    pairable_id[0] = 0;
  }
  snprintf(connection_text, sizeof(connection_text), "%s", pairing_message);
  connection_hint[0] = 0;
#else
  const unsigned board = 1;
  micband_display_resolve_connection_overlay(bound_connection_active, pairing_message, pairable_id,
      connection_text, sizeof(connection_text), connection_hint, sizeof(connection_hint));
  show_qr = show_qr && strcmp(connection_text, pairable_id) == 0;
#endif
  if (show_qr && strcmp(g_display.qr_id, pairable_id) != 0) {
    show_qr = micband_pair_qr_encode(&g_display.pair_qr, board, pairable_id);
    if (show_qr) memcpy(g_display.qr_id, pairable_id, sizeof(g_display.qr_id));
    else g_display.qr_id[0] = 0;
  }

  ++g_diag_frame_id;
  g_diag_submitted_lines = 0;
  micband_diag_event(MICBAND_DIAG_FRAME_BEGIN, g_diag_frame_id,
      (charging_active ? 1u : 0u) | (bound_connection_active ? 2u : 0u) |
      (g_display.rotate ? 4u : 0u) | (pairing_message[0] ? 8u : 0u) |
      (force ? 16u : 0u), charging_percent);
#ifndef MICBAND_HW_V2
  if (!micband_display_jdi_recover_driver()) {
    if (rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
      g_display.rendering_wallpaper_pixels = RT_NULL;
      rt_mutex_release(g_display.mutex);
    }
    micband_diag_event(MICBAND_DIAG_FRAME_END, g_diag_frame_id, 0, 0);
    return false;
  }
#endif
  const uint16_t max_lines = g_display.buffer_lines ? g_display.buffer_lines : g_display.height;
  bool all_rendered = true;
  for (uint16_t y = 0; y < g_display.height; y = (uint16_t)(y + max_lines)) {
    const uint32_t band_started_ms = rt_tick_get_millisecond();
    uint16_t lines = (uint16_t)(g_display.height - y);
    if (lines > max_lines) lines = max_lines;
    /* 旋转模式:内容通道不碰 LCD(只写影子帧),送屏统一在 flush_rotated */
    if (!g_display.rotate && !micband_display_wait_lcd_ready()) {
      all_rendered = false;
      break;
    }
    g_display.render_y = y;
    g_display.render_lines = lines;
    /* 状态页已删除:无论是否收到过壁纸,一律壁纸模式(无图时走内置图案兜底) */
    micband_display_render_wallpaper(&wallpaper);
    if (show_qr) {
      micband_display_draw_pair_qr(&g_display.pair_qr, pairable_id);
    } else {
#ifdef MICBAND_HW_V2
      micband_display_render_connection_overlay(connection_text, connection_hint);
#else
      micband_display_draw_connection_overlay(connection_text, connection_hint);
#endif
    }
    /* 电量/充电状态放在屏幕顶部,与中央连接浮窗互不遮挡。 */
#ifdef MICBAND_HW_V2
    /* 六色墨水屏只显示充电/满电,不显示百分比。上游仅在插入、拔出、满电
     * 状态变化时唤醒本渲染,避免为电量细节反复全刷。 */
    (void)battery_status_available;
    (void)charging_percent;
    /* CHG/FULL and W are overlaid only after quantization, preserving the
     * clean wallpaper; the same frame-start charge snapshot is sent below. */
#else
    /* JDI 只在充电期间显示电量和小闪电。拔电会触发整帧重绘，二者一起清除；
     * 非充电时的电量详情只在 App 查看。 */
    if (battery_status_available && charging_active) {
      char chip[16];
      snprintf(chip, sizeof(chip), "%u%%", (unsigned)charging_percent);
      const uint8_t chip_scale = 2;
      const int chip_w = micband_display_text_width(chip, chip_scale);
      const int chip_x = ((int)g_display.width - chip_w) / 2;
      const int chip_y = 8;
      micband_display_draw_text_blend(
          chip_x + 1, chip_y + 1, chip, MICBAND_RGB565(0, 0, 0), chip_scale, 120);
      micband_display_draw_text_blend(
          chip_x, chip_y, chip, MICBAND_RGB565(244, 203, 76), chip_scale, 245);
      const int bolt_x = chip_x - 13;
      const uint16_t bolt = MICBAND_RGB565(244, 203, 76);
      micband_display_fill_rect(bolt_x + 5, chip_y, 4, 5, bolt);
      micband_display_fill_rect(bolt_x + 2, chip_y + 4, 7, 5, bolt);
      micband_display_fill_rect(bolt_x + 5, chip_y + 8, 4, 5, bolt);
      micband_display_fill_rect(bolt_x + 4, chip_y + 12, 3, 3, bolt);
    }
#endif
    /* 灵感记录进行中:贴屏缘完整圆环 10px 亮琥珀(按键单击开关,结束即消失) */
#ifdef MICBAND_HW_V2
    const bool diag_ring_active = micband_sf32_idea_recording_active();
#else
    /* One logical snapshot for the entire JDI frame, even if another press
     * arrives while wallpaper I/O or scheduling pauses an individual band. */
    const bool diag_ring_active = ring_active;
#endif
    micband_diag_event(MICBAND_DIAG_FRAME_BAND, g_diag_frame_id, y, diag_ring_active);
    if (diag_ring_active) {
      micband_display_fill_ring(10, 0xFD20 /* 亮琥珀 RGB565 */);
    }
    if (g_display.rotate) {
      memcpy(g_display_shadow + (uint32_t)y * g_display.width,
             g_display.buffer,
             (uint32_t)lines * g_display.width * sizeof(uint16_t));
    } else if (!micband_display_flush_band(y, lines)) {
      if (g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
      all_rendered = false;
      break;
    }
    const uint32_t band_elapsed_ms = rt_tick_get_millisecond() - band_started_ms;
    if (band_elapsed_ms > 50u) {
      micband_diag_event(MICBAND_DIAG_BAND_SLOW, g_diag_frame_id, y, band_elapsed_ms);
    }
  }
  bool result = all_rendered;
  if (g_display.rotate) {
#ifdef MICBAND_HW_V2
    result = all_rendered && micband_display_flush_rotated(force,
        business_warning_visible, status_only, show_qr ? NULL : pairable_id, show_qr,
        charging_active ? (charging_full ? 2u : 1u) : 0u);
#else
    result = all_rendered && micband_display_flush_rotated(force,
        business_warning_visible, false, 0, false, 0u);
  } else {
    const bool drained = micband_display_wait_lcd_ready();
    if (drained && g_display.lcd_flush_sem) rt_sem_release(g_display.lcd_flush_sem);
    result = all_rendered && drained &&
             g_diag_submitted_lines == g_display.height;
#endif
  }
#ifdef MICBAND_HW_V2
  if (!g_display.rotate) result = true;
#endif
#ifndef MICBAND_HW_V2
  if (result && g_display.mutex &&
      rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
    g_display.presented_generation = frame_generation;
    if (micband_display_pairing_ack_matches(pairing_generation,
                                            g_display.pairing_generation,
                                            pairing_message,
                                            g_display.pairing_message) &&
        g_display.pairing_presented_at_ms == 0) {
      const uint32_t now_ms = rt_tick_get_millisecond();
      g_display.pairing_presented_at_ms = now_ms ? now_ms : 1u;
    }
    rt_mutex_release(g_display.mutex);
  }
#endif
  micband_diag_event(MICBAND_DIAG_FRAME_END, g_diag_frame_id,
                    g_diag_submitted_lines, result);
#ifdef MICBAND_HW_V2
  bool id_visible = false;
  const bool id_known = micband_sf32_epd_fast_id_state(&id_visible);
#endif
  if (rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
#ifdef MICBAND_HW_V2
    /* The actual ID may clear on wallpaper replacement, even if another
     * requested indicator is unsupported. Never overwrite a newer intent. */
    if (id_known) {
      g_display.pairable_id_presented = id_visible;
      if (!id_visible) g_display.pair_qr_may_show = false;
    }
    if (result) g_display.pair_qr_may_show = show_qr;
    g_display.pairable_id_inflight = false;
#endif
    g_display.rendering_wallpaper_pixels = RT_NULL;
    rt_mutex_release(g_display.mutex);
  }
  return result;
}

/* 外部状态变化(灵感圈亮灭)即时唤醒渲染线程,不等 3s 周期。
 * V1 uses fixed priority 19; V2 retains its original temporary boost.
 * 必须同时置 status_dirty——渲染线程的跳过条件是
 * wallpaper_active && !wallpaper_dirty && !status_dirty,只放信号量不置脏,
 * 线程醒来即跳过渲染。出厂壁纸常驻(install_factory_wallpaper 开机即装)后
 * 该条件恒成立,速记亮圈从未画上(设备:录音成功但外圈不亮)。
 * 六个调用方全是亮圈开/关路径,都需要一次重绘,统一在这里置脏正确。 */
void micband_sf32_display_kick(void) {
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display kick lock failed; request skipped");
    return;
  }
  /* mutex 尚未创建只会发生在显示线程启动前，此时无并发，可安全预置状态。 */
#ifdef MICBAND_HW_V2
  micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_INTERACT);
#else
  micband_display_request_locked(MICBAND_DISPLAY_REASON_INTERACT, false);
#endif
  if (has_mutex) rt_mutex_release(g_display.mutex);
#ifdef MICBAND_HW_V2
  micband_display_v2_priority(true);
#endif
  if (g_display.render_sem) rt_sem_release(g_display.render_sem);
}

#ifdef MICBAND_HW_V2
void micband_sf32_display_request_wallpaper_cleanup(void) {
  if (!g_display.mutex || rt_mutex_take(g_display.mutex, 0) != RT_EOK) return;
  const bool idle = g_display.available && g_display.running && !g_display.ota_paused &&
      !g_display.frame_in_progress && !g_display.wallpaper_dirty && !g_display.status_dirty &&
      !g_display.pairing_message[0] && !g_display.pairable_id_requested && !g_display.pair_qr_may_show;
  if (idle) g_display.wallpaper_cleanup_pending = true;
  rt_mutex_release(g_display.mutex);
  if (idle && g_display.render_sem) rt_sem_release(g_display.render_sem);
}
#endif

static void micband_display_thread(void *parameter) {
  (void)parameter;
#ifndef MICBAND_HW_V2
  const uint32_t visual_grace_ms = MICBAND_JDI_WAITING_GRACE_MS;
#endif
#ifndef MICBAND_HW_V2
  uint32_t retry_delay_ms = 0;
  micband_diag_event(MICBAND_DIAG_RENDER_SCHED, 0,
                    ((uint32_t)MICBAND_DISPLAY_THREAD_PRIORITY << 16) | 3u, 0);
#endif
  while (g_display.running) {
    bool render = false;
    bool wallpaper_active = false;
    bool wallpaper_dirty = false;
    bool status_dirty = false;
    bool force_refresh = false;
    uint32_t refresh_reasons = 0;
    uint32_t render_generation = 0;
#ifndef MICBAND_HW_V2
    bool render_failed = false;
    bool newer_state_after_failure = false;
    bool pending_after_frame = false;
#endif
#ifdef MICBAND_HW_V2
    bool render_clears_retained_frame = false;
    bool clean_wallpaper = false;
    bool urgent_for_frame = false;
    uint32_t frame_urgent_generation = 0;
    bool pending_after_frame = false;
    bool urgent_after_frame = false;
    bool retry_parked = false;
    bool promote_urgent = false;
    uint32_t retry_delay_ms = 0;
    uint32_t recovery_wait_ms = 0;
#else
    uint32_t waiting_grace_remaining_ms = 0;
#endif
    if (!g_display.mutex ||
        rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
      LOG_W("display state lock failed; retry later");
      rt_thread_mdelay(20);
      continue;
    }
    render = g_display.available && !g_display.ota_paused;
#ifdef MICBAND_HW_V2
    if (g_display.io_recovery_scheduled) {
      const uint32_t now_ms = rt_tick_get_millisecond();
      if ((int32_t)(now_ms - g_display.io_recovery_due_ms) >= 0) {
        g_display.io_recovery_scheduled = false;
        ++g_display.io_recovery_attempts;
        g_display.render_retry_parked = false;
        g_display.urgent_retry_parked = false;
      } else {
        recovery_wait_ms = g_display.io_recovery_due_ms - now_ms;
      }
    }
#endif
#ifndef MICBAND_HW_V2
      const uint32_t now_ms = rt_tick_get_millisecond();
      if (g_display.bound_disconnect_pending &&
          (uint32_t)(now_ms - g_display.bound_disconnect_since_ms) >=
              visual_grace_ms) {
        g_display.bound_disconnect_pending = false;
        g_display.bound_disconnect_since_ms = 0;
        if (g_display.bound_connection_active) {
          g_display.bound_connection_active = false;
          micband_display_request_locked(MICBAND_DISPLAY_REASON_LINK, false);
          LOG_I("display link grace expired; Waiting refresh committed");
        }
      } else if (g_display.bound_disconnect_pending) {
        waiting_grace_remaining_ms = visual_grace_ms -
            (uint32_t)(now_ms - g_display.bound_disconnect_since_ms);
      }
#endif
      wallpaper_active = g_display.wallpaper.active;
      wallpaper_dirty = g_display.wallpaper_dirty;
      status_dirty = g_display.status_dirty;
#ifdef MICBAND_HW_V2
      /* Unsupported/no-op status must remain consumed even on fallback art. */
      if (!wallpaper_dirty && !status_dirty) render = false;
#else
      if (wallpaper_active && !wallpaper_dirty && !status_dirty) render = false;
#endif
      if (g_display.render_retry_parked) render = false;
#ifdef MICBAND_HW_V2
      if (g_display.urgent_retry_parked) render = false;
      /* OTA owns radio/flash bandwidth. Coalesce only ordinary status frames;
       * retain dirty bits and the normal timed sleep, never spin/requeue here.
       * First/wallpaper and explicit interaction frames are not suppressed. */
      const uint32_t ota_defer_reasons = MICBAND_DISPLAY_REASON_CHARGE |
          MICBAND_DISPLAY_REASON_WARNING | MICBAND_DISPLAY_REASON_LINK;
      if (micband_ota_session_active() && !wallpaper_dirty &&
          g_display.presented_generation != 0 && g_display.refresh_reason_mask != 0 &&
          (g_display.refresh_reason_mask & ~ota_defer_reasons) == 0) render = false;
#endif
      /* 先消费本轮 dirty,再开始渲染。渲染期间若状态再次变化,setter 会重新置
       * dirty+release sem,下一轮立即补画；若放到渲染后清零会吞掉这次新变化。 */
      if (render) {
        g_display.frame_in_progress = true;
#ifdef MICBAND_HW_V2
        g_display.wallpaper_dirty = false;
#else
        /* Also consume an inactive/fallback wallpaper update. Otherwise its
         * stale dirty flag could keep the JDI urgent loop running forever. */
        g_display.wallpaper_dirty = false;
#endif
        g_display.status_dirty = false;
        force_refresh = g_display.force_refresh;
        refresh_reasons = g_display.refresh_reason_mask;
        render_generation = g_display.desired_generation;
#ifdef MICBAND_HW_V2
        urgent_for_frame = g_display.urgent_generation != 0 &&
                           micband_display_generation_after(
                               g_display.urgent_generation,
                               g_display.presented_generation);
        frame_urgent_generation = urgent_for_frame
            ? g_display.urgent_generation
            : 0;
        if (urgent_for_frame) {
          force_refresh = true;
          promote_urgent = true;
        }
        /* 这一帧取到的快照已是“绑定连接有效且无配对浮层”。成功送屏后，
         * 冷启动前遗留的物理画面即可视为已被当前状态覆盖。 */
        render_clears_retained_frame =
            g_display.bound_connection_active &&
            g_display.pairing_message[0] == 0;
        g_display.frame_in_progress = true;
#endif
        g_display.force_refresh = false;
        g_display.refresh_reason_mask = 0;
      }
    #ifdef MICBAND_HW_V2
      if (g_display.wallpaper_cleanup_pending) {
        g_display.wallpaper_cleanup_pending = false;
        clean_wallpaper = g_display.available && !g_display.ota_paused &&
            !g_display.frame_in_progress && !g_display.wallpaper_dirty && !g_display.status_dirty &&
            !g_display.pairing_message[0] && !g_display.pairable_id_requested && !g_display.pair_qr_may_show;
        if (clean_wallpaper) g_display.frame_in_progress = true;
      }
    #endif
    rt_mutex_release(g_display.mutex);
#ifdef MICBAND_HW_V2
    if (clean_wallpaper) {
      const bool cleaned = micband_sf32_app_wallpaper_cleanup_allowed() &&
          micband_sf32_epd_clean_wallpaper();
      rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER);
      g_display.frame_in_progress = false;
      /* Recompose from current intents, not from a pre-cleanup status snapshot. */
      if (cleaned) micband_display_request_locked(MICBAND_DISPLAY_REASON_WARNING, false);
      rt_mutex_release(g_display.mutex);
      continue;
    }
    if (promote_urgent) micband_display_v2_priority(true);
#endif
    if (render) {
      micband_diag_event(MICBAND_DIAG_FRAME_CAUSE, g_diag_frame_id + 1u,
                        render_generation, refresh_reasons);
#ifdef MICBAND_HW_V2
      const uint32_t render_started_ms = rt_tick_get_millisecond();
      LOG_I("display render start ms=%lu gen=%lu reasons=0x%02lx force=%d",
            (unsigned long)render_started_ms, (unsigned long)render_generation,
            (unsigned long)refresh_reasons, force_refresh ? 1 : 0);
      /* Only an independently requested foundation/pairing visual may use
       * stock refresh. Charge/W/ID/link alone NEVER fall back to full, including
       * unknown content or failed fast I/O. Coalesced wallpaper remains real
       * work and is not discarded merely because a status bit accompanied it. */
      const uint32_t stock_reasons = MICBAND_DISPLAY_REASON_WALLPAPER |
          MICBAND_DISPLAY_REASON_BOOT | MICBAND_DISPLAY_REASON_PAIRING |
          MICBAND_DISPLAY_REASON_INTERACT;
      const bool status_only = !wallpaper_dirty &&
          (refresh_reasons & stock_reasons) == 0;
      const bool presented = micband_display_render(force_refresh, status_only);
      const MicbandSf32EpdFlushResult epd_result =
          presented ? MICBAND_SF32_EPD_PRESENTED
                    : micband_sf32_epd_last_flush_result();
      if (presented) {
        if (g_display.mutex) rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER);
        g_display.frame_in_progress = false;
        if (micband_display_generation_after(render_generation,
                                             g_display.presented_generation)) {
          g_display.presented_generation = render_generation;
        }
        if (render_clears_retained_frame) {
          g_display.retained_frame_unverified = false;
        }
        if (g_display.urgent_generation != 0 &&
            micband_display_generation_at_or_after(
                g_display.presented_generation,
                g_display.urgent_generation)) {
          g_display.urgent_generation = 0;
        }
        g_display.render_retry_generation = 0;
        g_display.render_retry_count = 0;
        g_display.render_retry_parked = false;
        g_display.urgent_retry_count = 0;
        g_display.urgent_retry_parked = false;
        g_display.io_recovery_attempts = 0;
        g_display.io_recovery_scheduled = false;
        urgent_after_frame = g_display.urgent_generation != 0 &&
                             micband_display_generation_after(
                                 g_display.urgent_generation,
                                 g_display.presented_generation);
        pending_after_frame = g_display.status_dirty || g_display.wallpaper_dirty;
        if (g_display.mutex) rt_mutex_release(g_display.mutex);
        LOG_I("display presented gen=%lu reasons=0x%02lx force=%d ms=%lu elapsed=%lu",
              (unsigned long)render_generation,
              (unsigned long)refresh_reasons,
              force_refresh ? 1 : 0,
              (unsigned long)rt_tick_get_millisecond(),
              (unsigned long)(rt_tick_get_millisecond() - render_started_ms));
      } else if (epd_result == MICBAND_SF32_EPD_UNSUPPORTED) {
        /* Capability refusal is terminal for THIS snapshot, not a physical
         * presentation and not a retry/recovery trigger. Setters have already
         * queued any newer generation; never clear their reasons or dirty bits. */
        if (g_display.mutex) rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER);
        g_display.frame_in_progress = false;
        if (g_display.urgent_generation != 0 &&
            micband_display_generation_at_or_after(render_generation,
                                                   g_display.urgent_generation)) {
          g_display.urgent_generation = 0;
          g_display.urgent_retry_count = 0;
          g_display.urgent_retry_parked = false;
        }
        if (g_display.desired_generation == render_generation) {
          g_display.render_retry_generation = 0;
          g_display.render_retry_count = 0;
          g_display.render_retry_parked = false;
          g_display.io_recovery_scheduled = false;
        }
        pending_after_frame = g_display.status_dirty || g_display.wallpaper_dirty;
        urgent_after_frame = g_display.urgent_generation != 0;
        if (g_display.mutex) rt_mutex_release(g_display.mutex);
        LOG_W("display unsupported gen=%lu reasons=0x%02lx consumed no-full no-presented",
              (unsigned long)render_generation, (unsigned long)refresh_reasons);
      } else {
        /* EPD 忙/节流/失败：本轮消费的原因和高优先级标志必须放回，
         * 下一轮只渲染最新状态，不丢事件也不回放旧帧。 */
        if (g_display.mutex) rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER);
        g_display.frame_in_progress = false;
        g_display.status_dirty = true;
        if (wallpaper_dirty) g_display.wallpaper_dirty = true;
        g_display.refresh_reason_mask |= refresh_reasons;
        g_display.force_refresh = g_display.force_refresh || force_refresh;
        const bool newer_state = g_display.desired_generation != render_generation;
        if (epd_result == MICBAND_SF32_EPD_THROTTLED) {
          /* Normal cooldown is not a hardware failure and must never consume
           * the bounded recovery budget. Wake at its deadline, not a 3s poll. */
          retry_delay_ms = micband_sf32_epd_retry_after_ms();
          if (retry_delay_ms == 0) retry_delay_ms = 1u;
          if (retry_delay_ms > 20000u) retry_delay_ms = 20000u;
        } else if (epd_result == MICBAND_SF32_EPD_LOCK_BUSY) {
          // Another waveform owns the lock; no physical attempt has failed.
          retry_delay_ms = MICBAND_V2_LOCK_RETRY_MS;
        } else if (!newer_state && urgent_for_frame &&
                   frame_urgent_generation != 0 &&
                   g_display.urgent_generation == frame_urgent_generation) {
          /* Charge only the urgent generation that was actually rendered. A
           * repair/pairing request arriving during an older charging frame gets
           * a completely fresh budget and runs next without delay. */
          if (g_display.urgent_retry_count < 0xffu) {
            ++g_display.urgent_retry_count;
          }
          if (g_display.urgent_retry_count >= MICBAND_V2_IO_RETRY_MAX) {
            g_display.urgent_retry_parked = true;
            LOG_E("EPD render gen=%lu parked after %u failures result=%u",
                  (unsigned long)render_generation,
                  g_display.urgent_retry_count,
                  (unsigned)epd_result);
          } else {
            retry_delay_ms = micband_display_v2_retry_delay(
                g_display.urgent_retry_count);
          }
        } else if (!newer_state) {
          if (g_display.render_retry_generation != render_generation) {
            g_display.render_retry_generation = render_generation;
            g_display.render_retry_count = 0;
          }
          if (g_display.render_retry_count < 0xffu) {
            ++g_display.render_retry_count;
          }
          if (g_display.render_retry_count >= MICBAND_V2_IO_RETRY_MAX) {
            g_display.render_retry_parked = true;
            LOG_E("EPD normal render gen=%lu parked after %u failures result=%u",
                  (unsigned long)render_generation,
                  g_display.render_retry_count,
                  (unsigned)epd_result);
          } else {
            retry_delay_ms = micband_display_v2_retry_delay(
                g_display.render_retry_count);
          }
        }
        /* A newer state always wins immediately; an old failed frame must not
         * impose its delay or parked state on the new generation. */
        if (newer_state) retry_delay_ms = 0;
        retry_parked = g_display.urgent_retry_parked ||
                       g_display.render_retry_parked;
        if (!newer_state && retry_parked &&
            g_display.desired_generation != g_display.presented_generation &&
            !g_display.io_recovery_scheduled &&
            g_display.io_recovery_attempts < MICBAND_V2_IO_RECOVERY_MAX) {
          // Finite recovery avoids endless faulty EPD waveforms;
          // after all three slow attempts, a new display event is required.
          recovery_wait_ms = micband_display_v2_recovery_delay(
              g_display.io_recovery_attempts);
          g_display.io_recovery_due_ms = rt_tick_get_millisecond() + recovery_wait_ms;
          g_display.io_recovery_scheduled = true;
        }
        urgent_after_frame = g_display.urgent_generation != 0 &&
                             micband_display_generation_after(
                                 g_display.urgent_generation,
                                 g_display.presented_generation) &&
                             !retry_parked;
        pending_after_frame = !retry_parked &&
                              (g_display.status_dirty || g_display.wallpaper_dirty);
        if (g_display.mutex) rt_mutex_release(g_display.mutex);
        LOG_W("display deferred gen=%lu reasons=0x%02lx force=%d result=%u retry=%lums parked=%d ms=%lu elapsed=%lu",
              (unsigned long)render_generation,
              (unsigned long)refresh_reasons,
              force_refresh ? 1 : 0,
              (unsigned)epd_result,
              (unsigned long)retry_delay_ms,
              retry_parked ? 1 : 0,
              (unsigned long)rt_tick_get_millisecond(),
              (unsigned long)(rt_tick_get_millisecond() - render_started_ms));
      }
#else
      const bool presented = micband_display_render(force_refresh, false);
      bool jdi_presented = presented;
      if (jdi_presented && wallpaper_active && wallpaper_dirty) {
        rt_thread_mdelay(20);
        jdi_presented = micband_display_render(false, false);
      }
      render_failed = !jdi_presented;
      if (g_display.mutex &&
          rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
        g_display.frame_in_progress = false;
        if (render_failed) {
          /* Never discard a failed/partial frame. Merge with newer state, then
           * retry the latest snapshot after a bounded delay, not an event spin. */
          g_display.status_dirty = true;
          g_display.refresh_reason_mask |= refresh_reasons;
          g_display.force_refresh = g_display.force_refresh || force_refresh;
          if (wallpaper_dirty) g_display.wallpaper_dirty = true;
          newer_state_after_failure = g_display.desired_generation != render_generation;
          /* A failed charging frame cannot spend or park a ring/pairing request
           * that arrived while it was drawing. Only charge its own generation. */
          if (!newer_state_after_failure) {
            if (g_display.render_retry_generation != render_generation) {
              g_display.render_retry_generation = render_generation;
              g_display.render_retry_count = 0;
            }
            if (g_display.render_retry_count < 0xffu) {
              ++g_display.render_retry_count;
            }
            if (g_display.render_retry_count >= MICBAND_JDI_AUTO_RETRY_MAX) {
              g_display.render_retry_parked = true;
              LOG_E("JDI render gen=%lu parked after %u failures; next state change retries",
                    (unsigned long)render_generation, g_display.render_retry_count);
            }
          }
        } else {
          g_display.render_retry_generation = 0;
          g_display.render_retry_count = 0;
          g_display.render_retry_parked = false;
        }
        pending_after_frame = !g_display.render_retry_parked &&
                              (g_display.status_dirty || g_display.wallpaper_dirty);
        rt_mutex_release(g_display.mutex);
      }
#endif
    }
#ifdef MICBAND_HW_V2
    /* Do not drop an urgent request merely because a charging frame was already
     * in progress. Keep the boost until its latest generation is physically
     * presented once; then clear it so queued charging state can run normally. */
    /* Demote first, then re-read the current promise. This closes the race in
     * which a setter boosts for a new repair just before an old frame tail
     * blindly demotes the display thread. A setter arriving after this recheck
     * performs its own boost, so either ordering converges to the right level. */
    micband_display_v2_priority(false);
    bool urgent_priority_now = urgent_after_frame && !retry_parked;
    if (g_display.mutex &&
        rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
      urgent_priority_now = g_display.urgent_generation != 0 &&
          micband_display_generation_after(g_display.urgent_generation,
                                            g_display.presented_generation) &&
          !g_display.urgent_retry_parked;
      rt_mutex_release(g_display.mutex);
    }
    if (urgent_priority_now) micband_display_v2_priority(true);
    if (retry_delay_ms != 0 && !retry_parked) {
      /* A new urgent event releases render_sem and must interrupt an old
       * charging-frame backoff instead of waiting up to another second. */
      if (g_display.render_sem) {
        rt_sem_take(g_display.render_sem,
                    rt_tick_from_millisecond(retry_delay_ms));
      } else {
        rt_thread_mdelay(retry_delay_ms);
      }
      continue;
    }
    if (pending_after_frame) {
      /* A request that arrived during the physical waveform owns the immediate
       * next frame. This is latest-state composition, never stale-frame replay. */
      continue;
    }
#else
    if (render_failed) {
      if (newer_state_after_failure) {
        retry_delay_ms = 0;
        rt_thread_mdelay(10); // Preserve encoder fairness before the fresh frame.
        continue;
      }
      if (g_display.render_retry_parked) {
        retry_delay_ms = 0;
      } else {
      retry_delay_ms = retry_delay_ms ? retry_delay_ms * 2u : 100u;
      if (retry_delay_ms > 1000u) retry_delay_ms = 1000u;
      micband_diag_event(MICBAND_DIAG_RENDER_SCHED, g_diag_frame_id,
                        (retry_delay_ms << 16) | 2u, render_generation);
      rt_thread_mdelay(retry_delay_ms);
      continue;
      }
    }
    retry_delay_ms = 0;
    if (render) rt_thread_mdelay(10);
    if (pending_after_frame) {
      /* A burst of key/charger events cannot monopolize priority 19. Keep the
       * pending generation queued, after the inter-frame yield above. */
      continue;
    }
#endif
    uint32_t wait_ms = wallpaper_active ? 30000 : MICBAND_DISPLAY_REFRESH_MS;
#ifdef MICBAND_HW_V2
    if (recovery_wait_ms != 0 && recovery_wait_ms < wait_ms) wait_ms = recovery_wait_ms;
#endif
#ifndef MICBAND_HW_V2
    /* 仅 JDI 按断连宽限期的剩余时间唤醒, 避免快速重连时闪出 Waiting. */
    if (g_display.mutex &&
        rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
      if (g_display.bound_disconnect_pending) {
        const uint32_t elapsed = rt_tick_get_millisecond() -
                                 g_display.bound_disconnect_since_ms;
        waiting_grace_remaining_ms = elapsed >= visual_grace_ms
            ? 1u
            : visual_grace_ms - elapsed;
      } else {
        waiting_grace_remaining_ms = 0;
      }
      rt_mutex_release(g_display.mutex);
    }
    if (waiting_grace_remaining_ms != 0 && waiting_grace_remaining_ms < wait_ms) {
      wait_ms = waiting_grace_remaining_ms;
    }
#endif
    if (g_display.render_sem) {
      rt_sem_take(g_display.render_sem, rt_tick_from_millisecond(wait_ms));
    } else {
      rt_thread_mdelay(wait_ms);
    }
  }
}

static void micband_ble_note_tx_bytes(size_t len) {
  const uint32_t now = rt_tick_get_millisecond();
  if (g_ble.tx_window_start_ms == 0) {
    g_ble.tx_window_start_ms = now;
    g_ble.tx_window_bytes = 0;
  }
  g_ble.tx_window_bytes += (uint32_t)len;
  g_ble.tx_last_success_ms = now;

  const uint32_t elapsed = now - g_ble.tx_window_start_ms;
  if (elapsed >= MICBAND_DISPLAY_REFRESH_MS) {
    g_ble.tx_rate_x10_kbps =
        (uint32_t)(((uint64_t)g_ble.tx_window_bytes * 10000ULL) /
                   ((uint64_t)elapsed * 1024ULL));
    g_ble.tx_window_start_ms = now;
    g_ble.tx_window_bytes = 0;
  }
}

static bool parse_crc32_text(const char *text, uint32_t *value) {
  if (!text || !value) return false;
  while (*text == ' ' || *text == '\r' || *text == '\n' || *text == '\t') text++;
  uint32_t parsed = 0;
  bool saw_digit = false;
  for (int i = 0; i < 8 && *text; ++i, ++text) {
    uint8_t nibble;
    if (*text >= '0' && *text <= '9') {
      nibble = (uint8_t)(*text - '0');
    } else if (*text >= 'a' && *text <= 'f') {
      nibble = (uint8_t)(*text - 'a' + 10);
    } else if (*text >= 'A' && *text <= 'F') {
      nibble = (uint8_t)(*text - 'A' + 10);
    } else {
      break;
    }
    saw_digit = true;
    parsed = (parsed << 4) | nibble;
  }
  if (!saw_digit) return false;
  *value = parsed;
  return true;
}

// Only a confirmed missing path counts as absent.
static int path_status_locked(const char *path, struct stat *st) {
  errno = 0;
  if (stat(path, st) == 0) return 1;
  return (errno == ENOENT || errno == -ENOENT) ? 0 : -1;
}

// mbfs owns this boot-only veto. An ambiguous directory write may look
// complete in cache. Never evict an earlier failure to admit a later one.
static char publication_holds[4][64];

static char *publication_slot(const char *name) {
  char *empty = NULL;
  for (size_t i = 0; i < sizeof(publication_holds) / sizeof(publication_holds[0]); ++i) {
    char *slot = publication_holds[i];
    if (!*slot) empty = slot;
    else if (name && strcmp(slot, name) == 0) return slot;
  }
  return empty;
}

static bool publication_held(const char *name) {
  const char *slot = publication_slot(name);
  return slot && *slot;
}

static int recording_marker(const char *root, const char *name) {
  if (publication_held(name)) return 1;
  char path[128];
  struct stat st;
  const int n = snprintf(path, sizeof(path), "%s/%s.wip", root, name);
  if (n < 0 || (size_t)n >= sizeof(path)) return -1;
  return path_status_locked(path, &st);
}

static bool acked_line_matches(const char *line, size_t line_len, const char *name) {
  return line && name && strlen(name) == line_len && strncmp(line, name, line_len) == 0;
}

static int acked_name_status(const char *root, const char *name) {
  if (!root || !name || !name[0]) return -1;
  char path[128];
  char line[96];
  size_t line_len = 0;
  format_path(path, sizeof(path), "%s/ACKED.txt", root);
  errno = 0;
  int fd = open(path, O_RDONLY | O_BINARY, 0);
  if (fd < 0) return (errno == ENOENT || errno == -ENOENT) ? 0 : -1;
  char chunk[256];
  int count;
  while ((count = read(fd, chunk, sizeof(chunk))) > 0) {
    for (int i = 0; i < count; ++i) {
      const char ch = chunk[i];
      if (ch == '\n' || ch == '\r') {
        if (acked_line_matches(line, line_len, name)) {
          return close(fd) == 0 ? 1 : -1;
        }
        line_len = 0;
      } else if (line_len < sizeof(line) - 1) {
        line[line_len++] = ch;
      }
    }
  }
  const bool matched = acked_line_matches(line, line_len, name);
  return close(fd) != 0 || count < 0 ? -1 : (matched ? 1 : 0);
}

static bool acked_contains_name(const char *root, const char *name, bool *known) {
  const int status = acked_name_status(root, name);
  *known = status >= 0;
  return status == 1;
}

int micband_sf32_storage_acked_name_status(const char *root, const char *name) {
  if (!storage_lock(11)) return -1;
  const int status = acked_name_status(root, name);
  storage_unlock();
  return status;
}

static bool remove_file_if_exists(const char *path) {
  errno = 0;
  return unlink(path) == 0 || errno == ENOENT || errno == -ENOENT;
}

static bool storage_clear_remove_path(const char *path, void *context) {
  (void)context;
  // Only sidecars are optional. An enumerated audio file must be removed.
  if (ends_with(path, ".opus")) return unlink(path) == 0;
  return remove_file_if_exists(path);
}

static bool storage_clear_path_exists(const char *path, void *context) {
  errno = 0;
  if (access(path, 0) == 0) return true;
  if (errno == ENOENT || errno == -ENOENT) return false;
  *(bool *)context = false;
  return true;  // Unknown audio ownership: keep the sidecar.
}

static bool prune_sidecar(const char *path) {
  if (access(path, 0) != 0) return errno == ENOENT || errno == -ENOENT;
  return unlink(path) == 0;
}

enum { PRUNE_RESELECT = -2, PRUNE_RETRIES = 2 };

static int remove_audio_file_set(const char *root, const char *name, const char *reason,
                                 const MicbandSf32PrunePolicy *policy) {
  char audio_path[128];
  char start_path[128];
  char crc_path[128];
  format_path(audio_path, sizeof(audio_path), "%s/%s", root, name);
  format_path(start_path, sizeof(start_path), "%s/%s.start", root, name);
  format_path(crc_path, sizeof(crc_path), "%s/%s.crc", root, name);
  if (access(audio_path, 0) != 0) return -1;
  if (policy && !policy->claim(name)) return PRUNE_RESELECT;
  const bool ok = unlink(audio_path) == 0 && prune_sidecar(start_path) && prune_sidecar(crc_path);
  if (policy) policy->release();
  if (ok) {
    LOG_I("pruned %s audio %s", reason, name);
  } else {
    LOG_W("failed to prune %s audio %s", reason, name);
  }
  return ok ? 1 : -1;
}

// Positive: retention order within this ACK class. 0: clean EOF. -1: scan or ledger error.
static int next_prune_audio(DIR *dir, const char *root, bool acked, const char **name,
                            const MicbandSf32PrunePolicy *protected_name) {
  for (;;) {
    errno = 0;
    struct dirent *entry = readdir(dir);
    if (!entry) return errno == 0 ? 0 : -1;
    if (entry->d_type == DT_DIR || !ends_with(entry->d_name, ".opus")) continue;
    const MicbandSf32PruneOrder order = protected_name
        ? protected_name->order(entry->d_name) : MICBAND_PRUNE_NORMAL;
    if (order == MICBAND_PRUNE_KEEP) continue;
    const int status = acked_name_status(root, entry->d_name);
    if (status < 0) return -1;
    if ((status > 0) != acked) continue;
    *name = entry->d_name;
    return order;
  }
}

static int prune_acked_audio_files(const char *root, uint32_t min_free_bytes,
                                   const MicbandSf32PrunePolicy *protected_name) {
  int deleted = 0;
  // Ordinary ACKs first. Only revisit deferred ACKs after a clean pass.
  for (int pass = 0; pass < 2; ++pass) {
    DIR *dir = opendir(root);
    if (!dir) return -1;
    bool deferred = false;
    int next;
    const char *name;
    uint64_t free_bytes;
    while ((next = next_prune_audio(dir, root, true, &name, protected_name)) > 0) {
      const int marker = recording_marker(root, name);
      if (marker < 0) { deleted = -1; break; }
      if (marker) continue;
      if (!pass && next == MICBAND_PRUNE_DEFER) { deferred = true; continue; }
      const int result = remove_audio_file_set(root, name, "ACKed", protected_name);
      if (result < 0) { deleted = result; break; }
      ++deleted;
      if (!free_bytes_for_path(root, &free_bytes)) { deleted = -1; break; }
      if (free_bytes >= min_free_bytes) break;
    }
    if (closedir(dir) != 0 || next < 0) return -1;
    if (deleted < 0 || !deferred) break;
    if (!free_bytes_for_path(root, &free_bytes)) return -1;
    if (free_bytes >= min_free_bytes) break;
  }
  return deleted;
}

static bool find_oldest_unacked_audio_file(const char *root,
                                           char *oldest_name,
                                           size_t oldest_name_len,
                                           char *reserve,
                                           const MicbandSf32PrunePolicy *protected_name) {
  DIR *dir = opendir(root);
  if (!dir) return false;

  int next;
  const char *name;
  char audio_path[128];
  char start_path[128];
  char crc_path[128];
  char start_text[512];
  char crc_text[32];
  int best_order = 0;
  uint64_t oldest_start_ts = 0, reserve_start_ts = 0;
  while ((next = next_prune_audio(dir, root, false, &name, protected_name)) > 0) {
    if (strlen(name) >= oldest_name_len) continue;

    format_path(audio_path, sizeof(audio_path), "%s/%s", root, name);
    format_path(start_path, sizeof(start_path), "%s/%s.start", root, name);
    format_path(crc_path, sizeof(crc_path), "%s/%s.crc", root, name);

    struct stat st;
    errno = 0;
    if (stat(audio_path, &st) != 0) {
      if (errno == ENOENT || errno == -ENOENT) continue;
      break;
    }
    if (st.st_size <= 0) continue;
    errno = 0;
    if (!read_text_file(start_path, start_text, sizeof(start_text)) ||
        !read_text_file(crc_path, crc_text, sizeof(crc_text))) {
      if (errno == ENOENT || errno == -ENOENT) continue;
      break;
    }

    uint32_t crc32 = 0;
    uint64_t start_ts = 0;
    if (!parse_crc32_text(crc_text, &crc32)) continue;
    if (!parse_json_u64(start_text, "start_ts", &start_ts) || start_ts == 0) continue;

    const bool better = !best_order || next < best_order ||
                        (next == best_order && start_ts < oldest_start_ts);
    // Deferring an older name must not hide an I/O error on its marker.
    if (better || next == MICBAND_PRUNE_DEFER) {
      const int marker = recording_marker(root, name);
      if (marker < 0) break;
      if (marker) continue;
    }
    if (better) {
      if (reserve) {
        if (next == best_order) memcpy(reserve, oldest_name, oldest_name_len);
        else reserve[0] = 0;
        reserve_start_ts = oldest_start_ts;
      }
      best_order = next;
      snprintf(oldest_name, oldest_name_len, "%s", name);
      oldest_start_ts = start_ts;
    } else if (reserve && next == best_order && (!reserve[0] || start_ts < reserve_start_ts)) {
      snprintf(reserve, oldest_name_len, "%s", name);
      reserve_start_ts = start_ts;
    }
  }

  // Only a complete scan establishes the oldest eligible recording.
  return closedir(dir) == 0 && next == 0;
}

static int prune_oldest_unacked_audio_files(const char *root, uint32_t min_free_bytes,
                                            const MicbandSf32PrunePolicy *protected_name,
                                            bool last_pass) {
  int deleted = 0;
  for (;;) {
    char oldest_name[96] = {0}, reserve[sizeof(oldest_name)] = {0};
    if (!find_oldest_unacked_audio_file(root, oldest_name, sizeof(oldest_name),
                                        last_pass ? reserve : NULL, protected_name)) return -1;
    if (!oldest_name[0]) break;

    uint64_t free_bytes;
    if (!free_bytes_for_path(root, &free_bytes)) return -1;
    if (free_bytes >= min_free_bytes) break;
    int result = remove_audio_file_set(root, oldest_name, "oldest unACKed", protected_name);
    // Only a newly protected first choice can use the same-class reserve.
    // A release or order change still invalidates both claims.
    if (result == PRUNE_RESELECT && reserve[0] &&
        protected_name->order(oldest_name) == MICBAND_PRUNE_KEEP) {
      const int marker = recording_marker(root, reserve);
      if (marker < 0) return -1;
      if (marker) return PRUNE_RESELECT;
      if (!free_bytes_for_path(root, &free_bytes)) return -1;
      if (free_bytes >= min_free_bytes) break;
      result = remove_audio_file_set(root, reserve, "oldest unACKed", protected_name);
    }
    if (result < 0) return result;
    ++deleted;
    if (!free_bytes_for_path(root, &free_bytes)) return -1;
    if (free_bytes >= min_free_bytes) break;
  }
  return deleted;
}

static void format_path(char *out, size_t out_len, const char *pattern, ...) {
  va_list ap;
  va_start(ap, pattern);
  vsnprintf(out, out_len, pattern, ap);
  va_end(ap);
  out[out_len - 1] = 0;
}

static uint8_t *micband_gatts_get_cbk(uint8_t conn_idx, uint8_t idx, uint16_t *len) {
  static uint8_t empty = 0;
  (void)conn_idx;
  *len = 0;
  if (idx == MICBAND_ATT_NOTIFY_VALUE || idx == MICBAND_ATT_CONTROL_VALUE) {
    *len = 1;
    return &empty;
  }
  return 0;
}

static bool micband_control_payload_contains(const uint8_t *data,
                                             uint16_t len,
                                             const char *token) {
  if (!data || !token) return false;
  const size_t token_len = strlen(token);
  if (token_len == 0 || token_len > len) return false;
  for (size_t i = 0; i + token_len <= len; ++i) {
    if (memcmp(data + i, token, token_len) == 0) return true;
  }
  return false;
}

static uint8_t micband_gatts_set_cbk(uint8_t conn_idx, sibles_set_cbk_t *para) {
  (void)conn_idx;
  if (!para) return 0;

  if (para->idx == MICBAND_ATT_NOTIFY_CCCD && para->len > 0) {
    g_ble.notify_enabled = para->value[0] != 0;
    if (g_ble.notify_enabled) {
      g_ble.cccd_wait_since_ms = 0;
      g_ble.cccd_disconnect_requested_ms = 0;
    } else {
      const uint32_t now_ms = rt_tick_get_millisecond();
      g_ble.cccd_wait_since_ms = now_ms == 0 ? 1 : now_ms;
      g_ble.cccd_disconnect_requested_ms = 0;
    }
    LOG_I("notify cccd enabled=%d", g_ble.notify_enabled);
    return 0;
  }

  if (para->idx == MICBAND_ATT_CONTROL_VALUE) {
    /* 收到中心写入 = 链路确实活着(断链判定的活性证据,见 rx_last_ms 说明) */
    g_ble.rx_last_ms = rt_tick_get_millisecond();
  }
  if (para->idx == MICBAND_ATT_CONTROL_VALUE && g_ble.on_control) {
    /* 壁纸 chunk 与录音同步 chunk ACK 都是正常高频帧。逐帧串口日志会占用
     * BLE 回调上下文并淹没按键/repair 诊断；业务层已有 offset 与 TX 汇总，
     * 因此这里只对低频控制命令保留长度日志。 */
    const bool is_wallpaper_chunk =
        para->len >= 5 &&
        para->value &&
        para->value[0] == 'M' &&
        para->value[1] == 'B' &&
        para->value[2] == 'W' &&
        para->value[3] == 'P' &&
        para->value[4] == 2;
    const bool is_audio_chunk_ack =
        micband_control_payload_contains(para->value, para->len, "\"status\"") &&
        micband_control_payload_contains(para->value, para->len, "\"chunk\"");
    if (!is_wallpaper_chunk && !is_audio_chunk_ack) {
      LOG_I("control write len=%u", para->len);
    }
    g_ble.on_control(para->value, para->len, g_ble.control_user);
  }
  return 0;
}

static void micband_service_init(void) {
  sibles_register_svc_128_t svc;
  if (g_ble.service_handle) return;

  svc.att_db = g_att_db;
  svc.num_entry = MICBAND_ATT_COUNT;
  svc.sec_lvl = BLE_GATT_SERVICE_PERM_NOAUTH |
                BLE_GATT_SERVICE_PERM_UUID_128 |
                BLE_GATT_SERVICE_PERM_MULTI_LINK;
  svc.uuid = g_service_uuid;

  g_ble.service_handle = sibles_register_svc_128(&svc);
  if (g_ble.service_handle) {
    sibles_register_cbk(g_ble.service_handle, micband_gatts_get_cbk, micband_gatts_set_cbk);
  }
}

/* BLE_ADV_EVENT: 1=start callback, 2=stop callback, 3=start request return,
 * 4=stop request return. Flags: connected/advertising/powered/repair armed.
 * Observation only: keep the existing BLE recovery policy untouched. */
static void micband_diag_advertising(uint32_t event, uint32_t result) {
  micband_diag_event(MICBAND_DIAG_BLE_ADV_EVENT, event, result,
                    (g_ble.connected ? 1u : 0u) |
                    (g_ble.advertising_active ? 2u : 0u) |
                    (g_ble.power_on ? 4u : 0u) |
                    (g_pair_repair_reboot_armed ? 8u : 0u));
}

static uint8_t micband_advertising_event(uint8_t event, void *context, void *data) {
  (void)context;
  if (event == SIBLES_ADV_EVT_ADV_STARTED) {
    /* SiFli SDK 在 create/start 失败时同样派发 ADV_STARTED;真正结果在
     * sibles_adv_evt_startted_t.status。必须按 status 判断,避免把"广播实际没起"
     * 误判成恢复成功;data 异常为空也按失败处理,由看门狗节流重试。 */
    const sibles_adv_evt_startted_t *started =
        (const sibles_adv_evt_startted_t *)data;
    const uint8_t status = started ? started->status : 0xffu;
    if (status != 0u) {
      /* 回调不携带 request id，旧 start 的失败可能晚于下一轮请求或成功。
       * 因此失败回调只记诊断，不改状态；当前请求若真的失败，会由唯一 owner
       * 在有界 STARTING 超时后再试，绝不让旧失败覆盖新 ACTIVE/STARTING。 */
      micband_diag_advertising(1, status);
      LOG_E("Micband advertising start failed status=%u; recovery remains armed",
            (unsigned)status);
      return 0;
    }
    if (g_ble.connected) {
      /* 连接建立与自动重播回调交错时，连接态为权威；不可报告假广播。 */
      g_ble.advertising_active = false;
      micband_advertising_state_set(MICBAND_ADV_IDLE);
      micband_diag_advertising(1, status);
      LOG_I("Micband advertising start callback ignored after connection");
      return 0;
    }
    if (g_ble.advertising_state == MICBAND_ADV_STOPPING) {
      /* start 已完成但 stop 也已提交；等真实 STOPPED，不提前放开看门狗。 */
      g_ble.advertising_active = true;
      micband_diag_advertising(1, status);
      LOG_I("Micband advertising start completed while stop is pending");
      return 0;
    }
    g_ble.advertising_active = true;
    micband_advertising_state_set(MICBAND_ADV_ACTIVE);
    g_pair_repair_disconnect_pending = false;
    g_pair_repair_disconnect_requested_ms = 0;
    g_pair_repair_adv_restart_pending = false;
    g_pair_repair_adv_stop_observed = false;
    g_pair_repair_adv_stop_requested_ms = 0;
    if (!micband_pair_repair_complete_if_ready() &&
        g_pair_repair_reboot_armed) {
      LOG_I("Micband advertising ready; waiting for bond-clear persistence state=%u",
            (unsigned)g_pair_repair_bond_clear_state);
    }
    micband_diag_advertising(1, status);
    LOG_I("Micband advertising started");
  } else if (event == SIBLES_ADV_EVT_ADV_STOPPED) {
    if (g_ble.advertising_state != MICBAND_ADV_STOPPING) {
      micband_diag_advertising(2, 0);
      LOG_W("Micband stale advertising stopped callback ignored state=%u",
            (unsigned)g_ble.advertising_state);
      return 0;
    }
    g_ble.advertising_active = false;
    micband_advertising_state_set(MICBAND_ADV_IDLE);
    if (g_pair_repair_adv_restart_pending) {
      g_pair_repair_adv_stop_observed = true;
    }
    micband_diag_advertising(2, 0);
    LOG_I("Micband advertising stopped");
  }
  return 0;
}

static MicbandDeviceIdState g_device_id;
static volatile bool g_device_id_storage_ready;
static volatile bool g_device_id_ready;
static bool g_device_id_worker_started;
static bool g_device_id_published;
static bool g_device_id_name_pending;
static uint8_t g_device_id_name_attempts;
static uint32_t g_device_id_name_last_ms;
static char g_device_id_base_name[24] = "Micband";
static uint8_t g_device_id_random_seed[2];
static bool g_device_id_random_seed_ready;

static const char *micband_device_id_slot(unsigned slot) {
  return slot == 0u ? MICBAND_DEVICE_ID_SLOT_A : MICBAND_DEVICE_ID_SLOT_B;
}

static MicbandDeviceIdReadResult micband_device_id_read(
    void *context, unsigned slot, MicbandDeviceIdRecord *record) {
  (void)context;
  if (storage_breaker_blocked() || !storage_lock(3)) return MICBAND_DEVICE_ID_IO_ERROR;
  const int fd = open(micband_device_id_slot(slot), O_RDONLY | O_BINARY, 0);
  const int open_error = errno;
  if (fd < 0) {
    storage_unlock();
    return open_error == ENOENT || open_error == -ENOENT
        ? MICBAND_DEVICE_ID_MISSING : MICBAND_DEVICE_ID_IO_ERROR;
  }
  const int n = read(fd, record, sizeof(*record));
  uint8_t extra = 0;
  const int tail = n == (int)sizeof(*record) ? read(fd, &extra, 1u) : 0;
  const bool closed = close(fd) == 0;
  storage_unlock();
  if (n < 0 || tail < 0 || !closed) return MICBAND_DEVICE_ID_IO_ERROR;
  return n == (int)sizeof(*record) && tail == 0
      ? MICBAND_DEVICE_ID_READ : MICBAND_DEVICE_ID_INVALID;
}

static bool micband_device_id_write_synced(
    void *context, unsigned slot, const MicbandDeviceIdRecord *record) {
  (void)context;
  if (storage_breaker_blocked() || !storage_lock(1)) return false;
  MicbandDeviceIdRecord existing = {0};
  const MicbandDeviceIdReadResult existing_status =
      micband_device_id_read(NULL, slot, &existing);
  const bool existing_valid = existing_status == MICBAND_DEVICE_ID_READ &&
      micband_device_id_record_valid(&existing);
  const bool same_record = existing_valid &&
      memcmp(&existing, record, sizeof(existing)) == 0;
  if (existing_status == MICBAND_DEVICE_ID_IO_ERROR ||
      (existing_valid && !same_record)) {
    storage_unlock();
    return false;
  }
  const int made = mkdir(MICBAND_DEVICE_ID_DIRECTORY, 0755);
  const int mkdir_error = errno;
  if (made != 0 && mkdir_error != EEXIST && mkdir_error != -EEXIST) {
    storage_unlock();
    return false;
  }
  /* A previous fsync/close/readback may have failed. Re-sync matching bytes
   * without truncating the only valid slot, then the resolver reads them back. */
  const int flags = same_record ? O_RDWR | O_BINARY
      : O_WRONLY | O_CREAT | O_TRUNC | O_BINARY;
  const int fd = open(micband_device_id_slot(slot), flags, 0644);
  if (fd < 0) {
    storage_unlock();
    storage_note_result(false);
    return false;
  }
  const int n = same_record ? (int)sizeof(*record) : write(fd, record, sizeof(*record));
  const bool synced = n == (int)sizeof(*record) && fsync(fd) == 0;
  const bool closed = close(fd) == 0;
  storage_unlock();
  const bool ok = synced && closed;
  storage_note_result(ok);
  return ok;
}

static bool micband_device_id_uid(void *context, uint8_t out[6]) {
  (void)context;
  bd_addr_t addr = {0};
  const int result = bt_mac_addr_generate_via_uid_v2(&addr);
  if (result != 0) {
    LOG_W("device ID UID parse unavailable ret=%d", result);
    return false;
  }
  memcpy(out, addr.addr, 6u);
  return true;
}

static bool micband_device_id_ble(void *context, uint8_t out[6], size_t *length) {
  (void)context;
  /* SDK ble_get_public_address discards the tag length. Short tags must never
   * turn uninitialized tail bytes into a supposedly stable device number. */
  sifli_nvds_read_tag_t tag = {0};
  tag.tag = NVDS_STACK_TAG_BD_ADDRESS;
  tag.length = 6u;
  memset(out, 0, 6u);
  const uint8_t result = sifli_nvds_read_tag_value(&tag, out);
  *length = tag.length;
  return result == NVDS_OK;
}

static bool micband_device_id_random(void *context, uint8_t out[2]) {
  (void)context;
  /* Captured before BLE enable, so this worker never races authentication's
   * shared TRNG handle. It is not published until durable storage succeeds. */
  if (!g_device_id_random_seed_ready) return false;
  memcpy(out, g_device_id_random_seed, 2u);
  return true;
}

static const MicbandDeviceIdIo g_device_id_io = {
    NULL, micband_device_id_read, micband_device_id_write_synced,
    micband_device_id_uid, micband_device_id_ble, micband_device_id_random};

static void micband_device_id_worker(void *parameter) {
  (void)parameter;
  while (!g_device_id_ready) {
    if (!g_ble.power_on || !g_device_id_storage_ready) {
      rt_thread_mdelay(1000);
      continue;
    }
    if (micband_device_id_resolve(&g_device_id, &g_device_id_io, true,
                                  micband_sf32_millis())) {
      rt_enter_critical();
      g_device_id_ready = true;
      rt_exit_critical();
      LOG_I("device ID resolved source=%u; publish pending", g_device_id.source);
      return;
    }
    if (g_device_id.attempts >= MICBAND_DEVICE_ID_MAX_ATTEMPTS) {
      LOG_E("device ID unresolved after %u attempts; bare name remains discoverable",
            (unsigned)g_device_id.attempts);
      return;
    }
    rt_thread_mdelay(MICBAND_DEVICE_ID_RETRY_MS);
  }
}

static void micband_device_id_publish_tick(void);

static void micband_device_id_prepare_early(void) {
  if (!g_device_id_ready && !g_device_id_worker_started && g_device_id_storage_ready &&
      micband_device_id_resolve(&g_device_id, &g_device_id_io, false, 0u))
    g_device_id_ready = true;
  /* display_start can precede ble_start. A second successful lookup must
   * replace an already-visible placeholder through the normal publish path. */
  if (g_display.running) {
    micband_device_id_publish_tick();
    return;
  }
  micband_device_id_format(&g_device_id, g_ble.id_suffix, sizeof(g_ble.id_suffix),
                           g_ble.device_name, sizeof(g_ble.device_name),
                           g_device_id_base_name);
  if (g_device_id_ready) g_device_id_published = true;
}

static sibles_adv_type_name_t *micband_alloc_adv_name(const char *name) {
  if (!name) return NULL;
  const size_t name_len = strlen(name);
  sibles_adv_type_name_t *adv_name =
      (sibles_adv_type_name_t *)rt_malloc(name_len + sizeof(sibles_adv_type_name_t));
  if (!adv_name) return NULL;
  adv_name->name_len = name_len;
  memcpy(adv_name->name, name, name_len);
  return adv_name;
}

static void micband_device_id_publish_tick(void) {
  if (g_device_id_ready && !g_device_id_published) {
    /* auth_bound may load token storage; never acquire storage under display. */
    const bool auth_bound = micband_sf32_auth_bound();
    const bool locked = g_display.mutex != RT_NULL;
    if (locked && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) return;
    micband_device_id_format(&g_device_id, g_ble.id_suffix, sizeof(g_ble.id_suffix),
                             g_ble.device_name, sizeof(g_ble.device_name),
                             g_device_id_base_name);
    g_device_id_published = true;
    g_device_id_name_pending = true;
#ifdef MICBAND_HW_V2
    (void)auth_bound;
    const bool show_id = g_display.running && g_display.pairable_id_requested &&
        !g_display.pairing_message[0];
#else
    const bool show_id = g_display.running && !g_display.bound_connection_active &&
        !g_display.pairing_message[0] && !auth_bound;
#endif
    if (show_id) {
#ifdef MICBAND_HW_V2
      micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_ID);
#else
      micband_display_request_locked(MICBAND_DISPLAY_REASON_PAIRING, true);
#endif
    }
    if (locked) rt_mutex_release(g_display.mutex);
    if (show_id && g_display.render_sem) rt_sem_release(g_display.render_sem);
    LOG_I("device ID published %s; existing MAC/auth untouched", g_ble.id_suffix);
  }
  if (!g_device_id_name_pending || !g_ble.power_on ||
      !g_ble.advertising_initialized ||
      g_ble.advertising_state == MICBAND_ADV_STARTING ||
      g_ble.advertising_state == MICBAND_ADV_STOPPING ||
      g_ble.advertising_state == MICBAND_ADV_AUTO_RESTART_WAIT ||
      g_device_id_name_attempts >= MICBAND_DEVICE_ID_MAX_ATTEMPTS) return;
  const uint32_t now = micband_sf32_millis();
  if (g_device_id_name_attempts != 0u &&
      (uint32_t)(now - g_device_id_name_last_ms) < MICBAND_DEVICE_ID_RETRY_MS) return;
  ++g_device_id_name_attempts;
  g_device_id_name_last_ms = now;
  sibles_adv_data_t response = {0};
  response.completed_name = micband_alloc_adv_name(g_ble.device_name);
  if (!response.completed_name) return;
  /* Update only scan response, preserving service UUID/flags and advertising
   * state. Never stop/restart BLE merely to fix this visual selector. */
  const uint8_t result = sibles_advertising_update_adv_and_scan_rsp_data(
      g_micband_advertising_context, NULL, &response);
  rt_free(response.completed_name);
  if (result == SIBLES_ADV_NO_ERR) {
    g_device_id_name_pending = false;
    ble_gap_dev_name_t *name = (ble_gap_dev_name_t *)rt_malloc(
        sizeof(ble_gap_dev_name_t) + strlen(g_ble.device_name));
    if (name) {
      name->len = strlen(g_ble.device_name);
      memcpy(name->name, g_ble.device_name, name->len);
      ble_gap_set_dev_name(name);
      rt_free(name);
    }
  } else {
    LOG_W("device ID scan response pending result=%u attempt=%u", result,
          (unsigned)g_device_id_name_attempts);
  }
}

static sibles_adv_type_srv_uuid_t *micband_alloc_service_uuid(void) {
  sibles_adv_type_srv_uuid_t *uuid =
      (sibles_adv_type_srv_uuid_t *)rt_malloc(sizeof(sibles_adv_type_srv_uuid_t) +
                                              sizeof(sibles_adv_uuid_t));
  if (!uuid) return NULL;
  uuid->count = 1;
  uuid->uuid_list[0].uuid_len = ATT_UUID_128_LEN;
  memcpy(uuid->uuid_list[0].uuid.uuid_128, g_service_uuid, ATT_UUID_128_LEN);
  return uuid;
}

/* ============ 分层广播 ============
 * 断连后 30s 保持 30ms 广播间隔(重连/配对体验不变),之后降为 300ms,
 * 降低未连接态射频占空;发射功率保持不变。
 * 主循环检查换档, 发起 stop 的间隔至少 5s. 等待状态变为 IDLE 后
 * 按最新目标重新配置并启动. 配对恢复期间由 repair 流程接管启停.
 * 已连接时预配快档, 供下次断连后自动恢复广播. */
#define MICBAND_ADV_INTERVAL_FAST 0x30u  /* 48×0.625ms = 30ms */
#define MICBAND_ADV_INTERVAL_SLOW 0x1E0u /* 480×0.625ms = 300ms */
#define MICBAND_ADV_SLOW_AFTER_MS (30u * 1000u)
static sibles_adv_config_t g_adv_config_base;
static bool g_adv_params_fast = true;    /* context 当前所装参数档 */
static bool g_adv_stop_pending = false;  /* stop 已发,等 STOPPED 后切慢 */
static uint32_t g_adv_disc_since_ms;     /* 断连起点(0=连接中) */
static uint32_t g_adv_op_last_ms;        /* 射频操作限频 */

static bool micband_advertising_start(const char *device_name);

static bool micband_advertising_stop(void) {
  if (!g_ble.advertising_initialized ||
      g_ble.advertising_state != MICBAND_ADV_ACTIVE) {
    return false;
  }
  micband_advertising_state_set(MICBAND_ADV_STOPPING);
  const uint8_t ret = sibles_advertising_stop(g_micband_advertising_context);
  micband_diag_advertising(4, ret);
  if (ret == SIBLES_ADV_NO_ERR) return true;
  /* 返回值失败并不能证明控制器没有接收 stop。若此处回滚 ACTIVE，而稍后又
   * 收到 STOPPED，回调会被当 stale 丢弃，最终形成“本地认为在播、空口已停”的
   * 隐身态。保留 STOPPING，让真实回调或有界超时统一收口，再由唯一 owner 重播。 */
  LOG_W("Micband advertising stop returned ret=%u; await STOPPED or timeout",
        (unsigned)ret);
  return true;
}

static bool micband_adv_reconfig_interval(bool fast) {
  sibles_adv_config_t cfg = g_adv_config_base;
  cfg.mode_config.conn_config.interval =
      fast ? MICBAND_ADV_INTERVAL_FAST : MICBAND_ADV_INTERVAL_SLOW;
  const uint8_t ret =
      sibles_advertising_reconfig(g_micband_advertising_context, &cfg);
  if (ret == SIBLES_ADV_NO_ERR) {
    g_adv_params_fast = fast;
    return true;
  }
  LOG_W("adv tier: reconfig(%s) ret=%d", fast ? "fast" : "slow", ret);
  return false;
}

void micband_sf32_ble_adv_tier_tick(bool keep_fast) {
  if (!g_ble.advertising_initialized) return;
  const uint32_t now = micband_sf32_millis();
  if (g_ble.connected) {
    g_adv_disc_since_ms = 0;
    g_adv_stop_pending = false;
    /* 连接期把下一次广播预配回快档(纯内存操作,零射频) */
    if (!g_adv_params_fast) micband_adv_reconfig_interval(true);
    return;
  }
  /* repair owns the in-flight stop -> STOPPED -> start transaction. The tier
   * controller must not consume the same stop or issue a second async start. */
  if (g_pair_repair_adv_restart_pending) return;
  if (g_adv_disc_since_ms == 0) g_adv_disc_since_ms = now ? now : 1u;
  if (keep_fast) g_adv_disc_since_ms = now;
  const bool want_fast = keep_fast ||
      now - g_adv_disc_since_ms < MICBAND_ADV_SLOW_AFTER_MS;
  if (g_adv_stop_pending) {
    if (g_ble.advertising_state == MICBAND_ADV_IDLE) {
      g_adv_stop_pending = false;
      // A pairing click can arrive while STOP is outstanding. Complete the
      // restart even if the desired interval changed during the transition.
      if (want_fast != g_adv_params_fast) micband_adv_reconfig_interval(want_fast);
      const bool started = micband_advertising_start(g_ble.device_name);
      LOG_I("adv tier -> %s (start requested=%d)",
            g_adv_params_fast ? "fast 30ms" : "slow 300ms", started ? 1 : 0);
    }
    return;
  }
  if (want_fast != g_adv_params_fast &&
      g_ble.advertising_state == MICBAND_ADV_ACTIVE &&
      now - g_adv_op_last_ms >= 5000u) {
    g_adv_op_last_ms = now;
    if (micband_advertising_stop()) {
      g_adv_stop_pending = true;
    } else {
      LOG_W("adv tier: stop not started, keeping interval");
    }
  }
}

static bool micband_advertising_start(const char *device_name) {
  const char *name = device_name && device_name[0] ? device_name : "Micband";
  if (!g_ble.power_on || g_ble.connected ||
      g_ble.advertising_state == MICBAND_ADV_STARTING ||
      g_ble.advertising_state == MICBAND_ADV_ACTIVE ||
      g_ble.advertising_state == MICBAND_ADV_STOPPING ||
      g_ble.advertising_state == MICBAND_ADV_AUTO_RESTART_WAIT) {
    return false;
  }
  /* start 是异步的。记下本次请求时刻，避免同一轮 poll 在真实 ADV_STARTED
   * 回调抵达前又被看门狗重复 start，制造 STARTING/NOT_ALLOWED 竞态。 */
  const uint32_t now_ms = rt_tick_get_millisecond();
  g_ble.adv_watchdog_last_ms = now_ms == 0 ? 1 : now_ms;
  micband_advertising_state_set(MICBAND_ADV_STARTING);
  if (g_ble.advertising_initialized) {
    // 返回值必须检查——失败静默曾让设备永久隐身;失败留给广播
    // 看门狗(poll_control)按节流重试,不在此处递归
    const uint8_t restart_ret = sibles_advertising_start(g_micband_advertising_context);
    micband_diag_advertising(3, restart_ret);
    if (restart_ret != SIBLES_ADV_NO_ERR) {
      g_ble.advertising_active = false;
      micband_advertising_state_set(MICBAND_ADV_IDLE);
      LOG_E("Micband advertising restart failed %d (watchdog will retry)", restart_ret);
      return false;
    }
    return true;
  }
  ble_gap_dev_name_t *dev_name =
      (ble_gap_dev_name_t *)malloc(sizeof(ble_gap_dev_name_t) + strlen(name));
  if (dev_name) {
    dev_name->len = strlen(name);
    memcpy(dev_name->name, name, dev_name->len);
    ble_gap_set_dev_name(dev_name);
    free(dev_name);
  }

  sibles_advertising_para_t para;
  memset(&para, 0, sizeof(para));
  para.own_addr_type = GAPM_STATIC_ADDR;
  para.config.adv_mode = SIBLES_ADV_CONNECT_MODE;
  para.config.mode_config.conn_config.duration = 0;
  para.config.mode_config.conn_config.interval = 0x30;
  para.config.max_tx_pwr = 0x7F;
  para.config.is_auto_restart = 1;
  para.evt_handler = micband_advertising_event;
  g_adv_config_base = para.config; /* 分层广播的 reconfig 基准 */

  para.adv_data.completed_uuid = micband_alloc_service_uuid();
  para.rsp_data.completed_name = micband_alloc_adv_name(name);

  uint8_t ret = sibles_advertising_init(g_micband_advertising_context, &para);
  if (ret == SIBLES_ADV_NO_ERR) {
    g_ble.advertising_initialized = true;
    g_device_id_name_pending = false;
    const uint8_t start_ret = sibles_advertising_start(g_micband_advertising_context);
    micband_diag_advertising(3, start_ret);
    if (start_ret != SIBLES_ADV_NO_ERR) {
      g_ble.advertising_active = false;
      micband_advertising_state_set(MICBAND_ADV_IDLE);
      LOG_E("Micband advertising first start failed %d (watchdog will retry)", start_ret);
      ret = start_ret;
    }
  } else {
    g_ble.advertising_active = false;
    micband_advertising_state_set(MICBAND_ADV_IDLE);
    LOG_E("Micband advertising init failed %d", ret);
  }

  if (para.adv_data.completed_uuid) rt_free(para.adv_data.completed_uuid);
  if (para.rsp_data.completed_name) rt_free(para.rsp_data.completed_name);
  return ret == SIBLES_ADV_NO_ERR;
}

static MicbandLinkPolicy g_link_policy;

void micband_sf32_ble_set_link_profile(uint32_t generation, bool fast) {
  const uint32_t now = rt_tick_get_millisecond();
  const rt_base_t lock = rt_hw_interrupt_disable();
  if (!g_ble.connected || generation != g_ble.conn_generation) {
    rt_hw_interrupt_enable(lock);
    return;
  }
  const uint8_t idx = g_ble.conn_idx;
  const bool timeout = g_link_policy.in_flight &&
      now - g_link_policy.sent_ms >= MICBAND_LINK_RESPONSE_MS;
  const bool send = micband_link_request_due(&g_link_policy, fast, g_ble.conn_interval,
                                             g_ble.conn_latency, now);
  const unsigned attempt = g_link_policy.attempts;
  rt_hw_interrupt_enable(lock);
  if (timeout) LOG_W("BLE link update timeout gen=%lu", (unsigned long)generation);
  if (!send) return;

  /* INIT 宏是花括号初始化器,只能用于定义处,不能进三目——分支各自定义 */
  uint8_t ret;
  if (fast) {
    ble_gap_update_conn_param_t conn_para =
        BLE_GAP_UPDATE_CONN_PARAM_INIT(idx,
                                       MICBAND_BLE_FAST_INTERVAL_UNITS,
                                       MICBAND_BLE_FAST_INTERVAL_UNITS,
                                       0,
                                       MICBAND_BLE_SUPERVISION_TIMEOUT_UNITS);
    ret = ble_gap_update_conn_param(&conn_para);
  } else {
    ble_gap_update_conn_param_t conn_para =
        BLE_GAP_UPDATE_CONN_PARAM_INIT(idx,
                                       MICBAND_BLE_SLOW_INTERVAL_MIN_UNITS,
                                       MICBAND_BLE_SLOW_INTERVAL_MAX_UNITS,
                                       MICBAND_BLE_SLOW_LATENCY,
                                       MICBAND_BLE_SUPERVISION_TIMEOUT_UNITS);
    ret = ble_gap_update_conn_param(&conn_para);
  }
  if (ret != 0) {
    const rt_base_t level = rt_hw_interrupt_disable();
    if (generation == g_ble.conn_generation && now == g_link_policy.sent_ms)
      g_link_policy.in_flight = false;
    rt_hw_interrupt_enable(level);
  }
  LOG_I("BLE link request gen=%lu %s try=%u/%u ret=%u", (unsigned long)generation,
        fast ? "fast" : "slow", attempt, MICBAND_LINK_MAX_ATTEMPTS, ret);
}

static void micband_ble_request_fast_link(void) {
  if (!g_ble.connected) return;
  micband_sf32_ble_set_link_profile(g_ble.conn_generation, true);

  ble_gap_update_data_len_t data_len;
  memset(&data_len, 0, sizeof(data_len));
  data_len.conn_idx = g_ble.conn_idx;
  data_len.tx_octets = 251;
  data_len.tx_time = 2120;
  const uint8_t data_len_ret = ble_gap_update_data_len(&data_len);

  ble_gap_update_phy_t phy;
  memset(&phy, 0, sizeof(phy));
  phy.conn_idx = g_ble.conn_idx;
  phy.rx_phy = GAP_PHY_LE_2MBPS;
  phy.tx_phy = GAP_PHY_LE_2MBPS;
  phy.phy_opt = 0;
  const uint8_t phy_ret = ble_gap_update_phy(&phy);

  LOG_I("BLE data_len=%u phy=%u",
        data_len_ret,
        phy_ret);
}

int micband_ble_event_handler(uint16_t event_id, uint8_t *data, uint16_t len, uint32_t context) {
  (void)len;
  (void)context;
  switch (event_id) {
    case BLE_POWER_ON_IND:
      if (g_ble.mailbox) rt_mb_send(g_ble.mailbox, BLE_POWER_ON_IND);
      break;
    case BLE_GAP_CONNECTED_IND: {
      ble_gap_connect_ind_t *ind = (ble_gap_connect_ind_t *)data;
      /* 可连接广播在连接建立时已经停止。显式清掉 host 侧缓存，避免后续
       * Re-pair 把旧 true 当作“广播恢复成功”。 */
      g_ble.advertising_active = false;
      micband_advertising_state_set(MICBAND_ADV_IDLE);
      g_ble.conn_idx = ind->conn_idx;
      memcpy(g_ble.peer_address, ind->peer_addr.addr, sizeof(g_ble.peer_address));
      g_ble.peer_address_type = ind->peer_addr_type;
      g_ble.conn_interval = ind->con_interval;
      g_ble.conn_latency = ind->con_latency;
      g_ble.mtu = 23;
      g_ble.notify_success_count = 0;
      g_ble.notify_queue_full_count = 0;
      g_ble.notify_last_log_ms = rt_tick_get_millisecond();
      g_ble.next_notify_ms = 0;
      g_ble.connected_since_ms = rt_tick_get_millisecond();
      g_ble.notify_try_last_ms = 0;
      g_ble.rx_last_ms = 0;            /* 活性证据按连接计 */
      /* 从连接建立就开始等 CCCD,不能等"恰好有一帧要发"才起表。
       * 否则健康空闲期没有上行数据时可永久停在 BT LINK。 */
      g_ble.cccd_wait_since_ms =
          g_ble.connected_since_ms == 0 ? 1 : g_ble.connected_since_ms;
      g_ble.cccd_disconnect_requested_ms = 0;
      g_ble.zombie_kick_last_ms = 0;
      g_ble.zombie_kick_count = 0;  // 新连接从零计
      const rt_base_t lock = rt_hw_interrupt_disable();
      memset(&g_link_policy, 0, sizeof(g_link_policy));
      g_ble.conn_generation += 1;
      if (!g_ble.conn_generation) ++g_ble.conn_generation;
      g_ble.connected = true;
      rt_hw_interrupt_enable(lock);
      micband_pair_repair_complete_if_ready();
      LOG_I("BLE connected gen=%lu idx=%u iv=%u latency=%u timeout=%u",
            (unsigned long)g_ble.conn_generation, ind->conn_idx, ind->con_interval,
            ind->con_latency, ind->sup_to);
      micband_ble_request_fast_link();
      break;
    }
    case BLE_GAP_UPDATE_CONN_PARAM_CNF: {
      ble_gap_update_conn_param_cnf_t *cnf = (ble_gap_update_conn_param_cnf_t *)data;
      const rt_base_t lock = rt_hw_interrupt_disable();
      if (g_ble.connected && cnf->conn_idx == g_ble.conn_idx && cnf->status != 0)
        g_link_policy.in_flight = false;
      rt_hw_interrupt_enable(lock);
      LOG_I("BLE conn param cnf idx=%u status=%u", cnf->conn_idx, cnf->status);
      break;
    }
    case BLE_GAP_UPDATE_CONN_PARAM_IND: {
      ble_gap_update_conn_param_ind_t *ind = (ble_gap_update_conn_param_ind_t *)data;
      const rt_base_t lock = rt_hw_interrupt_disable();
      if (!g_ble.connected || ind->conn_idx != g_ble.conn_idx) {
        rt_hw_interrupt_enable(lock);
        break;
      }
      g_ble.conn_interval = ind->con_interval;
      g_ble.conn_latency = ind->con_latency;
      micband_link_applied(&g_link_policy, ind->con_interval, ind->con_latency);
      rt_hw_interrupt_enable(lock);
      LOG_I("BLE applied gen=%lu iv=%u latency=%u timeout=%u",
            (unsigned long)g_ble.conn_generation, ind->con_interval, ind->con_latency, ind->sup_to);
      break;
    }
    case SIBLES_MTU_EXCHANGE_IND: {
      sibles_mtu_exchange_ind_t *ind = (sibles_mtu_exchange_ind_t *)data;
      g_ble.mtu = ind->mtu;
      LOG_I("BLE MTU exchanged mtu=%u payload=%lu",
            g_ble.mtu,
            (unsigned long)micband_sf32_ble_payload_max());
      break;
    }
    case BLE_GAP_UPDATE_DATA_LENGTH_CNF: {
      ble_gap_update_data_length_cnf_t *cnf = (ble_gap_update_data_length_cnf_t *)data;
      LOG_I("BLE data length cnf idx=%u status=%u", cnf->conn_idx, cnf->status);
      break;
    }
    case BLE_GAP_UPDATE_DATA_LENGTH_IND: {
      ble_gap_update_data_length_ind_t *ind = (ble_gap_update_data_length_ind_t *)data;
      LOG_I("BLE data length tx=%u/%u rx=%u/%u",
            ind->max_tx_octets,
            ind->max_tx_time,
            ind->max_rx_octets,
            ind->max_rx_time);
      break;
    }
    case BLE_GAP_REMOTE_PHY_IND: {
      ble_gap_remote_phy_ind_t *ind = (ble_gap_remote_phy_ind_t *)data;
      LOG_I("BLE remote phy tx=%u rx=%u", ind->tx_phy, ind->rx_phy);
      break;
    }
    case CONNECTION_MANAGER_FLASH_WRITE: {
      /* ble_connection_manager.c publishes exactly one uint8_t NVDS status for
       * the pending CM flash write. Repair blocks new pairing/auth operations,
       * so this completion belongs to the in-flight bond deletion. */
      if (g_pair_repair_bond_clear_state == MICBAND_PAIR_BOND_CLEAR_PENDING) {
        const uint8_t status = (data && len >= sizeof(uint8_t))
                                   ? data[0]
                                   : (uint8_t)NVDS_FAIL;
        g_pair_repair_bond_clear_state =
            status == NVDS_OK ? MICBAND_PAIR_BOND_CLEAR_CONFIRMED
                              : MICBAND_PAIR_BOND_CLEAR_FAILED;
        micband_pair_repair_complete_if_ready();
        LOG_I("Micband bond-clear flash completion status=%u confirmed=%u",
              (unsigned)status,
              g_pair_repair_bond_clear_state ==
                      MICBAND_PAIR_BOND_CLEAR_CONFIRMED
                  ? 1u
                  : 0u);
      }
      break;
    }
    case BLE_GAP_DISCONNECTED_IND:
      g_ble.connected = false;
      g_ble.advertising_active = false;
      /* advertising context 配置了 is_auto_restart=1，SDK 会处理本次断连后的
       * 首次恢复。给它 5s 窗口，业务看门狗只在未成功时兜底，不能同 tick 抢 start。 */
      {
        const uint32_t now_ms = rt_tick_get_millisecond();
        g_ble.adv_watchdog_last_ms = now_ms == 0 ? 1 : now_ms;
        micband_advertising_state_set(MICBAND_ADV_AUTO_RESTART_WAIT);
      }
      g_pair_repair_disconnect_pending = false;
      g_pair_repair_disconnect_requested_ms = 0;
      g_ble.notify_enabled = false;
      g_ble.conn_idx = 0xff;
      g_ble.next_notify_ms = 0;
      g_ble.cccd_wait_since_ms = 0;
      g_ble.cccd_disconnect_requested_ms = 0;
      if (g_ble.mailbox) rt_mb_send(g_ble.mailbox, BLE_GAP_DISCONNECTED_IND);
      break;
    default:
      break;
  }
  return 0;
}
BLE_EVENT_REGISTER(micband_ble_event_handler, NULL);

#ifndef NVDS_AUTO_UPDATE_MAC_ADDRESS_ENABLE
ble_common_update_type_t ble_request_public_address(bd_addr_t *addr) {
  int ret = bt_mac_addr_generate_via_uid_v2(addr);
  return ret == 0 ? BLE_UPDATE_ONCE : BLE_UPDATE_NO_UPDATE;
}
#endif

static rt_err_t micband_audio_rx_indicate(rt_device_t dev, rt_size_t size) {
  (void)dev;
  (void)size;
  if (g_audio.ready) {
    rt_sem_release(g_audio.ready);
  }
  return RT_EOK;
}

#ifdef PKG_USING_WEBRTC
// ANS 实例仅由采集线程触碰(创建/销毁在 start/cleanup,均无并发窗口)
static NsxHandle *g_ns_inst;
/* 功耗优化 NS 帧总数(采集线程独写,tick 侧只读;溢出回绕由差值消化) */
static volatile uint32_t g_ns_frames_total;

uint32_t micband_sf32_audio_ns_frames(void) { return g_ns_frames_total; }

/* 静音帧跳过 NS:帧内峰值低于约 -40dBFS(16bit 峰值 <300)时不进入 WebRtcNsx,
 * 这类帧无论是否降噪都过不了 VAD,跳过可降低安静环境的 CPU 占用。
 * 门槛远低于人声(耳语也在 -35dBFS 以上),对判决无影响;保留
 * kill-switch(mbctl {"type":"ns_gate","enabled":0})。 */
#define MICBAND_NS_SKIP_PEAK_THRESHOLD 300
static volatile bool g_ns_energy_gate = true;

void micband_sf32_audio_set_ns_gate(bool enabled) {
  g_ns_energy_gate = enabled;
  rt_kprintf("[micband] ns energy gate %s\n", enabled ? "enabled" : "disabled");
}
bool micband_sf32_audio_ns_gate(void) { return g_ns_energy_gate; }

static bool micband_frame_is_silent(const int16_t *samples, size_t count) {
  int16_t peak = 0;
  for (size_t i = 0; i < count; ++i) {
    int16_t v = samples[i];
    if (v < 0) v = (int16_t)-v;
    if (v > peak) peak = v;
    if (peak >= MICBAND_NS_SKIP_PEAK_THRESHOLD) return false; /* 提前退出 */
  }
  return peak < MICBAND_NS_SKIP_PEAK_THRESHOLD;
}
// 机内 ANS 默认关(0)。谱减类处理会损伤远场语音,录音保留原始信号供
// ASR 与 App 端神经降噪使用。WebRTC 库仍在镜像中,ENABLE 置 1 即启用
// (档位 POLICY)。
#define MICBAND_ANS_ENABLE 0
#define MICBAND_ANS_POLICY 1

static void micband_audio_ans_setup(void) {
  if (!MICBAND_ANS_ENABLE) {
    LOG_I("ANS disabled: raw recording");
    return;
  }
  g_ns_inst = WebRtcNsx_Create();
  if (!g_ns_inst) {
    LOG_W("ANS create failed, recording raw");
    return;
  }
  if (WebRtcNsx_Init(g_ns_inst, MICBAND_SF32_SAMPLE_RATE) != 0 ||
      WebRtcNsx_set_policy(g_ns_inst, MICBAND_ANS_POLICY) != 0) {
    LOG_W("ANS init failed, recording raw");
    WebRtcNsx_Free(g_ns_inst);
    g_ns_inst = NULL;
    return;
  }
  LOG_I("ANS enabled: webrtc nsx policy=%d", MICBAND_ANS_POLICY);
}

static void micband_audio_ans_teardown(void) {
  if (g_ns_inst) {
    WebRtcNsx_Free(g_ns_inst);
    g_ns_inst = NULL;
  }
}
#endif

static void micband_audio_thread(void *parameter) {
  (void)parameter;
  while (g_audio.running) {
    if (rt_sem_take(g_audio.ready, rt_tick_from_millisecond(200)) != RT_EOK) {
      continue;
    }
    if (!g_audio.running) {
      break;
    }

    if (!micband_sf32_capture_allowed()) break;
    rt_size_t bytes = rt_device_read(g_audio.prc_device, 0, g_audio.read_buf, sizeof(g_audio.read_buf));
    if (!g_audio.running || !micband_sf32_capture_allowed()) break;
    if (bytes > 0 && g_audio.discard_frames) {
      g_audio.discard_frames -= 1; /* 嗅探 resume 瞬态帧,丢弃 */
      continue;
    }
    if (bytes > 0 && g_audio.on_pcm) {
#ifdef PKG_USING_WEBRTC
      // NSX 一帧恰是 10ms/160 采样;非整帧(不应出现)原样放行。
      // 纯静音帧(峰值 <-40dBFS)跳过 NSX——降噪结果只会被 VAD 扔掉,
      // 安静环境省 ~12% 稳态功耗;账单的 ns 帧数即实际处理数,节省直接可见。
      if (g_ns_inst && bytes == sizeof(g_audio.read_buf) &&
          !(g_ns_energy_gate &&
            micband_frame_is_silent(g_audio.read_buf, MICBAND_AUDIO_READ_SAMPLES))) {
        int16_t denoised[MICBAND_AUDIO_READ_SAMPLES];
        const int16_t *ns_in = g_audio.read_buf;
        int16_t *ns_out = denoised;
        WebRtcNsx_Process(g_ns_inst, &ns_in, 1, &ns_out);
        memcpy(g_audio.read_buf, denoised, sizeof(denoised));
        g_ns_frames_total++; /* 功耗优化 NS 帧计数(电力账单占空) */
      }
#endif
      g_audio.on_pcm(g_audio.read_buf, bytes / sizeof(g_audio.read_buf[0]), g_audio.user);
    }
  }

  g_audio.thread_alive = false;
}

/* Publish ownership before scheduling: even a thread that has not run yet
 * must acknowledge shutdown before close or a subsequent open. */
static bool micband_audio_launch(void) {
  g_audio.thread_alive = true;
  if (rt_thread_startup(g_audio.thread) == RT_EOK) return true;
  g_audio.thread_alive = false;
  g_audio.running = false;
  rt_thread_delete(g_audio.thread);
  return false;
}

static void micband_audio_wait_thread_exit(void) {
  if (g_audio.ready) {
    rt_sem_release(g_audio.ready);
  }
  for (int i = 0; i < 50 && g_audio.thread_alive; ++i) {
    rt_thread_mdelay(10);
  }
}

static bool micband_audio_stop_streams(void) {
  bool ok = true;
  // Pass the original channel masks. Device close alone cannot stop the codec.
  if (g_audio.codec_device && g_audio.codec_stream &&
      rt_device_control(g_audio.codec_device, AUDIO_CTL_STOP, &g_audio.codec_stream) != RT_EOK)
    ok = false;
  if (g_audio.prc_device && g_audio.prc_stream &&
      rt_device_control(g_audio.prc_device, AUDIO_CTL_STOP, &g_audio.prc_stream) != RT_EOK)
    ok = false;
  return ok;
}

static bool micband_audio_cleanup(void) {
  bool stopped = micband_audio_stop_streams();
  if (!stopped) {
    LOG_E("audio STOP failed, retrying");
    stopped = micband_audio_stop_streams();
  }
  micband_audio_wait_thread_exit();
  /* A delayed reader still owns the semaphore, pipe and noise suppressor.
   * Hardware is stopped above. Defer their release instead of reusing them. */
  if (g_audio.thread_alive || !stopped) return false;
#ifdef PKG_USING_WEBRTC
  micband_audio_ans_teardown();
#endif
  if (g_audio.prc_device) {
    rt_device_set_rx_indicate(g_audio.prc_device, RT_NULL);
    if (rt_device_close(g_audio.prc_device) == RT_EOK) g_audio.prc_device = RT_NULL;
  }
  if (g_audio.codec_device) {
    if (rt_device_close(g_audio.codec_device) == RT_EOK) g_audio.codec_device = RT_NULL;
  }
  if (g_audio.prc_device || g_audio.codec_device) return false;
  if (g_audio.ready) {
    rt_sem_delete(g_audio.ready);
  }
  g_audio.prc_device = RT_NULL;
  g_audio.codec_device = RT_NULL;
  g_audio.thread = RT_NULL;
  g_audio.ready = RT_NULL;
  g_audio.prc_stream = 0;
  g_audio.codec_stream = 0;
  g_audio.on_pcm = RT_NULL;
  g_audio.user = RT_NULL;
  g_audio.discard_frames = 0;
  memset(g_audio.read_buf, 0, sizeof(g_audio.read_buf));
  return true;
}

bool micband_sf32_platform_init(void) {
  micband_diag_event(MICBAND_DIAG_BOOT, (uint32_t)SystemPowerOnModeGet(),
                    hwp_pmuc->WSR, hwp_pmuc->WER);
  memset(&g_ble, 0, sizeof(g_ble));
  memset(&g_audio, 0, sizeof(g_audio));
  memset(&g_display, 0, sizeof(g_display));
  g_ble.conn_idx = 0xff;
#ifdef MICBAND_HW_V2
  /* PA34 与 UART 下载复用，当前高电平可能只是串口空闲，不能据此播放开机音。
   * 静音优先：只认 PMU 锁存的 PIN 唤醒且同时排除 RTC；标志已被引导链消费
   * 或原因不明时宁可不响，也不能让自动恢复/充电轮询莫名其妙“滴”一声。
   * 注意：PA34 的 pinmux/mode/IRQ 只由 micband_sf32_power_key.c 初始化。
   * 此处只能只读快照；再次 rt_pin_mode(INPUT) 会让 SDK HAL_GPIO_Init 顺带
   * DISABLE_ISR，导致启动后所有单击/双击/长按中断永久失效。 */
  g_boot_power_mode_snapshot = (int)SystemPowerOnModeGet();
  g_boot_wsr_snapshot = hwp_pmuc->WSR;
  g_boot_wer_snapshot = hwp_pmuc->WER;
  g_boot_rtc_isr_snapshot = hwp_rtc->ISR;
  g_boot_power_key_level_snapshot = rt_pin_read(34);
  const bool pin_wake =
      (g_boot_wsr_snapshot & (PMUC_WSR_PIN0 | PMUC_WSR_PIN1)) != 0;
  const bool rtc_wake = (g_boot_wsr_snapshot & PMUC_WSR_RTC) != 0 ||
                        (g_boot_rtc_isr_snapshot & RTC_ISR_WUTF) != 0;
  g_boot_user_initiated = pin_wake && !rtc_wake;
  const char *boot_class = g_boot_user_initiated
      ? "user-power-key"
      : (rtc_wake ? "rtc-auto" : "unknown-auto-or-reset");
  rt_kprintf("[micband][boot] ms=%lu class=%s sound=%s mode=%d "
             "wsr=0x%08lx wer=0x%08lx rtc_isr=0x%08lx key=%d\n",
             (unsigned long)rt_tick_get_millisecond(), boot_class,
             g_boot_user_initiated ? "allow" : "mute",
             g_boot_power_mode_snapshot,
             (unsigned long)g_boot_wsr_snapshot,
             (unsigned long)g_boot_wer_snapshot,
             (unsigned long)g_boot_rtc_isr_snapshot,
             g_boot_power_key_level_snapshot);
#endif
  if (!g_audio_lock) g_audio_lock = rt_mutex_create("mbaudio", RT_IPC_FLAG_PRIO);
  if (!g_storage_mutex) {
    g_storage_mutex = rt_mutex_create("mbfs", RT_IPC_FLAG_PRIO);
  }
  /* 充电器必须在低压开机门槛之前就绪(门槛期间只靠它把电池拉起来);
   * 初始化失败不阻断启动,只是退回硬件默认充电档 */
  micband_sf32_charger_init();
  return g_storage_mutex != RT_NULL;
}

#ifdef MICBAND_HW_V2
bool micband_sf32_boot_sound_allowed(void) { return g_boot_user_initiated; }
#endif

static bool micband_sf32_rtc_get_epoch_ms(uint64_t *epoch_ms) {
  if (!epoch_ms) return false;
  rt_device_t rtc = rt_device_find("rtc");
  if (!rtc) return false;

  rt_uint32_t seconds = 0;
  if (rt_device_control(rtc, RT_DEVICE_CTRL_RTC_GET_TIME, &seconds) != RT_EOK) {
    return false;
  }

  const uint64_t ms = (uint64_t)seconds * 1000ULL;
  if (ms < MICBAND_MIN_VALID_EPOCH_MS || ms > MICBAND_MAX_VALID_EPOCH_MS) {
    return false;
  }
  *epoch_ms = ms;
  return true;
}

static bool micband_sf32_rtc_set_epoch_ms(uint64_t epoch_ms) {
  if (epoch_ms < MICBAND_MIN_VALID_EPOCH_MS ||
      epoch_ms > MICBAND_MAX_VALID_EPOCH_MS) {
    return false;
  }
  rt_device_t rtc = rt_device_find("rtc");
  if (!rtc) return false;

  rt_uint32_t seconds = (rt_uint32_t)(epoch_ms / 1000ULL);
  return rt_device_control(rtc, RT_DEVICE_CTRL_RTC_SET_TIME, &seconds) == RT_EOK;
}

uint64_t micband_sf32_clock_sample_ms(uint32_t *sample_tick_ms) {
  rt_base_t lock = rt_hw_interrupt_disable();
  uint32_t tick_ms = rt_tick_get_millisecond();
  bool restored = false;
  if (!g_epoch_base_ms) {
    rt_hw_interrupt_enable(lock);
    uint64_t rtc_epoch_ms = 0;
    const bool valid = micband_sf32_rtc_get_epoch_ms(&rtc_epoch_ms);
    lock = rt_hw_interrupt_disable();
    if (!g_epoch_base_ms && valid) {
      g_epoch_base_ms = rtc_epoch_ms;
      g_epoch_base_tick_ms = tick_ms;
      restored = true;
    }
    tick_ms = rt_tick_get_millisecond();
  }
  const uint64_t base = g_epoch_base_ms;
  const uint32_t elapsed = tick_ms - g_epoch_base_tick_ms;
  rt_hw_interrupt_enable(lock);
  if (restored) {
    LOG_I("restored clock from RTC epoch_s=%lu ms=%lu",
          (unsigned long)(base / 1000ULL),
          (unsigned long)(base % 1000ULL));
  }
  if (sample_tick_ms) *sample_tick_ms = tick_ms;
  return base ? base + elapsed : 0;
}

uint64_t micband_sf32_clock_epoch_ms(void) {
  return micband_sf32_clock_sample_ms(NULL);
}

bool micband_sf32_clock_set_epoch_ms(uint64_t epoch_ms) {
  const rt_base_t lock = rt_hw_interrupt_disable();
  g_epoch_base_ms = epoch_ms;
  g_epoch_base_tick_ms = rt_tick_get_millisecond();
  rt_hw_interrupt_enable(lock);
  if (!micband_sf32_rtc_set_epoch_ms(epoch_ms)) {
    LOG_W("failed to persist clock to RTC epoch_s=%lu ms=%lu",
          (unsigned long)(epoch_ms / 1000ULL),
          (unsigned long)(epoch_ms % 1000ULL));
  }
  return true;
}

uint32_t micband_sf32_millis(void) {
  return rt_tick_get_millisecond();
}

bool micband_sf32_storage_mount(const char *root) {
  static bool mounted;
  static uint32_t recovery_attempts;
  if (!mounted) {
    rt_device_t sd = RT_NULL;
    for (int i = 0; i < 50; ++i) {
      sd = rt_device_find(MICBAND_SD_DEVICE_NAME);
      if (sd) break;
      rt_thread_mdelay(100);
    }
    if (!sd) {
#ifdef RT_USING_SPI_MSD
      /*
       * SDK 的 INIT_PREV_EXPORT 只初始化一次。若焊接存储在 CMD55/ACMD41
       * 阶段偶发超时，SDK 会注销 "sdcard"，而旧代码之后只轮询 sd0，
       * 永远不会再创建块设备。这里仅在 sd0 不存在、尚未挂载时恢复：
       * 真正断电复位存储，再重跑 SDK 的 SPI_MSD 初始化；不会碰正常挂载
       * 的文件系统，也不会格式化或删除卡内历史数据。
       */
      recovery_attempts += 1;
      LOG_W("storage recovery attempt %lu: power-cycle soldered media",
            (unsigned long)recovery_attempts);
      const int power_ret = BSP_MicbandSdRecoveryPowerCycle();
      if (power_ret == 0) {
        rt_thread_mdelay(MICBAND_SD_RECOVERY_WAIT_MS);
      } else {
        LOG_E("storage recovery power-cycle failed ret=%d", power_ret);
      }
      const int init_ret = rt_spi_msd_init();
      sd = rt_device_find(MICBAND_SD_DEVICE_NAME);
      if (!sd) {
        LOG_E("storage recovery init failed ret=%d; %s still missing",
              init_ret,
              MICBAND_SD_DEVICE_NAME);
        return false;
      }
      LOG_I("storage recovery succeeded attempt=%lu ret=%d",
            (unsigned long)recovery_attempts,
            init_ret);
#else
      LOG_E("TF card block device %s not found", MICBAND_SD_DEVICE_NAME);
      return false;
#endif
    }

    if (dfs_mount("sd0", "/", "elm", 0, 0) != 0) {
      LOG_E("mount TF card %s to %s failed", MICBAND_SD_DEVICE_NAME, MICBAND_SD_MOUNT_POINT);
      return false;
    }
    mounted = true;
    recovery_attempts = 0;
    LOG_I("mounted TF card %s to %s", MICBAND_SD_DEVICE_NAME, MICBAND_SD_MOUNT_POINT);

#ifdef RT_USING_WDT
    // 卡死防线:显式设置看门狗超时 30s 并启动,避免 boot 早期 LCPU 未就绪时
    // 读到无效超时值。喂狗由 idle 钩子负责:系统级卡死导致 idle 饿死后复位。
    {
      rt_device_t wdt_dev = rt_device_find("wdt");
      if (wdt_dev) {
        uint32_t wdt_timeout_s = 30;
        rt_device_open(wdt_dev, RT_DEVICE_FLAG_RDWR);
        rt_device_control(wdt_dev, RT_DEVICE_CTRL_WDT_SET_TIMEOUT, &wdt_timeout_s);
        rt_device_control(wdt_dev, RT_DEVICE_CTRL_WDT_START, RT_NULL);
        const uint32_t iwdt_active = (hwp_iwdt->WDT_SR >> 1) & 1U;
        LOG_I("watchdog armed timeout=%us iwdt_active=%u", (unsigned)wdt_timeout_s, (unsigned)iwdt_active);
      } else {
        LOG_W("watchdog device missing; hang protection unavailable");
      }
    }
#endif
  }

  mkdir_if_needed(root);
  if (!root || access(root, 0) != 0) return false;
  g_device_id_storage_ready = true;
  /* 挂载路径不就地清理:空间不足时由 mbrec 开小时段的 ensure_free(40KB 栈)
   * 负责清理;挂载只报告容量,避免在 main 线程执行目录扫描导致栈溢出。 */
  {
    uint64_t free_now;
    if (!free_bytes_for_path(root, &free_now)) {
      rt_kprintf("[micband] storage free space unknown at mount\n");
    } else if (free_now < 24ull * 1024ull * 1024ull) {
      rt_kprintf("[micband] storage low at mount (%lu MB free), prune deferred "
                 "to worker\n",
                 (unsigned long)(free_now / (1024ull * 1024ull)));
    }
  }
  return true;
}

bool micband_sf32_storage_open_write(const char *path, MicbandSf32File *file) {
  if (!path || !file) return false;
  if (storage_breaker_blocked()) return false;
  if (!storage_lock(1)) return false;
  int fd = open(path, O_RDWR | O_CREAT | O_TRUNC | O_BINARY, 0);
  storage_unlock();
  storage_note_result(fd >= 0); /* 建写句柄失败=真实故障(ENOSPC/IO) */
  if (fd < 0) return false;
  set_file_fd(file, fd);
  return true;
}

bool micband_sf32_storage_open_append(const char *path, MicbandSf32File *file) {
  if (!path || !file) return false;
  if (storage_breaker_blocked()) return false;
  if (!storage_lock(2)) return false;
  int fd = open(path, O_RDWR | O_CREAT | O_APPEND | O_BINARY, 0);
  storage_unlock();
  storage_note_result(fd >= 0);
  if (fd < 0) return false;
  set_file_fd(file, fd);
  return true;
}

bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *file) {
  if (!path || !file) return false;
  if (storage_breaker_blocked()) return false; /* 只挡不计数:ENOENT 是正常业务 */
  if (!storage_lock(3)) return false;
  int fd = open(path, O_RDONLY | O_BINARY, 0);
  storage_unlock();
  if (fd < 0) return false;
  set_file_fd(file, fd);
  return true;
}

bool micband_sf32_storage_write(MicbandSf32File *file, const void *data, size_t len) {
  int fd = fd_from_file(file);
  if (fd < 0 || (!data && len)) return false;
  if (storage_breaker_blocked()) return false;
  const uint8_t *p = (const uint8_t *)data;
  size_t remaining = len;
  if (!storage_lock(4)) return false;
  while (remaining > 0) {
    int written = write(fd, p, remaining);
    if (written <= 0) {
      storage_unlock();
      storage_note_result(false);
      return false;
    }
    p += written;
    remaining -= written;
  }
  storage_unlock();
  storage_note_result(true);
  return true;
}

int32_t micband_sf32_storage_read(MicbandSf32File *file, void *data, size_t len) {
  int fd = fd_from_file(file);
  if (fd < 0 || (!data && len)) return -1;
  if (storage_breaker_blocked()) return -1;
  if (!storage_lock(5)) return -1;
  int32_t n = read(fd, data, len);
  storage_unlock();
  storage_note_result(n >= 0); /* 已开句柄上 read<0=真实 IO 故障 */
  return n;
}

bool micband_sf32_storage_seek(MicbandSf32File *file, uint32_t offset) {
  int fd = fd_from_file(file);
  if (fd < 0) return false;
  if (storage_breaker_blocked()) return false;
  if (!storage_lock(6)) return false;
  bool ok = lseek(fd, offset, SEEK_SET) >= 0;
  storage_unlock();
  storage_note_result(ok);
  return ok;
}

bool micband_sf32_storage_sync(MicbandSf32File *file) {
  int fd = fd_from_file(file);
  if (fd < 0) return false;
  if (storage_breaker_blocked()) return false;
  if (!storage_lock(7)) return false;
  bool ok = fsync(fd) == 0;
  storage_unlock();
  storage_note_result(ok);
  return ok;
}

bool micband_sf32_storage_close(MicbandSf32File *file) {
  int fd = fd_from_file(file);
  if (fd < 0) return false;
  file->impl = 0;
  // The handle is private. Consume its DFS reference even if mbfs is unavailable.
  const bool locked = storage_lock(8);
  const bool ok = close(fd) == 0;
  if (locked) storage_unlock();
  return locked && ok;
}

bool micband_sf32_storage_remove(const char *path) {
  if (!path || !storage_lock(9)) return false;
  bool ok = unlink(path) == 0;
  storage_unlock();
  return ok;
}

bool micband_sf32_storage_rename(const char *from, const char *to) {
  if (!from || !to || !storage_lock(10)) return false;
  bool ok = rename(from, to) == 0;
  storage_unlock();
  return ok;
}

int micband_sf32_storage_path_size(const char *path, uint32_t *size) {
  if (size) *size = 0;
  if (!path || storage_breaker_blocked() || !storage_lock(11)) return -1;
  struct stat info;
  int result = path_status_locked(path, &info);
  if (result == 1 && size) {
    if ((uint64_t)info.st_size > UINT32_MAX) result = -1;
    else *size = (uint32_t)info.st_size;
  }
  storage_unlock();
  return result;
}

int micband_sf32_storage_path_status(const char *path) {
  return micband_sf32_storage_path_size(path, NULL);
}

bool micband_sf32_storage_exists(const char *path) {
  if (!path || !storage_lock(11)) return false;
  bool ok = access(path, 0) == 0;
  storage_unlock();
  return ok;
}

bool micband_sf32_storage_write_text(const char *path, const char *text) {
  MicbandSf32File file;
  if (!micband_sf32_storage_open_write(path, &file)) return false;
  bool ok = micband_sf32_storage_write(&file, text, strlen(text)) &&
            micband_sf32_storage_sync(&file);
  if (!micband_sf32_storage_close(&file)) ok = false;
  return ok;
}

/* Only mbrec owns the audio names. A marker outlives every uncertain write. */
static const char *available_recording_name(const char *path) {
  static const char prefix[] = "/micband/";
  if (!path || strncmp(path, prefix, sizeof(prefix) - 1) || !ends_with(path, ".opus")) return NULL;
  const char *name = path + sizeof(prefix) - 1;
  if (!micband_ack_name_valid(name) || strchr(name, '/') || strchr(name, '\\') ||
      acked_name_status("/micband", name) != 0) return NULL;
  return name;
}

static bool create_record_sidecar(const char *path, const char *text, bool reuse_empty,
                                   bool *attempted) {
  const int flags = reuse_empty ? 0 : (O_CREAT | O_EXCL);
  errno = 0;
  int fd = open(path, O_RDWR | O_BINARY | flags, 0644);
  // An I/O error during exclusive creation may already have left an entry.
  if (attempted) *attempted = fd >= 0 || (!reuse_empty && (errno == EIO || errno == -EIO));
  if (fd < 0) return false;
  int len = (int)strlen(text);
  bool ok = (!len || write(fd, text, len) == len) && fsync(fd) == 0;
  return close(fd) == 0 && ok;
}

// The application verifies the proof and all audio pages. This is a size guard only.
static bool recording_marker_size(off_t bytes) {
  return bytes > 30 && bytes <= 30 + 3071;
}

bool micband_sf32_storage_open_recording(const char *audio_path, uint32_t prefix_bytes,
                                         MicbandSf32File *file) {
  if (!file) return false;
  file->impl = NULL;
  if (prefix_bytes > INT32_MAX ||
      storage_breaker_blocked() || !storage_lock(2)) return false;
  int fd = -1;
  bool attempted = false;
  char path[128], wip[128];
  struct stat st;
  const char *name = available_recording_name(audio_path);
  if (!name) goto out;
  char *hold = publication_slot(name);
  if (prefix_bytes && hold && *hold) goto out;
  if (path_status_locked(audio_path, &st) != (prefix_bytes != 0) ||
      (prefix_bytes && st.st_size != (off_t)prefix_bytes)) goto out;
  format_path(path, sizeof(path), "%s.start", audio_path);
  if (path_status_locked(path, &st) != (prefix_bytes != 0) ||
      (prefix_bytes && st.st_size <= 0)) goto out;
  format_path(path, sizeof(path), "%s.crc", audio_path);
  if (path_status_locked(path, &st) != 0) goto out;
  format_path(wip, sizeof(wip), "%s.wip", audio_path);
  const int marker = path_status_locked(wip, &st);
  if (marker < 0 || (prefix_bytes ? (!marker || !recording_marker_size(st.st_size))
                                  : (marker && st.st_size != 0))) goto out;
  attempted = true;

  if (!prefix_bytes) {
    /* Reuse only an empty reservation with no audio, start, CRC or ACK. */
    if (!create_record_sidecar(wip, "", marker != 0, NULL)) goto out;
    fd = open(audio_path, O_RDWR | O_CREAT | O_EXCL | O_BINARY, 0644);
    // Exclusive creation after an authorized clear is a different recording.
    if (fd >= 0 && hold) *hold = 0;
    if (fd < 0 && !marker && path_status_locked(audio_path, &st) == 0) {
      (void)unlink(wip);  // Only the empty reservation created here.
    }
  } else {
    /* DFS SEEK_END returns the requested offset, even if FatFs stopped short. */
    fd = open(audio_path, O_RDWR | O_BINARY, 0);
    if (fd >= 0 && (lseek(fd, 0, SEEK_END) != (off_t)prefix_bytes ||
                    lseek(fd, 0, SEEK_CUR) != (off_t)prefix_bytes)) {
      close(fd);
      fd = -1;
    }
  }
out:
  storage_unlock();
  if (attempted) storage_note_result(fd >= 0);
  if (fd >= 0) set_file_fd(file, fd);
  return fd >= 0;
}

static bool recording_crc_matches(const char *path, const char *text, int length) {
  char actual[10];
  int fd = open(path, O_RDONLY | O_BINARY, 0);
  if (fd < 0) return false;
  int n = read(fd, actual, sizeof(actual));
  return close(fd) == 0 && n == length && memcmp(actual, text, length) == 0;
}

static MicbandSf32PublishResult commit_recording(const char *audio_path, uint32_t expected_bytes,
                                                uint32_t crc32, bool recover) {
  if (!expected_bytes || expected_bytes > INT32_MAX ||
      storage_breaker_blocked() || !storage_lock(10)) return MICBAND_SF32_PUBLISH_FAILED;
  MicbandSf32PublishResult result = MICBAND_SF32_PUBLISH_FAILED;
  bool attempted = false;
  char path[128], wip[128], text[10];
  struct stat st;
  const char *name = available_recording_name(audio_path);
  if (!name || stat(audio_path, &st) != 0 ||
      st.st_size != (off_t)expected_bytes) goto out;
  char *hold = publication_slot(name);
  if (hold && *hold) goto out;
  format_path(wip, sizeof(wip), "%s.wip", audio_path);
  if (stat(wip, &st) != 0 || !recording_marker_size(st.st_size)) goto out;
  const off_t marker_bytes = st.st_size;
  format_path(path, sizeof(path), "%s.start", audio_path);
  if (stat(path, &st) != 0 || marker_bytes - 30 != st.st_size) goto out;
  format_path(path, sizeof(path), "%s.crc", audio_path);
  // mbfs keeps this slot available through both the write and the unlink.
  if (!hold) {
    if (!recover && path_status_locked(path, &st) == 0) result = MICBAND_SF32_PUBLISH_DEFERRED;
    goto out;
  }
  format_path(text, sizeof(text), "%08lx\n", (unsigned long)crc32);
  bool ready;
  if (recover) {
    if (stat(path, &st) != 0 || (st.st_size != 0 && st.st_size != 9) ||
        !recording_crc_matches(path, text, (int)st.st_size)) goto out;
    ready = st.st_size == 9 ||
            (create_record_sidecar(path, text, true, &attempted) &&
             recording_crc_matches(path, text, 9));
  } else {
    ready = create_record_sidecar(path, text, false, &attempted);
  }
  if (ready) {
    attempted = true;
    if (unlink(wip) == 0) result = MICBAND_SF32_PUBLISHED;
  }
  if (attempted && result != MICBAND_SF32_PUBLISHED) strcpy(hold, name);
out:
  storage_unlock();
  if (attempted) storage_note_result(result == MICBAND_SF32_PUBLISHED);
  return result;
}

MicbandSf32PublishResult micband_sf32_storage_publish_recording(
    const char *audio_path, uint32_t expected_bytes, uint32_t crc32) {
  return commit_recording(audio_path, expected_bytes, crc32, false);
}

bool micband_sf32_storage_finish_recording_publication(const char *audio_path,
                                                       uint32_t expected_bytes,
                                                       uint32_t crc32) {
  return commit_recording(audio_path, expected_bytes, crc32, true) == MICBAND_SF32_PUBLISHED;
}

int micband_sf32_storage_next_recording_wip(const char *root, const char *after_name,
                                            char *name, size_t name_len) {
  if (!name || name_len < 2) return -1;
  name[0] = 0;
  if (!root || storage_breaker_blocked() || !storage_lock(12)) return -1;
  if (!publication_slot(NULL)) {  // No recovery can commit until a slot is free.
    storage_unlock();
    return -1;
  }
  int result = -1;
  DIR *dir = opendir(root);
  if (dir) {
    char candidate[64];
    for (;;) {
      errno = 0;
      struct dirent *entry = readdir(dir);
      if (!entry) {
        if (!errno) result = name[0] ? 1 : 0;
        break;
      }
      if (entry->d_type == DT_DIR) continue;
      const char *end = memchr(entry->d_name, 0, sizeof(entry->d_name));
      if (!end || !ends_with(entry->d_name, ".opus.wip")) continue;
      const size_t length = (size_t)(end - entry->d_name) - 4;
      if (length < sizeof(".opus") || length >= sizeof(candidate) || length >= name_len) continue;
      memcpy(candidate, entry->d_name, length);
      candidate[length] = 0;
      if (!micband_ack_name_valid(candidate) || strchr(candidate, '/') || strchr(candidate, '\\') ||
          (after_name && strcmp(candidate, after_name) <= 0) ||
          (name[0] && strcmp(candidate, name) >= 0) || publication_held(candidate)) continue;
      // The worker advances its cursor before checking this audio file. Each
      // stat here would restart a FAT directory walk for a provisional name.
      memcpy(name, candidate, length + 1);
    }
    if (closedir(dir) != 0) result = -1;
    if (result < 0) name[0] = 0;
  }
  storage_unlock();
  return result;
}

typedef struct MicbandAckFdContext {
  int fd;
  uint32_t started_ms;
} MicbandAckFdContext;

/* Cooperative admission bound, not an SD-driver timeout: never start another
 * ledger I/O after 150ms. An already-blocked DFS call and mandatory rollback /
 * close cleanup cannot be preempted here. Size/read-call caps bound CPU work. */
static bool micband_ack_fd_within_budget(void *opaque) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  return context &&
         (uint32_t)(micband_sf32_millis() - context->started_ms) <= 150u;
}

static int64_t micband_ack_fd_seek(void *opaque, int64_t offset, int whence) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  return context ? (int64_t)lseek(context->fd, (off_t)offset, whence) : -1;
}

static int32_t micband_ack_fd_read(void *opaque, void *buffer, uint32_t length) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  return context ? (int32_t)read(context->fd, buffer, length) : -1;
}

static int32_t micband_ack_fd_write(void *opaque, const void *buffer,
                                    uint32_t length) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  return context ? (int32_t)write(context->fd, buffer, length) : -1;
}

static bool micband_ack_fd_truncate(void *opaque, uint64_t length) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  return context && length <= (uint64_t)INT32_MAX &&
         ftruncate(context->fd, (off_t)length) == 0;
}

static bool micband_ack_fd_sync(void *opaque) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  return context && fsync(context->fd) == 0;
}

static bool micband_ack_fd_close(void *opaque) {
  MicbandAckFdContext *context = (MicbandAckFdContext *)opaque;
  if (!context || context->fd < 0) return false;
  const int fd = context->fd;
  context->fd = -1;
  return close(fd) == 0;
}

bool micband_sf32_storage_mark_acked(const char *name) {
  char path[96];
  format_path(path, sizeof(path), "/micband/ACKED.txt");
  if (!micband_ack_name_valid(name) || storage_breaker_blocked() ||
      !storage_lock(16)) return false;
  const uint32_t started_ms = micband_sf32_millis();
  MicbandAckFdContext context = {
      open(path, O_RDWR | O_CREAT | O_BINARY, 0644),
      started_ms};
  if (context.fd < 0) {
    storage_unlock();
    storage_note_result(false);
    return false;
  }
  MicbandAckLedgerOps ops = {
      &context,
      micband_ack_fd_seek,
      micband_ack_fd_read,
      micband_ack_fd_write,
      micband_ack_fd_truncate,
      micband_ack_fd_sync,
      micband_ack_fd_close,
      micband_ack_fd_within_budget,
  };
  const bool ok = micband_ack_ledger_append_exact(&ops, name);
  storage_unlock();
  storage_note_result(ok);
  return ok;
}

MicbandSf32AudioScanResult micband_sf32_storage_scan_pending_audio(
    const char *root, const char *active_name, const char *active_idea,
    MicbandSf32FileSkipCallback skip, void *context, MicbandSf32FileInfo *info) {
  if (!root || !info || !storage_lock(12)) return MICBAND_SF32_AUDIO_SCAN_ERROR;
  DIR *dir = opendir(root);
  if (!dir) {
    storage_unlock();
    return MICBAND_SF32_AUDIO_SCAN_ERROR;
  }

  MicbandSf32AudioScanResult result = MICBAND_SF32_AUDIO_EMPTY;
  struct dirent *entry;
  char audio_path[128];
  char start_path[128];
  char crc_path[128];
  char start_text[512];
  char crc_text[32];

  for (;;) {
    errno = 0;
    entry = readdir(dir);
    if (!entry) {
      if (errno != 0) result = MICBAND_SF32_AUDIO_SCAN_ERROR;
      break;
    }
    const char *name = entry->d_name;
    if (strcmp(name, ".") == 0 || strcmp(name, "..") == 0) continue;
    if (!ends_with(name, ".opus")) continue;
    if (active_name && active_name[0] && strcmp(name, active_name) == 0) continue;
    if (active_idea && strcmp(name, active_idea) == 0) continue;
    const int ack_status = acked_name_status(root, name);
    if (ack_status < 0) {
      errno = EIO;
      result = MICBAND_SF32_AUDIO_SCAN_ERROR;
      break;
    }
    if (ack_status > 0) continue;

    format_path(audio_path, sizeof(audio_path), "%s/%s", root, name);
    format_path(start_path, sizeof(start_path), "%s/%s.start", root, name);
    format_path(crc_path, sizeof(crc_path), "%s/%s.crc", root, name);
    struct stat st;
    if (stat(audio_path, &st) != 0) {
      result = MICBAND_SF32_AUDIO_SKIPPED;
      continue;
    }
    if (st.st_size <= 0) {
      if (st.st_size < 0 || recording_marker(root, name) != 0)
        result = MICBAND_SF32_AUDIO_SKIPPED;
      continue;
    }
    if (!read_text_file(start_path, start_text, sizeof(start_text)) ||
        !read_text_file(crc_path, crc_text, sizeof(crc_text))) {
      result = MICBAND_SF32_AUDIO_SKIPPED;
      continue;
    }

    memset(info, 0, sizeof(*info));
    snprintf(info->name, sizeof(info->name), "%s", name);
    info->size = (uint32_t)st.st_size;
    if (!parse_crc32_text(crc_text, &info->crc32)) {
      result = MICBAND_SF32_AUDIO_SKIPPED;
      continue;
    }
    parse_json_u64(start_text, "start_ts", &info->start_ts);
    uint64_t duration_ms = 0;
    parse_json_u64(start_text, "duration_ms", &duration_ms);
    info->duration_ms = (uint32_t)duration_ms;
    uint64_t quality_value = 0;
    if (parse_json_u64(start_text, "rec_gap_ms", &quality_value)) {
      info->rec_gap_ms = (uint32_t)quality_value;
    }
    if (parse_json_u64(start_text, "dropped_samples", &quality_value)) {
      info->dropped_samples = (uint32_t)quality_value;
    }
    if (parse_json_u64(start_text, "clipping_ppm", &quality_value)) {
      info->clipping_ppm = (uint32_t)quality_value;
    }
    if (parse_json_u64(start_text, "p95_q15", &quality_value)) {
      info->p95_q15 = (uint16_t)(quality_value > 32767ULL ? 32767ULL : quality_value);
    }
    if (parse_json_u64(start_text, "peak_q15", &quality_value)) {
      info->peak_q15 = (uint16_t)(quality_value > 32767ULL ? 32767ULL : quality_value);
    }
    parse_json_u64(start_text, "quality_samples", &info->quality_samples);
    parse_json_u64(start_text, "limiter_samples", &info->limiter_samples);
    if (!parse_json_string(start_text,
                           "start_ts_source",
                           info->start_ts_source,
                           sizeof(info->start_ts_source))) {
      snprintf(info->start_ts_source, sizeof(info->start_ts_source), "app_epoch_ms");
    }
    // Only an otherwise transferable item needs the extra directory lookup.
    if ((skip && skip(info, context)) || recording_marker(root, name) != 0) {
      result = MICBAND_SF32_AUDIO_SKIPPED;
      continue;
    }
    result = MICBAND_SF32_AUDIO_FOUND;
    break;
  }

  if (closedir(dir) != 0) result = MICBAND_SF32_AUDIO_SCAN_ERROR;
  storage_unlock();
  return result;
}

bool micband_sf32_storage_find_pending_audio_ex(
    const char *root, const char *active_name, MicbandSf32FileSkipCallback skip,
    void *context, MicbandSf32FileInfo *info, bool *scan_complete) {
  if (scan_complete) *scan_complete = false;
  const MicbandSf32AudioScanResult result = micband_sf32_storage_scan_pending_audio(
      root, active_name, RT_NULL, skip, context, info);
  // Legacy callers use scan_complete to detect directory exhaustion only.
  if (scan_complete && (result == MICBAND_SF32_AUDIO_EMPTY || result == MICBAND_SF32_AUDIO_SKIPPED)) {
    *scan_complete = true;
  }
  return result == MICBAND_SF32_AUDIO_FOUND;
}

bool micband_sf32_storage_find_pending_audio(const char *root,
                                             const char *active_name,
                                             MicbandSf32FileInfo *info) {
  return micband_sf32_storage_find_pending_audio_ex(
      root, active_name, RT_NULL, RT_NULL, info, RT_NULL);
}

static uint64_t micband_snapshot_hash_bytes(uint64_t hash, const void *data,
                                             size_t length) {
  const uint8_t *bytes = (const uint8_t *)data;
  for (size_t i = 0; i < length; ++i) {
    hash ^= bytes[i];
    hash *= 1099511628211ULL;
  }
  return hash;
}

static bool parse_recording_mark_name(const char *name, uint64_t *start, uint64_t *end) {
  if (strncmp(name, "record-mark-", 12) != 0) return false;
  char *separator = NULL;
  const uint64_t from = strtoull(name + 12, &separator, 10);
  if (separator == name + 12 || *separator != '-') return false;
  char *suffix = NULL;
  const uint64_t to = strtoull(separator + 1, &suffix, 10);
  if (strcmp(suffix, ".end") != 0 || from < 1577836800000ULL ||
      to <= from || to > 4102444800000ULL) return false;
  *start = from;
  *end = to;
  return true;
}

bool micband_sf32_storage_next_recording_mark(const char *root,
                                             uint64_t *start, uint64_t *end) {
  if (!storage_lock(12)) return false;
  DIR *dir = opendir(root);
  if (!dir) {
    storage_unlock();
    return false;
  }
  uint64_t next_start = 0, next_end = 0;
  struct dirent *entry;
  while ((entry = readdir(dir)) != RT_NULL) {
    uint64_t from = 0, to = 0;
    if (parse_recording_mark_name(entry->d_name, &from, &to) &&
        (next_end == 0 || to < next_end)) {
      next_start = from;
      next_end = to;
    }
  }
  closedir(dir);
  storage_unlock();
  *start = next_start;
  *end = next_end;
  return next_end != 0;
}

static uint64_t micband_snapshot_hash_u64(uint64_t hash, uint64_t value) {
  for (uint8_t i = 0; i < 8u; ++i) {
    const uint8_t byte = (uint8_t)(value >> (i * 8u));
    hash = micband_snapshot_hash_bytes(hash, &byte, 1u);
  }
  return hash;
}

static struct dirent *next_clear_entry(DIR *dir, bool *complete) {
  errno = 0;
  struct dirent *entry = readdir(dir);
  if (!entry && errno != 0) *complete = false;
  return entry;
}

// Legacy recordings and in-progress segments need not have a CRC sidecar.
static int storage_clear_crc_status(const char *path, uint32_t *crc) {
  errno = 0;
  const int fd = open(path, O_RDONLY | O_BINARY, 0);
  if (fd < 0) return (errno == ENOENT || errno == -ENOENT) ? 0 : -1;
  char text[32];
  const int count = read(fd, text, sizeof(text) - 1u);
  if (close(fd) != 0 || count < 0) return -1;
  text[count] = 0;
  return parse_crc32_text(text, crc) ? 1 : 0;
}

bool micband_sf32_storage_get_info(const char *root,
                                   const char *growing_name,
                                   MicbandSf32StorageInfo *info) {
  if (!root || !info) return false;
  memset(info, 0, sizeof(*info));
  if (storage_breaker_blocked() || !storage_lock(14)) return false;
  DIR *dir = opendir(root);
  if (!dir) {
    storage_unlock();
    return false;
  }
  struct dirent *entry;
  char path[128];
  bool complete = true;
  while ((entry = next_clear_entry(dir, &complete)) != RT_NULL) {
    const char *name = entry->d_name;
    if (!ends_with(name, ".opus")) continue;
    if (entry->d_type == DT_DIR || strlen(name) >= sizeof(info->growing_name) ||
        strlen(root) + strlen(name) + sizeof("/.start") > sizeof(path)) {
      complete = false;
      break;
    }
    format_path(path, sizeof(path), "%s/%s", root, name);
    struct stat st;
    if (stat(path, &st) != 0 || st.st_size < 0) {
      complete = false;
      break;
    }
    const bool acked = acked_contains_name(root, name, &complete);
    if (!complete) break;
    const bool growing = growing_name && growing_name[0] &&
                         strcmp(name, growing_name) == 0;
    info->files += 1u;
    info->bytes += (uint64_t)st.st_size;
    if (!acked) info->unsynced += 1u;
    uint64_t entry_hash = 1469598103934665603ULL;
    entry_hash = micband_snapshot_hash_bytes(entry_hash, name, strlen(name) + 1u);
    entry_hash = micband_snapshot_hash_u64(entry_hash, acked ? 1u : 0u);
    entry_hash = micband_snapshot_hash_u64(entry_hash, growing ? 1u : 0u);
    if (growing) {
      info->growing_present = true;
      info->growing_bytes = (uint64_t)st.st_size;
      snprintf(info->growing_name, sizeof(info->growing_name), "%s", name);
    } else {
      uint32_t crc32 = 0;
      format_path(path, sizeof(path), "%s/%s.crc", root, name);
      const int crc_valid = storage_clear_crc_status(path, &crc32);
      if (crc_valid < 0) {
        complete = false;
        break;
      }
      entry_hash = micband_snapshot_hash_u64(entry_hash, (uint64_t)st.st_size);
      entry_hash = micband_snapshot_hash_u64(entry_hash, crc_valid ? 1u : 0u);
      entry_hash = micband_snapshot_hash_u64(entry_hash, crc32);
    }
    info->identity_xor ^= entry_hash;
    info->identity_sum += entry_hash;
  }
  if (closedir(dir) != 0) complete = false;
  storage_unlock();
  if (!complete) memset(info, 0, sizeof(*info));
  return complete;
}

bool micband_sf32_storage_clear_recordings(
    const char *root, uint32_t generation, bool (*authorized)(uint32_t),
    MicbandSf32StorageClearResult *result) {
  if (!root || !authorized || !result) return false;
  memset(result, 0, sizeof(*result));
  if (storage_breaker_blocked() || !storage_lock(15)) return false;
  DIR *dir = opendir(root);
  if (!dir) {
    storage_unlock();
    storage_note_result(false);
    return false;
  }

  /* Clear the ACK ledger first and durably. If power fails during subsequent
   * unlinks, surviving audio is safely seen as unACKed and can be retransmitted;
   * stale ACK names can never suppress a newly-created same-hour recording. */
  char ack_path[128];
  format_path(ack_path, sizeof(ack_path), "%s/ACKED.txt", root);
  if (!authorized(generation)) {
    result->authorization_lost = true;
    closedir(dir);
    storage_unlock();
    return false;
  }
  const int ack_fd = open(ack_path, O_RDWR | O_CREAT | O_TRUNC | O_BINARY, 0644);
  const bool ack_synced = ack_fd >= 0 && fsync(ack_fd) == 0;
  const bool ack_closed = ack_fd >= 0 && close(ack_fd) == 0;
  if (!ack_synced || !ack_closed) {
    closedir(dir);
    storage_unlock();
    storage_note_result(false);
    return false;
  }

  bool complete = true;
  struct dirent *entry;
  char audio_path[128], start_path[128], crc_path[128];
  while ((entry = next_clear_entry(dir, &complete)) != RT_NULL) {
    const char *name = entry->d_name;
    uint64_t mark_start, mark_end;
    if (parse_recording_mark_name(name, &mark_start, &mark_end)) {
      format_path(audio_path, sizeof(audio_path), "%s/%s", root, name);
      if (unlink(audio_path) != 0) result->failed += 1u;
      continue;
    }
    if (!ends_with(name, ".opus")) continue;
    format_path(audio_path, sizeof(audio_path), "%s/%s", root, name);
    format_path(start_path, sizeof(start_path), "%s/%s.start", root, name);
    format_path(crc_path, sizeof(crc_path), "%s/%s.crc", root, name);
    struct stat st;
    if (stat(audio_path, &st) != 0 || st.st_size < 0) {
      complete = false;
      break;
    }
    bool audio_removed = false;
    const bool ok = micband_storage_remove_recording_set(
        audio_path, start_path, crc_path,
        storage_clear_remove_path, RT_NULL, &audio_removed);
    if (audio_removed) result->bytes_deleted += (uint64_t)st.st_size;
    if (ok) result->deleted += 1u;
    else result->failed += 1u;
  }
  if (closedir(dir) != 0) complete = false;

  /* Remove only orphan sidecars whose basename is itself an .opus file name.
   * Configuration, token, wallpaper and diagnostic files are untouched. */
  if (complete && (dir = opendir(root)) != RT_NULL) {
    while ((entry = next_clear_entry(dir, &complete)) != RT_NULL) {
      const char *name = entry->d_name;
      if (!ends_with(name, ".opus.start") && !ends_with(name, ".opus.crc") &&
          !ends_with(name, ".opus.wip")) continue;
      const size_t name_len = strlen(name);
      const size_t suffix_len = strlen(strrchr(name, '.'));
      if (name_len <= suffix_len || name_len - suffix_len >= 64u) {
        result->failed += 1u;
        continue;
      }
      char audio_name[64];
      memcpy(audio_name, name, name_len - suffix_len);
      audio_name[name_len - suffix_len] = 0;
      format_path(audio_path, sizeof(audio_path), "%s/%s", root, audio_name);
      format_path(start_path, sizeof(start_path), "%s/%s", root, name);
      bool removed = false;
      if (!micband_storage_remove_orphan_sidecar(
              audio_path, start_path,
              storage_clear_path_exists,
              storage_clear_remove_path,
              &complete, &removed)) {
        result->failed += 1u;
      }
      if (!complete) break;
    }
    if (closedir(dir) != 0) complete = false;
  } else {
    complete = false;
  }
  if (!complete) result->failed += 1u;
  if (micband_storage_clear_may_reset_quarantine(complete, result->failed) &&
      strcmp(root, "/micband") == 0)
    memset(publication_holds, 0, sizeof(publication_holds));
  storage_unlock();
  storage_note_result(result->failed == 0u);
  return result->failed == 0u;
}

bool micband_sf32_storage_ensure_free_ex(const char *root, uint32_t min_free_bytes,
                                         const MicbandSf32PrunePolicy *protected_name) {
  if (!root || min_free_bytes == 0) return true;
  if (storage_breaker_blocked()) return false; /* 冷却期不做目录级清扫(重 IO) */
  if (!storage_lock(13)) return false;
  uint64_t free_bytes;
  int pruned;
  unsigned retries = 0;
recheck:
  if (!free_bytes_for_path(root, &free_bytes)) goto failed;
  if (free_bytes >= min_free_bytes) {
    storage_unlock();
    return true;
  }

  LOG_W("storage low: %lu bytes free, pruning ACKed audio in %s",
        (unsigned long)free_bytes,
        root);
  if (protected_name) protected_name->take_changes();
  pruned = prune_acked_audio_files(root, min_free_bytes, protected_name);
  if (pruned == PRUNE_RESELECT) goto changed;
  if (pruned < 0 || !free_bytes_for_path(root, &free_bytes)) goto failed;
  LOG_I("storage free after pruning %lu ACKed files: %lu bytes",
        (unsigned long)pruned,
        (unsigned long)free_bytes);
  if (free_bytes < min_free_bytes) {
    LOG_W("storage still low: pruning oldest unACKed audio in %s", root);
    const int pruned_unacked = prune_oldest_unacked_audio_files(
        root, min_free_bytes, protected_name, retries == PRUNE_RETRIES);
    if (pruned_unacked == PRUNE_RESELECT) goto changed;
    if (pruned_unacked < 0 || !free_bytes_for_path(root, &free_bytes)) goto failed;
    LOG_I("storage free after pruning %lu oldest unACKed files: %lu bytes",
          (unsigned long)pruned_unacked,
          (unsigned long)free_bytes);
  }
  if (free_bytes < min_free_bytes) {
    if (protected_name && protected_name->take_changes()) goto changed;
    LOG_E("TF card still low after audio prune: %lu bytes free", (unsigned long)free_bytes);
  }
  storage_unlock();
  return free_bytes >= min_free_bytes;

changed:
  // Retry selection, never failed I/O. Bound churn from a simultaneous replay.
  if (++retries <= PRUNE_RETRIES) goto recheck;
failed:
  LOG_E("storage space check or audio prune failed");
  storage_unlock();
  return false;
}

int micband_sf32_storage_space_status(const char *root, uint32_t min_free_bytes) {
  if (!root || storage_breaker_blocked() || !storage_lock(13)) return -1;
  uint64_t bytes;
  const bool known = free_bytes_for_path(root, &bytes);
  storage_unlock();
  return known ? (bytes >= min_free_bytes) : -1;
}

bool micband_sf32_ble_start(const char *device_name,
                            const char *service_uuid,
                            const char *notify_uuid,
                            const char *control_uuid,
                            MicbandSf32ControlCallback on_control,
                            void *user) {
  (void)service_uuid;
  (void)notify_uuid;
  (void)control_uuid;
  g_ble.on_control = on_control;
  g_ble.control_user = user;
  snprintf(g_device_id_base_name, sizeof(g_device_id_base_name), "%s",
           device_name && device_name[0] ? device_name : "Micband");
  micband_device_id_prepare_early();
  g_ble.mailbox = rt_mb_create("mbble", 8, RT_IPC_FLAG_FIFO);
  if (!g_ble.mailbox) return false;
  if (!g_device_id_ready && !g_device_id_worker_started) {
    g_device_id_random_seed_ready = micband_auth_random_bytes(g_device_id_random_seed, 2u);
    rt_thread_t worker = rt_thread_create("mbid", micband_device_id_worker,
                                         NULL, 3072, 28, 10);
    if (worker) {
      g_device_id_worker_started = true;
      if (rt_thread_startup(worker) != RT_EOK) {
        rt_thread_delete(worker);
        g_device_id_worker_started = false;
        LOG_E("device ID worker start failed; bare name remains discoverable");
      }
    } else LOG_E("device ID worker unavailable; bare name remains discoverable");
  }
  sifli_ble_enable();
  return true;
}

bool micband_sf32_display_start(void) {
  if (g_display.running) return g_display.available;
  // A failed startup may already have published the thread and its shared
  // display resources. Do not free them or allocate a second set on retry.
  if (g_display.thread) return false;

#ifdef MICBAND_HW_V2
  /* v2:墨水屏不走 rt lcd 设备。渲染层(RGB565 影子帧/字体/壁纸)原样复用,
   * 只有送屏阶段换成 EPD 整刷(见 micband_display_flush_rotated 的 v2 分支)。
   * 240x240 且影子帧装得下 → 下方 rotate(整帧影子模式)自然为真。 */
  if (!micband_sf32_epd_init()) {
    LOG_W("display epd init failed");
    return false;
  }
  g_display.lcd = RT_NULL;
  memset(&g_display.info, 0, sizeof(g_display.info));
  g_display.info.width = 240;
  g_display.info.height = 240;
  g_display.info.draw_align = 1;
#else
  g_display.lcd = rt_device_find("lcd");
  if (!g_display.lcd) {
    LOG_W("display lcd device not found");
    return false;
  }
  if (rt_device_open(g_display.lcd, RT_DEVICE_OFLAG_RDWR) != RT_EOK) {
    LOG_W("display lcd open failed");
    g_display.lcd = RT_NULL;
    return false;
  }
  g_jdi_lcd_open = true;
  /* OPEN is asynchronous; this synchronized control sits behind it in the SDK
   * queue and therefore doubles as the startup barrier. JDI387A has no
   * TimeoutReset callback, so mode 2 is required to turn a 500ms panel timeout
   * into DRAW_ERR instead of an assert/watchdog reboot. */
  if (rt_device_control(g_display.lcd,
                        SF_GRAPHIC_CTRL_ASSERT_IF_DRAWTIMEOUT,
                        (void *)(uintptr_t)MICBAND_JDI_TIMEOUT_MODE) != RT_EOK) {
    LOG_W("display lcd timeout policy failed");
    rt_device_close(g_display.lcd);
    g_jdi_lcd_open = false;
    g_display.lcd = RT_NULL;
    return false;
  }
  if (rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_GET_INFO, &g_display.info) != RT_EOK) {
    LOG_W("display lcd info failed");
    rt_device_close(g_display.lcd);
    g_jdi_lcd_open = false;
    g_display.lcd = RT_NULL;
    return false;
  }
  uint16_t color_format = RTGRAPHIC_PIXEL_FORMAT_RGB565;
  rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_SET_BUF_FORMAT, &color_format);
#endif /* MICBAND_HW_V2 */

  uint16_t width = micband_display_aligned_width(g_display.info.width,
                                                 g_display.info.draw_align);
  uint16_t height = g_display.info.height;
  if (width < MICBAND_DISPLAY_MIN_WIDTH || height < MICBAND_DISPLAY_MIN_HEIGHT) {
    LOG_W("display lcd too small %ux%u", g_display.info.width, g_display.info.height);
    if (g_display.lcd) rt_device_close(g_display.lcd);
#ifndef MICBAND_HW_V2
    g_jdi_lcd_open = false;
#endif
    g_display.lcd = RT_NULL;
    return false;
  }

  uint16_t buffer_lines = height < MICBAND_DISPLAY_BUFFER_LINES
      ? height
      : MICBAND_DISPLAY_BUFFER_LINES;
  g_display.buffer = (uint16_t *)rt_malloc((uint32_t)width *
                                           (uint32_t)buffer_lines *
                                           sizeof(uint16_t));
  if (!g_display.buffer) {
    LOG_W("display buffer alloc failed");
    if (g_display.lcd) rt_device_close(g_display.lcd);
#ifndef MICBAND_HW_V2
    g_jdi_lcd_open = false;
#endif
    g_display.lcd = RT_NULL;
    return false;
  }
  g_display.width = width;
  g_display.height = height;
  g_display.buffer_lines = buffer_lines;
  g_display.render_y = 0;
  g_display.render_lines = buffer_lines;
  if (!g_device_id_worker_started) micband_device_id_prepare_early();
#ifdef MICBAND_HW_V2
  /* A real startup foundation, unlike a later status-only request. */
  g_display.refresh_reason_mask |= MICBAND_DISPLAY_REASON_BOOT;
  if (micband_sf32_auth_bound()) {
    /* Orderly shutdown clears EPD to white. Boot must paint the current valid
     * wallpaper once, including factory fallback; later reconnects stay quiet. */
    g_display.bound_connection_active = true;
    g_display.bound_disconnect_pending = false;
    g_display.bound_disconnect_since_ms = 0;
    g_display.retained_frame_unverified = false;
    g_display.wallpaper_dirty = false;
    g_display.status_dirty = true;
    LOG_I("display cold boot: present current wallpaper once; link remains decoupled");
  } else {
    g_display.retained_frame_unverified = false;
    g_display.status_dirty = true;
  }
#else
  g_jdi_driver_state = MICBAND_JDI_DRIVER_HEALTHY;
  g_jdi_draw_query_failures = 0;
  g_jdi_recovery_attempts = 0;
  g_jdi_recovery_last_ms = 0;
  g_jdi_recovery_safe = false;
  {
    uint8_t stale_draw_error = 0;
    rt_device_control(g_display.lcd, SF_GRAPHIC_CTRL_GET_DRAW_ERR,
                      &stale_draw_error);
  }
  /* Static zero initialization already gives a bound cold boot its Waiting
   * state. Do not reset link truth here: delayed startup after an allocation or
   * LCD failure may follow an authenticated connection (or a later disconnect)
   * already published by display_set_bound_connection while no worker existed. */
  g_display.status_dirty = true;
#endif
  /* 整屏 CCW 90°。方形且影子帧装得下才启用;否则回退不旋转 */
  g_display.rotate = (width == height) &&
      ((uint32_t)width * (uint32_t)height <= MICBAND_DISPLAY_SHADOW_MAX_PIXELS);
  if (!g_display.rotate) {
    LOG_W("display rotate disabled (%ux%u)", width, height);
  }
  g_display.mutex = rt_mutex_create("mbdisp", RT_IPC_FLAG_PRIO);
  g_display.lcd_flush_sem = rt_sem_create("mbdlcd", 1, RT_IPC_FLAG_FIFO);
  g_display.render_sem = rt_sem_create("mbdrnd", 0, RT_IPC_FLAG_FIFO);
  if (!g_display.mutex || !g_display.lcd_flush_sem || !g_display.render_sem) {
    if (g_display.render_sem) rt_sem_delete(g_display.render_sem);
    if (g_display.lcd_flush_sem) rt_sem_delete(g_display.lcd_flush_sem);
    if (g_display.mutex) rt_mutex_delete(g_display.mutex);
    g_display.render_sem = RT_NULL;
    g_display.lcd_flush_sem = RT_NULL;
    g_display.mutex = RT_NULL;
    rt_free(g_display.buffer);
    g_display.buffer = RT_NULL;
    if (g_display.lcd) rt_device_close(g_display.lcd);
#ifndef MICBAND_HW_V2
    g_jdi_lcd_open = false;
#endif
    g_display.lcd = RT_NULL;
    return false;
  }

#ifndef MICBAND_HW_V2
  rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_POWERON, RT_NULL);
  uint8_t brightness = 100;
  rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_SET_BRIGHTNESS, &brightness);
#endif /* !MICBAND_HW_V2:墨水屏无背光/无POWERON控制,epd_init 已完成上电初始化 */

  g_display.available = true;
  g_display.running = true;
  g_display.thread = rt_thread_create("mbdisp",
                                      micband_display_thread,
                                      RT_NULL,
                                      MICBAND_DISPLAY_THREAD_STACK,
                                      MICBAND_DISPLAY_THREAD_PRIORITY,
                                      MICBAND_DISPLAY_THREAD_TICK);
  if (!g_display.thread) {
    g_display.running = false;
    g_display.available = false;
    rt_sem_delete(g_display.render_sem);
    rt_sem_delete(g_display.lcd_flush_sem);
    rt_mutex_delete(g_display.mutex);
    g_display.render_sem = RT_NULL;
    g_display.lcd_flush_sem = RT_NULL;
    g_display.mutex = RT_NULL;
    rt_free(g_display.buffer);
    g_display.buffer = RT_NULL;
    if (g_display.lcd) rt_device_close(g_display.lcd);
#ifndef MICBAND_HW_V2
    g_jdi_lcd_open = false;
#endif
    g_display.lcd = RT_NULL;
    return false;
  }
  if (rt_thread_startup(g_display.thread) != RT_EOK) {
    g_display.running = false;
    g_display.available = false;
    LOG_E("display thread startup failed");
    return false;
  }
  LOG_I("display status panel started %ux%u lcd=%ux%u align=%u buffer_lines=%u",
        g_display.width,
        g_display.height,
        g_display.info.width,
        g_display.info.height,
        g_display.info.draw_align,
        g_display.buffer_lines);
  return true;
}

void micband_sf32_display_update_recording(const MicbandSf32RecordingStatus *status) {
  if (!status || !g_display.mutex) return;
  if (rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
    g_display.recording = *status;
    rt_mutex_release(g_display.mutex);
  }
}

void micband_sf32_display_set_pairing_code(const char *code) {
  char next[sizeof(g_display.pairing_message)];
  snprintf(next, sizeof(next), "%s", code && code[0] ? code : "");
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display pair-code lock failed; request skipped");
    return;
  }
  /* A new request can replace an expired one before its cleanup tick.
   * Never reuse the previous request's frame acknowledgement. */
  const bool changed = strcmp(g_display.pairing_message, next) != 0 ||
                       strcmp(next, "Click once") == 0;
#ifdef MICBAND_HW_V2
  if (next[0]) {
    g_display.pairable_id_requested = false;
    g_display.pairable_id_dismissed = true;
  }
#endif
  uint32_t log_generation = 0;
  if (changed) {
    snprintf(g_display.pairing_message, sizeof(g_display.pairing_message), "%s", next);
#ifndef MICBAND_HW_V2
    g_display.pairing_presented_at_ms = 0;
#endif
    /* 设备号/验证码是方屏最高优先级：允许绕过普通 20s 刷新冷却；若面板
     * 正在 BUSY，不打断物理整刷，结束后立即呈现合并后的最新状态。 */
 #ifdef MICBAND_HW_V2
    micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_PAIRING);
 #else
    micband_display_request_locked(MICBAND_DISPLAY_REASON_PAIRING, true);
    g_display.pairing_generation = g_display.desired_generation;
 #endif
    log_generation = g_display.desired_generation;
  }
  if (has_mutex) rt_mutex_release(g_display.mutex);
#ifdef MICBAND_HW_V2
  if (changed) micband_display_v2_priority(true);
#endif
  if (changed && g_display.render_sem) rt_sem_release(g_display.render_sem);
  /* Serial output can block on its own lock. Never keep an input/charge
   * caller's display mutex locked while logging the already-published update. */
  if (changed) LOG_I("display request gen=%lu reason=%s priority=urgent",
                     (unsigned long)log_generation,
                     next[0] ? "pair-code" : "pair-code-clear");
}

void micband_sf32_display_show_repair_notice(void) {
#ifdef MICBAND_HW_V2
  /* 方屏 repair 用确认音并直接进入设备号画面，不显示中间 Re-pair 帧。 */
  return;
#else
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display repair-notice lock failed; request skipped");
    return;
  }
  const bool changed = strcmp(g_display.pairing_message, "Re-pair") != 0 ||
                       g_display.bound_connection_active ||
                       g_display.bound_disconnect_pending;
  uint32_t log_generation = 0;
  if (changed) {
    snprintf(g_display.pairing_message, sizeof(g_display.pairing_message),
             "%s", "Re-pair");
    g_display.bound_connection_active = false;
    g_display.bound_disconnect_pending = false;
    g_display.bound_disconnect_since_ms = 0;
    g_display.pairing_presented_at_ms = 0;
    micband_display_request_locked(MICBAND_DISPLAY_REASON_PAIRING |
                                   MICBAND_DISPLAY_REASON_LINK, true);
    g_display.pairing_generation = g_display.desired_generation;
    log_generation = g_display.desired_generation;
  }
  if (has_mutex) rt_mutex_release(g_display.mutex);
  if (changed && g_display.render_sem) rt_sem_release(g_display.render_sem);
  if (changed) {
    LOG_I("display request gen=%lu reason=repair-notice priority=urgent",
          (unsigned long)log_generation);
  }
#endif
}

uint32_t micband_sf32_display_pairing_presented_at_ms(const char *code) {
#ifdef MICBAND_HW_V2
  (void)code;
  return 0;
#else
  if (!code || !code[0] || !g_display.mutex) return 0;
  uint32_t result = 0;
  if (rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
    if (strcmp(g_display.pairing_message, code) == 0) {
      result = g_display.pairing_presented_at_ms;
    }
    rt_mutex_release(g_display.mutex);
  }
  return result;
#endif
}

void micband_sf32_display_show_pairable_id(void) {
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display pairable-id lock failed; request skipped");
    return;
  }
#ifdef MICBAND_HW_V2
  /* Replacing a legacy code requires a new foundation even without a QR. */
  const bool had_pairing_message = g_display.pairing_message[0] != 0;
#endif
  g_display.pairing_message[0] = 0;
#ifndef MICBAND_HW_V2
  g_display.pairing_generation = 0;
  g_display.pairing_presented_at_ms = 0;
#endif
  g_display.bound_connection_active = false;
  g_display.bound_disconnect_pending = false;
  g_display.bound_disconnect_since_ms = 0;
#ifdef MICBAND_HW_V2
  g_display.pairable_id_requested = true;
  g_display.pairable_id_dismissed = false;
  micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_ID |
      MICBAND_DISPLAY_REASON_LINK |
      (had_pairing_message ? MICBAND_DISPLAY_REASON_PAIRING : 0u));
#else
  micband_display_request_locked(MICBAND_DISPLAY_REASON_PAIRING |
                                 MICBAND_DISPLAY_REASON_LINK, true);
#endif
  const uint32_t log_generation = g_display.desired_generation;
  if (has_mutex) rt_mutex_release(g_display.mutex);
#ifdef MICBAND_HW_V2
  micband_display_v2_priority(true);
#endif
  if (g_display.render_sem) rt_sem_release(g_display.render_sem);
  LOG_I("display request gen=%lu reason=pairable-id priority=urgent id=%s",
        (unsigned long)log_generation,
        g_ble.id_suffix[0] ? g_ble.id_suffix : "----");
}

bool micband_sf32_display_hide_pairable_id(void) {
#ifdef MICBAND_HW_V2
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    /* Do not turn a failed display-state read into an accidental recording. */
    LOG_W("display ID hide lock failed; click consumed");
    return true;
  }
  const bool active = g_display.pairable_id_requested ||
      g_display.pairable_id_presented || g_display.pairable_id_inflight ||
      g_display.pair_qr_may_show;
  const bool changed = active && !g_display.pairable_id_dismissed;
  g_display.pairable_id_requested = false;
  if (active) g_display.pairable_id_dismissed = true;
  if (changed) micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_ID);
  if (has_mutex) rt_mutex_release(g_display.mutex);
  if (changed) micband_display_v2_priority(true);
  if (changed && g_display.render_sem) rt_sem_release(g_display.render_sem);
  return active;
#else
  return false;
#endif
}

void micband_sf32_display_set_charging(bool active, uint8_t percent, bool full) {
#ifdef MICBAND_HW_V2
  const uint32_t requested_ms = rt_tick_get_millisecond();
#endif
  if (percent > 100) percent = 100;
  bool changed;
  uint32_t log_generation = 0;
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display charge lock failed; request skipped");
    return;
  }
  bool display_full = full;
#ifdef MICBAND_HW_V2
  /* 满电后进入涓流/回充不再刷回 CHG；保持 FULL 到拔电。App 仍通过独立
   * device_event 得到真实 full=false，不把屏幕策略反向污染数据状态。 */
  if (active && g_display.charging_active && g_display.charging_full && !full) {
    display_full = true;
  }
  changed = !g_display.battery_status_available ||
            g_display.charging_active != active ||
            g_display.charging_full != display_full;
#else
  /* The JDI has no battery overlay when unplugged. Keep the cache current,
   * but hidden percentage/full changes must not cause a whole wallpaper frame
   * competing with a key/repair. Plug/unplug and visible charge changes still
   * refresh immediately; first plugged-in status also paints the overlay. */
  changed = g_display.charging_active != active ||
            (active && (!g_display.battery_status_available ||
                        g_display.charging_percent != percent ||
                        g_display.charging_full != display_full));
#endif
  g_display.battery_status_available = true;
  g_display.charging_active = active;
  g_display.charging_percent = percent;
  g_display.charging_full = display_full;
  if (changed) {
    /* Stable V2 UI edges request immediate composition; the panel's
     * partial-refresh cooldown remains enforced. */
#ifdef MICBAND_HW_V2
    micband_display_request_locked(MICBAND_DISPLAY_REASON_CHARGE, true);
#else
    micband_display_request_locked(MICBAND_DISPLAY_REASON_CHARGE, false);
#endif
    log_generation = g_display.desired_generation;
  }
  if (has_mutex) rt_mutex_release(g_display.mutex);
  if (changed && g_display.render_sem) rt_sem_release(g_display.render_sem);
#ifdef MICBAND_HW_V2
  if (changed) LOG_I("display request gen=%lu reason=charge active=%d full=%d ms=%lu",
                     (unsigned long)log_generation, active ? 1 : 0,
                     display_full ? 1 : 0, (unsigned long)requested_ms);
#else
  if (changed) LOG_I("display request gen=%lu reason=charge active=%d full=%d",
                     (unsigned long)log_generation, active ? 1 : 0,
                     display_full ? 1 : 0);
#endif
}

void micband_sf32_display_set_bound_connection(bool active) {
  bool changed = false;
  bool wake = false;
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display link lock failed; request skipped");
    return;
  }
#ifdef MICBAND_HW_V2
  if (active) {
    const bool had_pairable_id = g_display.pairable_id_requested ||
        g_display.pairable_id_presented || g_display.pairable_id_inflight ||
        g_display.pair_qr_may_show;
    const bool had_pairing_message = g_display.pairing_message[0] != 0;
    g_display.bound_disconnect_pending = false;
    g_display.bound_disconnect_since_ms = 0;
    /* 配对成功要原子地“清 6 位码 + 隐藏连接浮层”，不能先后发两次慢屏
     * 请求，否则调度抢占时会先把旧码再整刷一遍。 */
    g_display.pairing_message[0] = 0;
    g_display.pairable_id_requested = false;
    g_display.pairable_id_dismissed = true;
    /* Only an actual unbound/pairing frame needs a physical clear on success.
     * Ordinary reconnect begins with bound_connection_active still true and is
     * deliberately a zero-refresh state transition. */
    changed = had_pairable_id || had_pairing_message;
    g_display.bound_connection_active = true;
    if (changed) {
      micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_LINK |
          (had_pairing_message ? MICBAND_DISPLAY_REASON_PAIRING : MICBAND_DISPLAY_REASON_ID));
      wake = true;
    }
  } else {
    /* Authentication is revoked immediately. The app handles the 10s link-loss
     * delay for W separately from the 120s business-readiness buzzer. */
    g_display.bound_disconnect_pending = false;
    g_display.bound_disconnect_since_ms = 0;
  }
#else
  if (active) {
    const bool had_pairing_message = g_display.pairing_message[0] != 0;
    changed = !g_display.bound_connection_active || had_pairing_message;
    /* 认证成功和旧验证码清除必须是一次原子状态发布。否则主循环随后
     * pair_clear 的第二次请求可能让渲染线程先抓到“已连接但仍有旧码”。 */
    g_display.pairing_message[0] = 0;
    g_display.pairing_generation = 0;
    g_display.pairing_presented_at_ms = 0;
    g_display.bound_connection_active = true;
    g_display.bound_disconnect_pending = false;
    g_display.bound_disconnect_since_ms = 0;
  } else if (g_display.bound_connection_active && !g_display.bound_disconnect_pending) {
    // Defer only the overlay. A repeated loss must not restart the timer.
    g_display.bound_disconnect_since_ms = rt_tick_get_millisecond();
    g_display.bound_disconnect_pending = true;
    wake = true;
  }
  if (changed) {
    micband_display_request_locked(MICBAND_DISPLAY_REASON_LINK, false);
    wake = true;
  }
#endif
  if (has_mutex) rt_mutex_release(g_display.mutex);
#ifdef MICBAND_HW_V2
  if (changed && active) micband_display_v2_priority(true);
#endif
  if (wake && g_display.render_sem) rt_sem_release(g_display.render_sem);
}

void micband_sf32_display_set_business_warning(bool visible) {
#ifdef MICBAND_HW_V2
  bool changed = false;
  const bool has_mutex = g_display.mutex != RT_NULL;
  if (has_mutex && rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) != RT_EOK) {
    LOG_W("display warning lock failed; request skipped");
    return;
  }
  if (g_display.business_warning_visible != visible) {
    g_display.business_warning_visible = visible;
    micband_display_request_locked(MICBAND_DISPLAY_REASON_WARNING, true);
    changed = true;
  }
  if (has_mutex) rt_mutex_release(g_display.mutex);
  if (changed && g_display.render_sem) rt_sem_release(g_display.render_sem);
  if (changed) LOG_I("display business warning %s requested", visible ? "show" : "clear");
#else
  (void)visible;
#endif
}

bool micband_sf32_display_wallpaper_buffer_in_use(const uint16_t *pixels) {
  if (!pixels) return false;
  if (g_display.mutex && rt_mutex_take(g_display.mutex, 0) != RT_EOK) return true;
  const bool busy = pixels == g_display.wallpaper.image_pixels ||
                    pixels == g_display.rendering_wallpaper_pixels;
  if (g_display.mutex) rt_mutex_release(g_display.mutex);
  return busy;
}

void micband_sf32_display_set_wallpaper(const MicbandSf32WallpaperStatus *status) {
  if (!status) return;
  MicbandSf32WallpaperStatus next = *status;
  next.active = true;
  next.category[sizeof(next.category) - 1] = 0;
  next.title[sizeof(next.title) - 1] = 0;
  next.mark[sizeof(next.mark) - 1] = 0;
  next.subtitle[sizeof(next.subtitle) - 1] = 0;
  next.image_path[sizeof(next.image_path) - 1] = 0;

  const bool has_image_metadata = next.image_pixels != RT_NULL ||
      next.image_path[0] != 0 || next.image_width != 0 ||
      next.image_height != 0 || next.image_bytes != 0;
  if (has_image_metadata && !micband_display_wallpaper_image_valid(&next)) {
    LOG_W("display rejected invalid wallpaper image ptr=%p bytes=%lu %ux%u",
          next.image_pixels, (unsigned long)next.image_bytes,
          next.image_width, next.image_height);
    next.image_pixels = RT_NULL;
    next.image_path[0] = 0;
    next.image_width = 0;
    next.image_height = 0;
    next.image_bytes = 0;
    next.image_crc32 = 0;
  }

  if (!next.category[0]) snprintf(next.category, sizeof(next.category), "today");
  if (!next.title[0]) snprintf(next.title, sizeof(next.title), "24H BADGE");
  if (!next.mark[0]) snprintf(next.mark, sizeof(next.mark), "24H");
  if (!next.subtitle[0]) snprintf(next.subtitle, sizeof(next.subtitle), "Wallpaper");

  // 壁纸整块结构体(含 image_pixels 指针+尺寸)的写入必须持锁原子完成。
  // 旧代码互斥超时就走无锁 else 兜底覆写,恰在最需要保护时与渲染线程并发,渲染
  // 可能读到 image_pixels 已更新而尺寸仍旧(或反之)的撕裂结构 → 越界读 PSRAM
  // 崩溃/花屏。渲染只在快照瞬间持锁(极短),这里阻塞获取无实际停顿风险;非 ISR
  // 上下文(BLE 控制/app 初始化)可安全阻塞。互斥未建(极早期)时单线程直写。
  if (g_display.mutex) {
    rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER);
    g_display.wallpaper = next;
    g_display.wallpaper_dirty = true;
#ifdef MICBAND_HW_V2
    micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_WALLPAPER);
#else
    micband_display_request_locked(MICBAND_DISPLAY_REASON_WALLPAPER, true);
#endif
    rt_mutex_release(g_display.mutex);
  } else {
    g_display.wallpaper = next;
    g_display.wallpaper_dirty = true;
#ifdef MICBAND_HW_V2
    micband_display_request_urgent_locked(MICBAND_DISPLAY_REASON_WALLPAPER);
#else
    micband_display_request_locked(MICBAND_DISPLAY_REASON_WALLPAPER, true);
#endif
  }
#ifdef MICBAND_HW_V2
  micband_display_v2_priority(true);
#endif
  LOG_I("display wallpaper set category=%s title=%s mark=%s image=%s %ux%u",
        next.category,
        next.title,
        next.mark,
        next.image_path,
        next.image_width,
        next.image_height);
  if (g_display.render_sem) rt_sem_release(g_display.render_sem);
}

static void micband_ble_log_tx_stats_if_needed(void) {
  const uint32_t now = rt_tick_get_millisecond();
  if (now - g_ble.notify_last_log_ms < MICBAND_BLE_STATS_INTERVAL_MS) return;

  LOG_I("BLE tx stats mtu=%u payload=%lu interval=%u ntf=%lu full=%lu",
        g_ble.mtu,
        (unsigned long)micband_sf32_ble_payload_max(),
        g_ble.conn_interval,
        (unsigned long)g_ble.notify_success_count,
        (unsigned long)g_ble.notify_queue_full_count);
  g_ble.notify_success_count = 0;
  g_ble.notify_queue_full_count = 0;
  g_ble.notify_last_log_ms = now;
}

static MicbandSf32BleNotifyResult micband_sf32_ble_try_notify_internal(
    const uint8_t *data, size_t len, uint32_t expected_generation) {
  if (!g_ble.connected || !g_ble.service_handle || !data || len == 0) {
    LOG_E("notify rejected connected=%d service=%p data=%p len=%lu",
          g_ble.connected,
          g_ble.service_handle,
          data,
          (unsigned long)len);
    return MICBAND_SF32_BLE_NOTIFY_ERROR;
  }
  if (expected_generation != 0u &&
      g_ble.conn_generation != expected_generation) {
    LOG_W("scoped notify rejected expected_gen=%lu current_gen=%lu",
          (unsigned long)expected_generation,
          (unsigned long)g_ble.conn_generation);
    return MICBAND_SF32_BLE_NOTIFY_ERROR;
  }
  /*
   * 活性证据必须在 !notify_enabled 早退之前记录(通路诊断):
   * 对端连上但从不写 CCCD 时,也需要让看门狗知道传输泵仍在尝试推数据;
   * 否则 connected 恒真会同时挡住广播看门狗,设备无法被发现。
   */
  /* 两个独立判据:notify_try_last_ms 只记录真实投递尝试(见下方),
   * CCCD 未就绪由 cccd_wait_since_ms 单独计时;避免把"泵在推数据"与
   * "CCCD 未就绪"混为同一变量而误杀健康空闲连接。 */
  if (!g_ble.notify_enabled) {
    if (g_ble.cccd_wait_since_ms == 0) g_ble.cccd_wait_since_ms = rt_tick_get_millisecond();
    return MICBAND_SF32_BLE_NOTIFY_BUSY;
  }
  g_ble.cccd_wait_since_ms = 0;
  /* 长度上限取链路真实能力(ATT 载荷 = MTU-3),不是 payload_max 的 244。
   * 244 是二进制分片路径编译期缓冲(pending_payload[]/frame[])的尺寸,
   * 属于调用方自己的约束;本函数只负责当前帧能否通过链路发送。
   * 二进制分片仍按 244 自行切块,不受此处放宽影响。 */
  const size_t att_payload_max = g_ble.mtu > 3 ? (size_t)g_ble.mtu - 3 : 20;
  if (len > att_payload_max) {  // 去重复 !notify_enabled 判断(上一行已挡)
    LOG_E("notify unavailable enabled=%d len=%lu att_max=%lu mtu=%u",
          g_ble.notify_enabled,
          (unsigned long)len,
          (unsigned long)att_payload_max,
          g_ble.mtu);
    return MICBAND_SF32_BLE_NOTIFY_ERROR;
  }

  const uint32_t now = rt_tick_get_millisecond();
  if (g_ble.next_notify_ms != 0 && now < g_ble.next_notify_ms) {
    return MICBAND_SF32_BLE_NOTIFY_BUSY;
  }

  sibles_value_t value;
  value.hdl = g_ble.service_handle;
  value.idx = MICBAND_ATT_NOTIFY_VALUE;
  value.len = len;
  value.value = (uint8_t *)data;
  /* Snapshot the index with the last generation check. Never call the stack
   * or log with interrupts masked. */
  uint8_t conn_idx;
  if (expected_generation != 0u) {
    const rt_base_t level = rt_hw_interrupt_disable();
    const uint32_t generation = g_ble.conn_generation;
    const bool current = g_ble.connected && generation == expected_generation;
    conn_idx = g_ble.conn_idx;
    rt_hw_interrupt_enable(level);
    if (!current) {
      LOG_W("scoped notify crossed connection boundary expected_gen=%lu current_gen=%lu",
            (unsigned long)expected_generation, (unsigned long)generation);
      return MICBAND_SF32_BLE_NOTIFY_ERROR;
    }
  } else {
    conn_idx = g_ble.conn_idx;
  }
  g_ble.notify_try_last_ms = now;  /* 断链看门狗:记"泵仍在真实尝试" */
  const int written = sibles_write_value(conn_idx, &value);
  if (written == (int)len) {
#if MICBAND_BLE_CHUNK_DELAY_MS > 0
    rt_thread_mdelay(MICBAND_BLE_CHUNK_DELAY_MS);
#endif
    g_ble.notify_success_count += 1;
    micband_ble_note_tx_bytes(len);
    g_ble.next_notify_ms = rt_tick_get_millisecond() + MICBAND_BLE_NOTIFY_SPACING_MS;
    micband_ble_log_tx_stats_if_needed();
    return MICBAND_SF32_BLE_NOTIFY_OK;
  }
  if (written == 0) {
    g_ble.notify_queue_full_count += 1;
    micband_ble_log_tx_stats_if_needed();
    return MICBAND_SF32_BLE_NOTIFY_BUSY;
  }

  LOG_E("notify write failed ret=%d len=%lu", written, (unsigned long)len);
  return MICBAND_SF32_BLE_NOTIFY_ERROR;
}

MicbandSf32BleNotifyResult micband_sf32_ble_try_notify(const uint8_t *data,
                                                        size_t len) {
  return micband_sf32_ble_try_notify_internal(data, len, 0u);
}

MicbandSf32BleNotifyResult micband_sf32_ble_try_notify_generation(
    const uint8_t *data, size_t len, uint32_t expected_generation) {
  if (expected_generation == 0u) return MICBAND_SF32_BLE_NOTIFY_ERROR;
  return micband_sf32_ble_try_notify_internal(data, len, expected_generation);
}

bool micband_sf32_ble_notify(const uint8_t *data, size_t len) {
  const uint32_t send_start = rt_tick_get_millisecond();
  while (g_ble.connected && g_ble.notify_enabled) {
    MicbandSf32BleNotifyResult result = micband_sf32_ble_try_notify(data, len);
    if (result == MICBAND_SF32_BLE_NOTIFY_OK) return true;
    if (result == MICBAND_SF32_BLE_NOTIFY_ERROR) return false;
    if (rt_tick_get_millisecond() - send_start > MICBAND_BLE_QUEUE_TIMEOUT_MS) return false;
    rt_thread_mdelay(MICBAND_BLE_QUEUE_RETRY_DELAY_MS);
  }
  LOG_E("notify stopped connected=%d enabled=%d", g_ble.connected, g_ble.notify_enabled);
  return false;
}

bool micband_sf32_ble_is_connected(void) {
  return g_ble.connected;
}

void micband_sf32_ble_get_status(MicbandSf32BleStatus *status) {
  if (!status) return;
  memset(status, 0, sizeof(*status));
  const uint32_t now = rt_tick_get_millisecond();
  const rt_base_t level = rt_hw_interrupt_disable();
  status->connected = g_ble.connected;
  status->notify_enabled = g_ble.notify_enabled;
  status->mtu = g_ble.mtu;
  status->conn_interval = g_ble.conn_interval;
  status->conn_latency = g_ble.conn_latency;
  status->queue_full_count = g_ble.notify_queue_full_count;
  status->conn_generation = g_ble.conn_generation;
  memcpy(status->peer_address, g_ble.peer_address, sizeof(status->peer_address));
  status->peer_address_type = g_ble.peer_address_type;
  status->conn_index = g_ble.conn_idx;
  rt_hw_interrupt_enable(level);
  status->tx_rate_x10_kbps =
      (g_ble.tx_last_success_ms != 0 && now - g_ble.tx_last_success_ms <= 10000)
          ? g_ble.tx_rate_x10_kbps
          : 0;
}

size_t micband_sf32_ble_payload_max(void) {
  size_t payload = g_ble.mtu > 3 ? (size_t)g_ble.mtu - 3 : 20;
  if (payload == 0) payload = 20;
  if (payload > 244) payload = 244;
  return payload;
}

/* 断链升级恢复阈值 */
#define MICBAND_ZOMBIE_KICK_MAX 3   /* 连发 2 次 ble_gap_disconnect 无效即转本地 resync */
/* OTA 会话查询，与安装完成门分开：只有同 peer 的有界授权/实写进度才豁免。
 * DFU 走独立服务,普通控制通道零 RX 不能被当成升级链路失效。 */
extern int micband_ota_session_active(void);
/* CCCD 未就绪的独立判据:
 * "对端连上却从不写 CCCD"时必须能自救,否则 connected 恒真会挡住广播看门狗。
 * 20s 足够任何正常客户端完成 CCCD 写入。 */
#define MICBAND_CCCD_WAIT_MAX_MS 20000
#define MICBAND_CCCD_DISCONNECT_GRACE_MS 5000
#define MICBAND_ADV_STUCK_WARN_S 30 /* 广播持续 30s 起不来 → 升级为 WARN 日志 */
/* 普通 waiting/广播异常只允许恢复 BLE,绝不替用户重启整机。只有用户明确
 * 双击 Re-pair 后,清 bond + 本地 resync 仍无法恢复广播时,才允许一次整机
 * 兜底重启。armed 在调用 reboot 前先清,且 RAM 重启后默认未武装,不会循环。 */
#define MICBAND_PAIR_REPAIR_REBOOT_MS 15000u
#define MICBAND_PAIR_REPAIR_DISCONNECT_GRACE_MS 3000u
#define MICBAND_PAIR_REPAIR_ADV_STOP_GRACE_MS 3000u
/*
 * 重拉退避:
 * `mbox timeout write 0 82` 来自 SDK 的 BLE IPC 队列(bttx_t 线程往 LCPU 写命令)。
 * LCPU 侧协议栈阻塞时,高频调用 sibles_advertising_start 会继续向堵死的队列压入命令,
 * 使队列无法排空;退避可给 IPC 队列排空与 LCPU 自愈留出窗口。
 * 失败即翻倍:5→10→20→40→80s 封顶;成功或链路恢复即复位回 5s。
 * 普通广播异常只做本地恢复;整机重启严格限定在 Re-pair 后的一次兜底。
 */
#define MICBAND_ADV_RETRY_BASE_MS 5000u
#define MICBAND_ADV_RETRY_MAX_MS 80000u
#define MICBAND_ADV_START_CALLBACK_MAX_MS 5000u

extern void drv_reboot(void); /* SDK 提供(与 power_key 长按重启同一入口) */

static bool micband_pair_repair_complete_if_ready(void) {
  const bool radio_ready =
      (g_ble.connected && !g_pair_repair_disconnect_pending) ||
      (g_ble.advertising_active &&
       g_ble.advertising_state == MICBAND_ADV_ACTIVE &&
       !g_pair_repair_adv_restart_pending);
  if (g_pair_repair_bond_clear_state != MICBAND_PAIR_BOND_CLEAR_CONFIRMED ||
      !radio_ready) {
    return false;
  }
  /* bond 持久化和可连接空口都已确认。本轮 repair 已经完成；统一在这里
   * 解除一次重启兜底与配对门，避免“先广播、后 flash 回调”的顺序永远卡住。 */
  g_pair_repair_reboot_armed = false;
  g_pair_repair_started_ms = 0;
  g_pair_repair_disconnect_pending = false;
  g_pair_repair_disconnect_requested_ms = 0;
  g_pair_repair_adv_restart_pending = false;
  g_pair_repair_adv_stop_observed = false;
  g_pair_repair_adv_stop_requested_ms = 0;
  g_pair_repair_reboot_deferred_for_recording = false;
  g_pair_repair_reboot_deferred_for_display = false;
  return true;
}

/* Re-pair 的 15s 兜底截止时间必须独立于广播重试退避。广播失败后的
 * 5/10/20/40/80s 节流只控制何时再向 BLE IPC 队列发 start，不能把
 * 用户明确发起的一次 Re-pair 重启兜底拖到 20s 甚至 80s。
 *
 * 返回 true 表示已进入重启路径，调用方应立即结束本轮维护。 */
static bool micband_pair_repair_reboot_deadline_tick(uint32_t now_ms) {
  if (!g_pair_repair_reboot_armed || g_pair_repair_started_ms == 0) return false;
  // A successful authenticated OTA lease must not be preempted by an old
  // recovery deadline. A fresh physical repair cancels that lease first.
  if (micband_ota_session_active()) return false;

  /* ADV_STARTED 回调会首先取消 armed。这里再做一层状态保险：已成功
   * 广播或已有新连接，都说明恢复已成功，绝不允许重启健康设备。 */
  if (micband_pair_repair_complete_if_ready()) return false;

  if ((uint32_t)(now_ms - g_pair_repair_started_ms) <
      MICBAND_PAIR_REPAIR_REBOOT_MS) {
    return false;
  }

  /* 速记期间不强制重启;armed 保留,待速记结束后下一 tick 尽快执行。
   * 只记一次日志,不会重复武装或循环重启。 */
  if (micband_sf32_idea_recording_data_active()) {
    if (!g_pair_repair_reboot_deferred_for_recording) {
      g_pair_repair_reboot_deferred_for_recording = true;
      LOG_W("Micband Re-pair reboot deadline reached; defer until idea recording ends");
    }
    return false;
  }

#ifdef MICBAND_HW_V2
  /* A repair fallback must never cut power in the middle of a physical EPD
   * waveform. Defer the one allowed whole-MCU reboot until the display thread
   * has completed or failed its bounded panel-only recovery. */
  bool display_busy = false;
  if (g_display.running && g_display.mutex) {
    if (rt_mutex_take(g_display.mutex, 0) == RT_EOK) {
      display_busy = g_display.frame_in_progress;
      rt_mutex_release(g_display.mutex);
    } else {
      /* running display 持锁可能正处于真实整帧事务；初始化失败或显示未启动
       * 时 mutex 为空，不能把“没有显示线程”误判成永远 busy。 */
      display_busy = true;
    }
  }
  if (display_busy) {
    if (!g_pair_repair_reboot_deferred_for_display) {
      g_pair_repair_reboot_deferred_for_display = true;
      LOG_W("Micband Re-pair reboot deadline reached; defer until EPD frame ends");
    }
    return false;
  }
#endif

  const uint32_t elapsed_ms = now_ms - g_pair_repair_started_ms;
  /* 调用 reboot 前先清全部 RAM 武装态；即使 drv_reboot 异常返回，也不会
   * 在后续 tick 中再触发，整个生命周期最多一次。 */
  g_pair_repair_reboot_armed = false;
  g_pair_repair_started_ms = 0;
  g_pair_repair_disconnect_pending = false;
  g_pair_repair_disconnect_requested_ms = 0;
  g_pair_repair_adv_restart_pending = false;
  g_pair_repair_adv_stop_observed = false;
  g_pair_repair_adv_stop_requested_ms = 0;
  g_pair_repair_reboot_deferred_for_recording = false;
  g_pair_repair_reboot_deferred_for_display = false;
  LOG_W("Micband Re-pair recovery failed for %lums; one-shot reboot",
        (unsigned long)elapsed_ms);
  rt_thread_mdelay(50); /* 让日志出串口 */
  drv_reboot();
  return true;
}

static void micband_ble_force_local_resync(const char *reason) {
  LOG_W("Micband BLE local resync reason=%s conn=%u notify=%u",
        reason ? reason : "unknown",
        (unsigned)g_ble.conn_idx,
        (unsigned)g_ble.notify_enabled);
  g_ble.connected = false;
  g_ble.notify_enabled = false;
  g_ble.conn_idx = 0xff;
  g_ble.next_notify_ms = 0;
  g_ble.cccd_wait_since_ms = 0;
  g_ble.cccd_disconnect_requested_ms = 0;
  g_ble.zombie_kick_count = 0;
  g_ble.zombie_kick_last_ms = 0;
  /* 连接建立后控制器应已停广播。host/控制器状态若已分叉,不能继续相信旧
   * advertising_active=true;强制让下方广播看门狗本 tick 重拉。 */
  g_ble.advertising_active = false;
  micband_advertising_state_set(MICBAND_ADV_IDLE);
  g_ble.adv_watchdog_last_ms = 0;
}

void micband_sf32_ble_ensure_advertising(void) {
  if (!g_ble.power_on || g_ble.connected ||
      g_ble.advertising_state != MICBAND_ADV_IDLE) return;
  g_ble.adv_watchdog_last_ms = 0;
  micband_advertising_start(g_ble.device_name);
}

bool micband_sf32_ble_pair_reset_ready(void) {
  /* App 只会在已经调用 recover_after_pair_reset 后查询。只有 bond 删除已
   * 持久化确认且新广播真实启动（或手机已连入），才会清整组 repair 状态；
   * 广播失败或 flash pending/fail 都不会误报 ready。 */
  return micband_pair_repair_complete_if_ready();
}

void micband_sf32_ble_recover_after_pair_reset(void) {
  const uint32_t now_ms = rt_tick_get_millisecond();
  const bool tier_stop_in_flight = g_adv_stop_pending;
  g_pair_repair_started_ms = now_ms == 0 ? 1 : now_ms;
  g_pair_repair_reboot_armed = true;
  g_pair_repair_disconnect_pending = false;
  g_pair_repair_disconnect_requested_ms = 0;
  g_pair_repair_adv_restart_pending = false;
  g_pair_repair_adv_stop_observed = false;
  g_pair_repair_adv_stop_requested_ms = 0;
  g_pair_repair_reboot_deferred_for_recording = false;
  g_pair_repair_reboot_deferred_for_display = false;
  /* Repair is an explicit user recovery action. It owns any pending tier
   * transition and opens a fresh fast-advertising discovery window. */
  g_adv_stop_pending = false;
  g_adv_disc_since_ms = now_ms == 0 ? 1 : now_ms;
  g_adv_op_last_ms = now_ms;
  if (g_ble.connected) {
    g_pair_repair_disconnect_pending = true;
    ble_gap_disconnect_t dis;
    dis.conn_idx = g_ble.conn_idx;
    dis.reason = CO_ERROR_REMOTE_USER_TERM_CON;
    const uint8_t disconnect_ret = ble_gap_disconnect(&dis);
    g_pair_repair_disconnect_requested_ms = g_pair_repair_started_ms;
    /* 等真实 DISCONNECTED_IND 再由既有主线程路径重启广播。不能提前伪造
     * connected=false 并在控制器仍连着时 start，否则会把 BLE IPC 队列堵住。 */
    if (disconnect_ret == 0u) {
      LOG_I("Micband Re-pair BLE recovery: disconnect requested; wait for real event");
    } else {
      /* pending 保留；3s 后只做一次本地 resync，15s 一次重启兜底继续武装。 */
      LOG_W("Micband Re-pair BLE recovery: disconnect request failed ret=%u; grace fallback armed",
            (unsigned)disconnect_ret);
    }
    return;
  }
  if ((tier_stop_in_flight ||
       g_ble.advertising_state == MICBAND_ADV_STOPPING) &&
      g_ble.advertising_initialized) {
    /* The tier controller already sent stop. Transfer that exact operation to
     * repair instead of sending stop twice. Publishing pending before checking
     * advertising_active makes a concurrent STOPPED callback lossless. */
    g_pair_repair_adv_restart_pending = true;
    g_pair_repair_adv_stop_requested_ms = g_pair_repair_started_ms;
    if (!g_ble.advertising_active) {
      g_pair_repair_adv_stop_observed = true;
      g_pair_repair_adv_stop_requested_ms = 0;
    }
    LOG_I("Micband Re-pair BLE recovery: took ownership of tier stop; wait for STOPPED");
    return;
  }
  if (g_ble.advertising_state == MICBAND_ADV_ACTIVE &&
      g_ble.advertising_initialized) {
    /* 离线 repair 也要真实 stop→STOPPED→主线程 start，既验证空口状态又避免
     * 对已运行 context 重复 start 后收不到新 ADV_STARTED、15s 误重启。 */
    /* Publish ownership before the SDK call: some controller paths may report
     * STOPPED synchronously. */
    g_pair_repair_adv_restart_pending = true;
    g_pair_repair_adv_stop_requested_ms = g_pair_repair_started_ms;
    if (micband_advertising_stop()) {
      LOG_I("Micband Re-pair BLE recovery: advertising stop requested; wait for STOPPED");
      return;
    }
    g_pair_repair_adv_restart_pending = false;
    g_pair_repair_adv_stop_observed = false;
    g_pair_repair_adv_stop_requested_ms = 0;
    LOG_W("Micband Re-pair BLE recovery: advertising stop not started; force resync");
  }
  if (g_ble.advertising_state == MICBAND_ADV_STARTING ||
      g_ble.advertising_state == MICBAND_ADV_AUTO_RESTART_WAIT) {
    /* SDK 已经拥有一次 start/自动恢复。等待它的真实回调；看门狗超时后才
     * 允许一个手动 start，不能在 STARTING 窗口叠加第二条命令。 */
    LOG_I("Micband Re-pair BLE recovery: advertising transition already in flight state=%u",
          (unsigned)g_ble.advertising_state);
    return;
  }
  micband_ble_force_local_resync("pair-reset");
  micband_sf32_ble_ensure_advertising();
  LOG_I("Micband Re-pair BLE recovery armed (one reboot fallback after %lums)",
        (unsigned long)MICBAND_PAIR_REPAIR_REBOOT_MS);
}

void micband_sf32_ble_poll_control(void) {
  micband_device_id_publish_tick();
  rt_uint32_t value = 0;
  while (g_ble.mailbox && rt_mb_recv(g_ble.mailbox, &value, 0) == RT_EOK) {
    if (value == BLE_POWER_ON_IND) {
      g_ble.power_on = true;
      micband_service_init();
#ifdef BSP_BLE_SERIAL_TRANSMISSION
      // BLE OTA:串口传输服务承载 DFU 收包(与 micband 自定义 GATT 并存,
      // 照 SiFli peripheral_with_ota 例程);dfu_service/dfu_ctrl 自动桥接落 DFU_DOWNLOAD_REGION
      ble_serial_tran_init();
#endif
      micband_advertising_start(g_ble.device_name);
      LOG_I("Micband BLE power on");
    } else if (value == BLE_GAP_DISCONNECTED_IND) {
      if (g_ble.power_on) {
        /* initialized context 的唯一首发 owner 是 SDK is_auto_restart；这里再
         * start 会在 SDK STARTING 窗口收到 NOT_ALLOWED。5s 广播看门狗负责兜底。 */
        if (!g_ble.advertising_initialized) {
          micband_advertising_start(g_ble.device_name);
          LOG_I("Micband BLE disconnected before advertising init; start requested");
        } else {
          LOG_I("Micband BLE disconnected; awaiting SDK advertising auto-restart");
        }
      }
    }
  }

  /* 极少数栈异常下 disconnect 请求没有 DISCONNECTED_IND。只对明确触发的
   * repair 流程做 3s 本地补偿;普通断线不走这里,也不会形成循环重启。 */
  if (g_pair_repair_reboot_armed && g_pair_repair_disconnect_pending &&
      g_pair_repair_disconnect_requested_ms != 0 && !micband_ota_session_active()) {
    const uint32_t now_ms = rt_tick_get_millisecond();
    if ((uint32_t)(now_ms - g_pair_repair_disconnect_requested_ms) >=
        MICBAND_PAIR_REPAIR_DISCONNECT_GRACE_MS) {
      LOG_W("Micband Re-pair disconnect produced no event for %lums; local resync",
            (unsigned long)(now_ms - g_pair_repair_disconnect_requested_ms));
      g_pair_repair_disconnect_pending = false;
      g_pair_repair_disconnect_requested_ms = 0;
      micband_ble_force_local_resync("pair-reset-disconnect-timeout");
      micband_sf32_ble_ensure_advertising();
      /* 15s 是从双击开始的绝对截止,不因本地 fallback 续期。 */
      /* Give the just-requested local recovery at least one scheduler turn;
       * never fall through to the whole-MCU deadline in this same poll. */
      return;
    }
  }

  /* stop 请求成功却丢失 STOPPED 时，先在 3s 内完成本地状态对齐并立即重播。
   * 这仍是本次 repair 的同一轮有界恢复；只有后续持续失败才允许 15s 的
   * 一次整机兜底，不能因为单个异步事件丢失就原地等待重启。 */
  if (g_pair_repair_reboot_armed && g_pair_repair_adv_restart_pending &&
      !g_pair_repair_adv_stop_observed &&
      g_pair_repair_adv_stop_requested_ms != 0 && !micband_ota_session_active()) {
    const uint32_t now_ms = rt_tick_get_millisecond();
    if ((uint32_t)(now_ms - g_pair_repair_adv_stop_requested_ms) >=
        MICBAND_PAIR_REPAIR_ADV_STOP_GRACE_MS) {
      LOG_W("Micband Re-pair advertising stop produced no event for %lums; local resync",
            (unsigned long)(now_ms - g_pair_repair_adv_stop_requested_ms));
      g_pair_repair_adv_restart_pending = false;
      g_pair_repair_adv_stop_observed = false;
      g_pair_repair_adv_stop_requested_ms = 0;
      g_adv_stop_pending = false;
      micband_ble_force_local_resync("pair-reset-adv-stop-timeout");
      if (!g_adv_params_fast) micband_adv_reconfig_interval(true);
      micband_sf32_ble_ensure_advertising();
          /* 不重置 g_pair_repair_started_ms:本次 repair 只有一个绝对截止。 */
      return;
    }
  }

  if (g_pair_repair_adv_restart_pending &&
      g_pair_repair_adv_stop_observed &&
      !g_ble.connected &&
      g_ble.advertising_state == MICBAND_ADV_IDLE) {
    /* STOPPED 回调只改状态；射频操作统一留在本线程，避免 BLE 回调重入。 */
    g_pair_repair_adv_restart_pending = false;
    g_pair_repair_adv_stop_observed = false;
    g_pair_repair_adv_stop_requested_ms = 0;
    if (!g_adv_params_fast) micband_adv_reconfig_interval(true);
    micband_advertising_start(g_ble.device_name);
    LOG_I("Micband Re-pair BLE recovery: STOPPED observed; advertising restart requested");
    return;
  }

  /* Missing DISCONNECTED/STOPPED recovery always runs first. The one-shot
   * whole-MCU fallback is evaluated only after those local options had a turn,
   * and remains independent of mailbox initialization. */
  if (micband_pair_repair_reboot_deadline_tick(rt_tick_get_millisecond())) return;
  if (!g_ble.mailbox) return;

  // 断链看门狗:仍在持续尝试发(5s 内有 attempt)却 ≥45s 无一次
  // 成功 → 主动断链走正常 disconnected 事件,广播看门狗随即重拉。健康空闲连接
  // (无尝试)与慢速但有成功的连接都不会触发;15s 节流防断链在途重复踢。
  if (g_ble.connected) {
    const uint32_t now_ms = rt_tick_get_millisecond();
    /* CCCD 未就绪 → 主动断链,让广播看门狗把设备重新变得可见。
     * 这是独立判据:只看"连上了但通知通道始终没打开",与传输泵是否可发送无关;
     * 与 notify_try_last_ms 分开计时,避免误踢健康空闲连接。 */
    /* 加入 OTA 豁免. 当前流程先经已认证的控制通道 arm_ota.
     * DFU 数据可走只订阅 SiFli DATA 的连接, 此时 Micband NOTIFY 没有启用.
     * 在有效会话内跳过 CCCD 超时断链, 避免传输中断. */
    if (!g_ble.notify_enabled &&
        g_ble.cccd_wait_since_ms != 0 &&
        !micband_ota_session_active() &&
        g_ble.cccd_disconnect_requested_ms == 0 &&
        (now_ms - g_ble.cccd_wait_since_ms) >= MICBAND_CCCD_WAIT_MAX_MS) {
      LOG_W("Micband CCCD never enabled for %lums; disconnect so advertising can resume",
            (unsigned long)(now_ms - g_ble.cccd_wait_since_ms));
      /* 不能清掉等待状态后就撒手。实际 BT LINK 的 GAP 断链请求可能
       * 没有产生 DISCONNECTED_IND;旧代码从这里再也不会重试/复位,connected 恒真
       * 又挡住广播看门狗。记录请求时刻,给协议栈 5s;仍没回调就本地补做断链。 */
      g_ble.cccd_disconnect_requested_ms = now_ms == 0 ? 1 : now_ms;
      ble_gap_disconnect_t dis_cccd;
      dis_cccd.conn_idx = g_ble.conn_idx;
      dis_cccd.reason = CO_ERROR_REMOTE_USER_TERM_CON;
      ble_gap_disconnect(&dis_cccd);
    }
    if (!g_ble.notify_enabled &&
        g_ble.cccd_disconnect_requested_ms != 0 &&
        !micband_ota_session_active() &&
        (now_ms - g_ble.cccd_disconnect_requested_ms) >=
            MICBAND_CCCD_DISCONNECT_GRACE_MS) {
      LOG_W("Micband CCCD disconnect produced no event for %lums; local resync",
            (unsigned long)(now_ms - g_ble.cccd_disconnect_requested_ms));
      micband_ble_force_local_resync("cccd-disconnect-timeout");
    }
    const bool pump_active = g_ble.notify_try_last_ms != 0 &&
                             now_ms - g_ble.notify_try_last_ms < 5000;
    /* 基线取 max(本连接建立时刻, 最后成功发送时刻):tx_last_success_ms 是设备级
     * 全局量、重连不清零,若停在上一条连接的时刻会 < connected_since_ms,必须回退
     * 到本连接起点,否则新连接首包尚未成功(queue-full 爬坡)会被误判为断链
     * (回绕安全比较)。 */
    uint32_t last_ok_ms = g_ble.connected_since_ms;
    if ((int32_t)(g_ble.tx_last_success_ms - last_ok_ms) > 0) {
      last_ok_ms = g_ble.tx_last_success_ms;
    }
    /* 活性证据:只看"发不出去"会误杀健康的空闲连接,没东西可发时本来就长时间
     * 没有成功发送。中心只要还在写控制帧(ready/ack/status_request)就证明链路
     * 活着。断链判定同时要求同期没有任何 RX。 */
    const uint32_t rx_base = ((int32_t)(g_ble.rx_last_ms - g_ble.connected_since_ms) > 0)
                                 ? g_ble.rx_last_ms
                                 : g_ble.connected_since_ms;
    const bool rx_silent = (now_ms - rx_base) >= 45000;
    /*
     * OTA 期间必须豁免断链判定:DFU 数据走 SiFli 串口传输服务,不经过本模块的
     * 控制特征,刷机过程中 rx_last_ms 与 tx_last_success_ms 都不会刷新。
     * micband_ota_session_active 按同 peer/包和实际写入进度维护有界豁免;
     * 安装门只有全包落盘才打开,不能用安装门代替"正在升级"的状态。
     */
    if (pump_active && rx_silent && !micband_ota_session_active() &&
        now_ms - last_ok_ms >= 45000 &&
        (g_ble.zombie_kick_last_ms == 0 ||
         now_ms - g_ble.zombie_kick_last_ms >= 15000)) {
      g_ble.zombie_kick_last_ms = now_ms;
      g_ble.zombie_kick_count += 1;
      if (g_ble.zombie_kick_count < MICBAND_ZOMBIE_KICK_MAX) {
        LOG_W("Micband zombie link: notify starving %lus; force disconnect (kick %lu)",
              (unsigned long)((now_ms - last_ok_ms) / 1000),
              (unsigned long)g_ble.zombie_kick_count);
        ble_gap_disconnect_t dis;
        dis.conn_idx = g_ble.conn_idx;
        dis.reason = CO_ERROR_REMOTE_USER_TERM_CON;
        ble_gap_disconnect(&dis);
      } else {
        /* ble_gap_disconnect 连发 N 次仍 connected —— 控制器侧链路其实
         * 早断(GAP 拒断 ret 67 GAP_ERR_UNEXPECTED),只是 host 态残留把广播看门狗
         * 挡在 !connected 外。不再干等 GAP:本地强制置断,notify 随即被拒(2289 行
         * !connected 门)让 worker 收掉在途传输,下方广播看门狗本 tick 立即重拉广播,
         * 设备重新可见。等价一次"本地补发的断链事件"。 */
        LOG_W("Micband zombie link: gap disconnect ineffective after %lu kicks; local resync + re-advertise",
              (unsigned long)g_ble.zombie_kick_count);
        micband_ble_force_local_resync("notify-starvation");
      }
    }
  } else {
    /* 未连接:清零断链计数,下次从头计(正常断链也走这里) */
    g_ble.zombie_kick_count = 0;
    g_ble.zombie_kick_last_ms = 0;
  }

  const uint32_t adv_now_ms = rt_tick_get_millisecond();
  if ((g_ble.advertising_state == MICBAND_ADV_AUTO_RESTART_WAIT ||
       g_ble.advertising_state == MICBAND_ADV_STARTING ||
       g_ble.advertising_state == MICBAND_ADV_STOPPING) &&
      g_ble.advertising_state_since_ms != 0 &&
      (uint32_t)(adv_now_ms - g_ble.advertising_state_since_ms) >=
          MICBAND_ADV_START_CALLBACK_MAX_MS) {
    const MicbandAdvertisingState timed_out_state = g_ble.advertising_state;
    LOG_W("Micband advertising transition state=%u timed out; one owner retry allowed",
          (unsigned)timed_out_state);
    g_ble.advertising_active = false;
    micband_advertising_state_set(MICBAND_ADV_IDLE);
    if (timed_out_state == MICBAND_ADV_STOPPING &&
        g_pair_repair_adv_restart_pending) {
      /* repair 已拥有这次 stop；把超时等价为“本地确认已停”，下一 tick 立即
       * 从统一入口重播，绝不等待整机重启。 */
      g_pair_repair_adv_stop_observed = true;
      g_pair_repair_adv_stop_requested_ms = 0;
    } else if (timed_out_state != MICBAND_ADV_STOPPING) {
      /* 异步 start/auto-restart 没有成功回调也算一次失败，必须真正进入
       * 5→10→20→40→80s 退避，避免固定 5s 持续轰击 BLE IPC。 */
      if (g_ble.adv_retry_interval_ms == 0) {
        g_ble.adv_retry_interval_ms = MICBAND_ADV_RETRY_BASE_MS;
      }
      const uint32_t next = g_ble.adv_retry_interval_ms * 2u;
      g_ble.adv_retry_interval_ms =
          next > MICBAND_ADV_RETRY_MAX_MS ? MICBAND_ADV_RETRY_MAX_MS : next;
    }
    g_ble.adv_watchdog_last_ms = adv_now_ms;
  }

  // 广播看门狗:已上电、未连接、广播不在跑 → 5s 节流重拉。兜住一切
  // 静默失效路径(restart 失败/stop 事件丢失/栈状态错乱),保持设备可被发现。
  if (g_ble.power_on && !g_ble.connected &&
      g_ble.advertising_state == MICBAND_ADV_IDLE) {
    const uint32_t now_ms = adv_now_ms;
    if (g_ble.adv_stuck_since_ms == 0) g_ble.adv_stuck_since_ms = now_ms;
    if (g_ble.adv_retry_interval_ms == 0) g_ble.adv_retry_interval_ms = MICBAND_ADV_RETRY_BASE_MS;
    if (g_ble.adv_watchdog_last_ms == 0 ||
        now_ms - g_ble.adv_watchdog_last_ms >= g_ble.adv_retry_interval_ms) {
      g_ble.adv_watchdog_last_ms = now_ms;
      const uint32_t stuck_s = (now_ms - g_ble.adv_stuck_since_ms) / 1000;
      /* 广播持续无法恢复(连本地 resync 也未恢复)时只输出 WARN,不自动重启:
       * 跨重启持续的广播故障若调用 drv_reboot 可能形成无法通过 BLE 恢复的重启循环。
       * 当前退化为暂时不可发现,不使设备变砖。 */
      if (stuck_s >= MICBAND_ADV_STUCK_WARN_S) {
        LOG_W("Micband adv watchdog: advertising wedged %lus (retry every %lums)",
              (unsigned long)stuck_s, (unsigned long)g_ble.adv_retry_interval_ms);
      } else {
        LOG_I("Micband adv watchdog: not advertising while disconnected; restarting");
      }
      const bool start_requested = micband_advertising_start(g_ble.device_name);
      /* 只有请求本身被拒才立即退避；正常异步 STARTING 不能因回调尚未到达
       * 被误判为失败。异步失败只记日志，当前状态由5s有界超时放回
       * IDLE；这样旧失败回调不会覆盖后来的真正成功状态。 */
      if (!start_requested) {
        const uint32_t next = g_ble.adv_retry_interval_ms * 2u;
        g_ble.adv_retry_interval_ms =
            next > MICBAND_ADV_RETRY_MAX_MS ? MICBAND_ADV_RETRY_MAX_MS : next;
      }
    }
  } else if (g_ble.advertising_state == MICBAND_ADV_ACTIVE || g_ble.connected) {
    g_ble.adv_watchdog_last_ms = 0;
    g_ble.adv_stuck_since_ms = 0;
    g_ble.adv_retry_interval_ms = 0; /* 广播已起或已连接:退避复位,下次故障从 5s 重新爬 */
  }
}

/* 清除 BLE 协议栈层 bond:双击电源键"回开放模式"需要同时清除应用层
 * pair.token(TF 卡)和 SDK ble_cm 存在 NOR flash "ble" 分区的链路密钥,
 * 两层一起清才能换新手机重新绑定。 */
void micband_sf32_ble_clear_bonds(void) {
  if (!g_ble.power_on) {
    g_pair_repair_bond_clear_state = MICBAND_PAIR_BOND_CLEAR_FAILED;
    LOG_W("Micband bond clear skipped: BLE not powered yet");
    return;
  }
  /* Arm pending before entering the SDK: an unusually fast async completion
   * may run on the BLE event thread before this function returns. */
  g_pair_repair_bond_clear_state = MICBAND_PAIR_BOND_CLEAR_PENDING;
  const uint8_t ret = connection_manager_delete_all_bond();
  if (ret == CM_STATUS_OK) {
    g_pair_repair_bond_clear_state = MICBAND_PAIR_BOND_CLEAR_CONFIRMED;
  } else if (ret == CM_FLASH_PEDING) {
    /* Keep PENDING, or the event thread's already-published terminal state. */
  } else {
    /* CM_FLASH_FAIL and every other documented error are terminal for this
     * repair transaction; pair-reset-ready must stay false. */
    g_pair_repair_bond_clear_state = MICBAND_PAIR_BOND_CLEAR_FAILED;
  }
  LOG_I("Micband stack bond clear ret=%u state=%u", ret,
        (unsigned)g_pair_repair_bond_clear_state);
}

/* LCPU 睡眠占空测量口(分析):HCPU 直读 LPSYS_AON->SLP_CTRL
 * (bf0_pm.c 同款姿势,纯读零风险)。SLEEP_STATUS(bit4)/BT_WKUP(bit6) 由
 * 电力账单 1Hz 抽样统计占空——52x BLE 控制器睡不睡全押 ROM 默认,先确认再优化 */
uint32_t micband_sf32_lcpu_slp_ctrl(void) {
  return (uint32_t)hwp_lpsys_aon->SLP_CTRL;
}

#ifndef MICBAND_HW_V2
/* 曾据 16k 数字采样时钟使用 XTAL 判断可关闭音频 PLL.
 * 恢复 HAL 默认配置, 关闭 PLL 会影响 V1 模拟采集.
 * 仅显式请求关断时清除下方六个使能位并回读, 保留 bandgap/refgen.
 * keep_on=true 不写寄存器, 已关闭的 PLL 需由 HAL 重新启动. */
static bool g_audpll_keep_on = true;  /* 默认保持 HAL 配置;关断调试需 mbctl + 录音验证 */

static void micband_audio_pll_apply(void) {
  if (g_audpll_keep_on) {
    /* 保持=零触碰。HAL 在 START 路径已完成全部上电,保持路径不重新操作
     * 模拟位,避免违反文件头的模拟上电顺序要求。 */
    return;
  }
  hwp_audcodec->PLL_CFG0 &= ~AUDCODEC_PLL_CFG0_EN_IARY;
  hwp_audcodec->PLL_CFG0 &= ~AUDCODEC_PLL_CFG0_EN_VCO;
  hwp_audcodec->PLL_CFG0 &= ~AUDCODEC_PLL_CFG0_EN_ANA;
  hwp_audcodec->PLL_CFG2 &= ~AUDCODEC_PLL_CFG2_EN_DIG;
  hwp_audcodec->PLL_CFG3 &= ~AUDCODEC_PLL_CFG3_EN_SDM;
  hwp_audcodec->PLL_CFG4 &= ~AUDCODEC_PLL_CFG4_EN_CLK_DIG;
  const uint32_t cfg0 = hwp_audcodec->PLL_CFG0;
  const bool off_ok =
      (cfg0 & (AUDCODEC_PLL_CFG0_EN_IARY | AUDCODEC_PLL_CFG0_EN_VCO |
               AUDCODEC_PLL_CFG0_EN_ANA)) == 0 &&
      (hwp_audcodec->PLL_CFG2 & AUDCODEC_PLL_CFG2_EN_DIG) == 0 &&
      (hwp_audcodec->PLL_CFG3 & AUDCODEC_PLL_CFG3_EN_SDM) == 0 &&
      (hwp_audcodec->PLL_CFG4 & AUDCODEC_PLL_CFG4_EN_CLK_DIG) == 0;
  rt_kprintf("[micband] audio PLL OFF %s cfg0=0x%08x (bandgap/refgen kept)\n",
             off_ok ? "ok" : "READBACK-FAIL", (unsigned)cfg0);
}

void micband_sf32_audio_pll_keep(bool keep_on) {
  g_audpll_keep_on = keep_on;
  if (g_audio.running) micband_audio_pll_apply();
}
/* 曾因单声道录音只用 ADC_CH0 而关闭 ADC2. 默认保留
 * HAL 设置. 显式关断只处理 ADC2 调制器和时钟, 不改 MICBIAS/bandgap. */
static bool g_adc2_keep_on = true;    /* 同上,连坐恢复,单独重验另择日 */

static void micband_audio_adc2_apply(void) {
  if (g_adc2_keep_on) {
    /* 保持=零触碰(同 PLL,START 后不再动任何模拟位) */
    return;
  }
  hwp_audcodec->ADC2_CFG2 &= ~AUDCODEC_ADC2_CFG2_EN;
  hwp_audcodec->PLL_CFG6 &= ~(1u << AUDCODEC_PLL_CFG6_EN_CLK_ADC2_Pos);
  const bool off_ok =
      (hwp_audcodec->ADC2_CFG2 & AUDCODEC_ADC2_CFG2_EN) == 0 &&
      (hwp_audcodec->PLL_CFG6 & (1u << AUDCODEC_PLL_CFG6_EN_CLK_ADC2_Pos)) == 0;
  rt_kprintf("[micband] audio ADC2 OFF %s (mono chain, ch0 only)\n",
             off_ok ? "ok" : "READBACK-FAIL");
}

void micband_sf32_audio_adc2_keep(bool keep_on) {
  g_adc2_keep_on = keep_on;
  if (g_audio.running) micband_audio_adc2_apply();
}
#else
/* v2 走 PDM 路径,不经 audcodec PLL/ADC2,开关无对象 */
void micband_sf32_audio_pll_keep(bool keep_on) { (void)keep_on; }
void micband_sf32_audio_adc2_keep(bool keep_on) { (void)keep_on; }
#endif /* MICBAND_HW_V2 */

/* 方案B DVFS(分析,对抗核验 CONFIRMED -1.5~3.5mA):静默稳态
 * 96MHz+S0 电压档(1.1V/1.25V),活跃回 240MHz+S1(1.2V/1.35V)。
 * HAL_RCC_HCPU_ConfigHCLK 按频率自动落档并调压(降压先切 HRC48,升频先升压,
 * 250µs BUCK 稳压,bf0_hal_rcc.c:2537-2663)。外设免疫逐项核验过:UART 波特率
 * 基准/SPI1/PWM=固定 48M,16k 采样钟=XTAL48/3000,SysTick=固定 800kHz,
 * PSRAM/NOR=DLL2 独立——音频零断流窗,时间戳无红线(纠错)。受牵连仅
 * LCDC(低频时刷屏慢 2.5 倍,软件分频不断流、可完成,无深 WFI 的 DMA 冻死
 * 机理)与 ATIM1 VCOM(62.5→25Hz,MIP 面板允许)。
 * VAD1 命中后由主循环请求升频. 禁用 DVFS 只拦截新的降频请求,
 * 已在低频时需等下一次升频请求才会切回 240MHz. */
static volatile bool g_dvfs_allowed = true;
static volatile bool g_dvfs_is_low = false;

void micband_sf32_dvfs_request(bool low) {
  if (low && !g_dvfs_allowed) return;
  if (low == g_dvfs_is_low) return;
  const HAL_StatusTypeDef ret = HAL_RCC_HCPU_ConfigHCLK(low ? 96 : 240);
  if (ret == HAL_OK) {
    g_dvfs_is_low = low;
    rt_kprintf("[micband] dvfs -> %s\n", low ? "96MHz/S0" : "240MHz/S1");
  } else {
    /* 切换失败保持原态;高频请求失败要喊(编码预算风险),低频失败无所谓 */
    if (!low) rt_kprintf("[micband] dvfs UP FAILED ret=%d\n", (int)ret);
  }
}

bool micband_sf32_dvfs_is_low(void) { return g_dvfs_is_low; }

void micband_sf32_dvfs_enable(bool enabled) {
  /* 不在本线程直调 ConfigHCLK(mbctl 走 tshell/BLE 栈线程,
   * 避免与 main 档位机并发切时钟)。只改允许位,
   * 由主循环的 listen_tier_tick 统一请求频率. */
  g_dvfs_allowed = enabled;
  rt_kprintf("[micband] dvfs %s\n", enabled ? "enabled" : "disabled (pinned 240MHz)");
}

/* 嗅探暂停/恢复(占空聆听):轻量路径只 STOP/START 流,线程与设备
 * 句柄保持(micband_sf32_audio_stop 会销毁线程,不可用于秒级循环)。
 * 两板恢复采集时均丢弃 2 帧瞬态. V1 还会应用 PLL 和 ADC2 策略. */
static bool audio_pause_locked(void) {
  return g_audio.running && micband_audio_stop_streams();
}

static bool audio_resume_locked(void) {
  if (!g_audio.running) return false;
  g_audio.discard_frames = 2;
#ifdef MICBAND_HW_V2
  if (g_audio.prc_device &&
      rt_device_control(g_audio.prc_device, AUDIO_CTL_START, &g_audio.prc_stream) != RT_EOK) {
    rt_kprintf("[micband] sniff resume: pdm START failed\n");
    return false;
  }
#else
  if (g_audio.codec_device &&
      rt_device_control(g_audio.codec_device, AUDIO_CTL_START, &g_audio.codec_stream) != RT_EOK) {
    rt_kprintf("[micband] sniff resume: codec START failed\n");
    return false;
  }
  if (!micband_sf32_capture_allowed()) return false;
  if (g_audio.prc_device &&
      rt_device_control(g_audio.prc_device, AUDIO_CTL_START, &g_audio.prc_stream) != RT_EOK) {
    rt_kprintf("[micband] sniff resume: prc START failed\n");
    return false;
  }
  micband_audio_pll_apply();  /* 默认保留 START 后的 PLL 配置. */
  micband_audio_adc2_apply(); /* ADC2 同样默认保留. */
#endif
  return true;
}

/* SD 电源轨控制:只负责电源轨,封段/停传输由 app 层先做。
 * off:四线置模拟(防 IO 经保护二极管反向供电)+ LDO3 断。
 * on:恢复轨与 pinmux,但不保证文件系统可用;调试结束请重启设备(长按 6s)。 */
void micband_sf32_storage_rail(bool on) {
  if (!on) {
    HAL_PIN_Set_Analog(PAD_PA24, 1);
    HAL_PIN_Set_Analog(PAD_PA25, 1);
    HAL_PIN_Set_Analog(PAD_PA28, 1);
    HAL_PIN_Set_Analog(PAD_PA29, 1);
    HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, false, true);
    rt_kprintf("[micband] SD rail OFF (measure mode; reboot to restore FS)\n");
    return;
  }
  HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, true, true);
  HAL_Delay_us(20000);
  HAL_PIN_Set(PAD_PA24, SPI1_DIO, PIN_PULLUP, 1);
  HAL_PIN_Set(PAD_PA25, SPI1_DI, PIN_PULLUP, 1);
  HAL_PIN_Set(PAD_PA28, SPI1_CLK, PIN_NOPULL, 1);
  HAL_PIN_Set(PAD_PA29, SPI1_CS, PIN_PULLUP, 1);
  rt_kprintf("[micband] SD rail ON (FS state undefined; reboot to remount)\n");
}

static bool audio_start_locked(uint32_t sample_rate,
                              uint8_t channels,
                              MicbandSf32PcmCallback on_pcm,
                              void *user) {
  if (g_audio.running) return true;
  if (!on_pcm || channels != 1 || g_audio.thread_alive) return false;
  if (g_audio.ready && !micband_audio_cleanup()) return false;

#ifdef MICBAND_HW_V2
  /* v2 采集链:pdm1 单设备(无 codec/prc 两级)。复用 g_audio.prc_device 槽位
   * 存放 pdm 设备,codec_device 恒 NULL——micband_audio_cleanup 对 NULL 成员
   * 本就逐一判空,停止/关闭路径零改动。读取泵(micband_audio_thread)与
   * rx_indicate 同样原样复用:rt-audio 录音管道的 rt_device_read 语义一致。 */
  rt_device_t pdm_dev = rt_device_find(MICBAND_AUDIO_PDM_DEVICE_NAME);
  if (!pdm_dev) {
    LOG_E("audio device missing pdm1");
    return false;
  }

  rt_sem_t ready = rt_sem_create("mbaud", 0, RT_IPC_FLAG_FIFO);
  if (!ready) {
    LOG_E("audio semaphore create failed");
    return false;
  }

  g_audio.prc_device = pdm_dev;
  g_audio.codec_device = RT_NULL;
  g_audio.ready = ready;
  g_audio.on_pcm = on_pcm;
  g_audio.user = user;

  if (rt_device_open(pdm_dev, RT_DEVICE_FLAG_RDONLY) != RT_EOK) {
    LOG_E("pdm open failed");
    g_audio.prc_device = RT_NULL;
    micband_audio_cleanup();
    return false;
  }

  rt_device_set_rx_indicate(pdm_dev, micband_audio_rx_indicate);

  struct rt_audio_caps caps;
  memset(&caps, 0, sizeof(caps));
  caps.main_type = AUDIO_TYPE_INPUT;
  caps.sub_type = AUDIO_DSP_PARAM;
  caps.udata.config.channels = channels; /* 1 → 驱动内部选 PDM_CHANNEL_LEFT_ONLY(主麦) */
  caps.udata.config.samplerate = sample_rate;
  caps.udata.config.samplefmt = 16;
  if (rt_device_control(pdm_dev, AUDIO_CTL_CONFIGURE, &caps) != RT_EOK) {
    LOG_E("pdm configure failed rate=%u channels=%u", sample_rate, channels);
    micband_audio_cleanup();
    return false;
  }

  /* 增益须在 START 前设置(HAL_PDM_Set_Gain 直接写寄存器,配置完即生效) */
  rt_device_control(pdm_dev, AUDIO_CTL_SETVOLUME,
                    (void *)(intptr_t)MICBAND_MIC_PDM_GAIN_DB);
  LOG_I("mic pdm gain: %ddB", MICBAND_MIC_PDM_GAIN_DB);

#ifdef PKG_USING_WEBRTC
  micband_audio_ans_setup(); // 失败自动降级裸录,不阻断启动
#endif

  g_audio.running = true;
  g_audio.thread = rt_thread_create("mbaudio",
                                    micband_audio_thread,
                                    RT_NULL,
                                    MICBAND_AUDIO_THREAD_STACK,
                                    MICBAND_AUDIO_THREAD_PRIORITY,
                                    MICBAND_AUDIO_THREAD_TICK);
  if (!g_audio.thread) {
    LOG_E("audio thread create failed");
    g_audio.running = false;
    micband_audio_cleanup();
    return false;
  }
  if (!micband_audio_launch()) {
    micband_audio_cleanup();
    return false;
  }

  g_audio.prc_stream = AUDIO_STREAM_RECORD;
  g_audio.codec_stream = 0;
  if (!micband_sf32_capture_allowed() ||
      rt_device_control(pdm_dev, AUDIO_CTL_START, &g_audio.prc_stream) != RT_EOK) {
    LOG_E("pdm start failed");
    g_audio.running = false;
    micband_audio_cleanup();
    return false;
  }

  LOG_I("audio started (pdm1 left/main mic) rate=%u channels=%u", sample_rate, channels);
  return true;
#else
  rt_device_t prc_dev = rt_device_find(MICBAND_AUDIO_PRC_DEVICE_NAME);
  rt_device_t codec_dev = rt_device_find(MICBAND_AUDIO_CODEC_DEVICE_NAME);
  if (!prc_dev || !codec_dev) {
    LOG_E("audio devices missing prc=%p codec=%p", prc_dev, codec_dev);
    return false;
  }

  rt_sem_t ready = rt_sem_create("mbaud", 0, RT_IPC_FLAG_FIFO);
  if (!ready) {
    LOG_E("audio semaphore create failed");
    return false;
  }

  g_audio.prc_device = prc_dev;
  g_audio.codec_device = codec_dev;
  g_audio.ready = ready;
  g_audio.on_pcm = on_pcm;
  g_audio.user = user;

  if (rt_device_open(prc_dev, RT_DEVICE_FLAG_RDWR) != RT_EOK) {
    LOG_E("audprc open failed");
    g_audio.prc_device = RT_NULL;
    g_audio.codec_device = RT_NULL;
    micband_audio_cleanup();
    return false;
  }

  if (rt_device_open(codec_dev, RT_DEVICE_FLAG_WRONLY) != RT_EOK) {
    LOG_E("audcodec open failed");
    g_audio.codec_device = RT_NULL;
    micband_audio_cleanup();
    return false;
  }

  rt_device_set_rx_indicate(prc_dev, micband_audio_rx_indicate);

  // 增益覆写须在 AUDIO_CTL_START(codec ADC 通路启动读 get_mic_volume)之前
  g_adc_volume = MICBAND_MIC_CODEC_GAIN_DB;
  LOG_I("mic codec gain override: %ddB", MICBAND_MIC_CODEC_GAIN_DB);

  rt_device_control(codec_dev, AUDIO_CTL_SETINPUT, (void *)AUDPRC_RX_FROM_CODEC);

  struct rt_audio_caps caps;
  memset(&caps, 0, sizeof(caps));
  caps.main_type = AUDIO_TYPE_INPUT;
  caps.sub_type = (1 << HAL_AUDCODEC_ADC_CH0);
  caps.udata.config.channels = channels;
  caps.udata.config.samplerate = sample_rate;
  caps.udata.config.samplefmt = 16;

  if (rt_device_control(codec_dev, AUDIO_CTL_CONFIGURE, &caps) != RT_EOK) {
    LOG_E("audcodec configure failed rate=%u channels=%u", sample_rate, channels);
    micband_audio_cleanup();
    return false;
  }

  rt_device_control(prc_dev, AUDIO_CTL_SETINPUT, (void *)AUDPRC_RX_FROM_CODEC);
  memset(&caps, 0, sizeof(caps));
  caps.main_type = AUDIO_TYPE_INPUT;
  // 原写法 HAL_AUDPRC_RX_CH0 - HAL_AUDPRC_RX_CH0 恒为 0;改为显式 0 保留行为.
  // 此 sub_type=0 是验证过的可用值,与上面 ADC 的 (1<<CH) 位掩码形式不同;
  // 不直接改成位掩码,避免破坏可用配置。
  caps.sub_type = 0;
  caps.udata.config.channels = channels;
  caps.udata.config.samplerate = sample_rate;
  caps.udata.config.samplefmt = 16;

  if (rt_device_control(prc_dev, AUDIO_CTL_CONFIGURE, &caps) != RT_EOK) {
    LOG_E("audprc configure failed rate=%u channels=%u", sample_rate, channels);
    micband_audio_cleanup();
    return false;
  }

#ifdef PKG_USING_WEBRTC
  micband_audio_ans_setup(); // 失败自动降级裸录,不阻断启动
#endif

  g_audio.running = true;
  g_audio.thread = rt_thread_create("mbaudio",
                                    micband_audio_thread,
                                    RT_NULL,
                                    MICBAND_AUDIO_THREAD_STACK,
                                    MICBAND_AUDIO_THREAD_PRIORITY,
                                    MICBAND_AUDIO_THREAD_TICK);
  if (!g_audio.thread) {
    LOG_E("audio thread create failed");
    g_audio.running = false;
    micband_audio_cleanup();
    return false;
  }
  if (!micband_audio_launch()) {
    micband_audio_cleanup();
    return false;
  }

  g_audio.codec_stream = AUDIO_STREAM_RECORD | ((1 << HAL_AUDCODEC_ADC_CH0) << 8);
  g_audio.prc_stream = AUDIO_STREAM_RECORD | ((1 << HAL_AUDPRC_RX_CH0) << 8);
  if (!micband_sf32_capture_allowed() ||
      rt_device_control(codec_dev, AUDIO_CTL_START, &g_audio.codec_stream) != RT_EOK) {
    LOG_E("audcodec start failed");
    g_audio.running = false;
    micband_audio_cleanup();
    return false;
  }
  // 撤销 ADC1_CFG1.GC 模拟覆写(0x6 会整段静音,见文件头注释)
  if (!micband_sf32_capture_allowed() ||
      rt_device_control(prc_dev, AUDIO_CTL_START, &g_audio.prc_stream) != RT_EOK) {
    LOG_E("audprc start failed");
    g_audio.running = false;
    micband_audio_cleanup();
    return false;
  }

  /* 默认保持 HAL 配置. 仅关断调试会在 START 后写寄存器. */
  micband_audio_pll_apply();
  micband_audio_adc2_apply();

  LOG_I("audio started rate=%u channels=%u", sample_rate, channels);
  return true;
#endif /* MICBAND_HW_V2 */
}

/* Serialize the recorder, power key, sleep, OTA, storage and sniff paths.
 * Neither the reader nor its callback takes this lock. */
static bool audio_lock(void) {
  return g_audio_lock && rt_mutex_take(g_audio_lock, rt_tick_from_millisecond(600)) == RT_EOK;
}

bool micband_sf32_audio_start(uint32_t sample_rate, uint8_t channels,
                              MicbandSf32PcmCallback on_pcm, void *user) {
  if (!audio_lock()) return false;
  bool ok = micband_sf32_capture_allowed() &&
            audio_start_locked(sample_rate, channels, on_pcm, user);
  // Revocation can arrive inside the final START while stop waits on us.
  if (ok && !micband_sf32_capture_allowed()) {
    g_audio.running = false;
    micband_audio_cleanup();
    ok = false;
  }
  rt_mutex_release(g_audio_lock);
  return ok;
}

bool micband_sf32_audio_pause(void) {
  if (!audio_lock()) return false;
  const bool ok = audio_pause_locked();
  rt_mutex_release(g_audio_lock);
  return ok;
}

bool micband_sf32_audio_resume(void) {
  if (!audio_lock()) return false;
  bool ok = micband_sf32_capture_allowed() && audio_resume_locked();
  // On V1 the codec may already be running when the second START is vetoed.
  if (g_audio.running && !micband_sf32_capture_allowed()) {
    g_audio.running = false;
    micband_audio_cleanup();
    ok = false;
  }
  rt_mutex_release(g_audio_lock);
  return ok;
}

bool micband_sf32_audio_stop(void) {
  if (!audio_lock()) return !g_audio_lock && !g_audio.running && !g_audio.ready;
  bool ok = true;
  if (g_audio.prc_device || g_audio.codec_device || g_audio.ready) {
    g_audio.running = false;
    ok = micband_audio_cleanup();
    if (ok) LOG_I("audio stopped");
    else LOG_E("audio shutdown incomplete");
  }
  rt_mutex_release(g_audio_lock);
  return ok;
}

bool micband_sf32_power_read_battery(MicbandSf32BatteryStatus *status) {
  if (!status) return false;
  memset(status, 0, sizeof(*status));

  if (!g_battery_adc) {
    g_battery_adc = (rt_adc_device_t)rt_device_find(MICBAND_BATTERY_ADC_DEVICE_NAME);
    if (!g_battery_adc) {
      LOG_W("battery adc device %s not found", MICBAND_BATTERY_ADC_DEVICE_NAME);
      return false;
    }
  }

  if (rt_adc_enable(g_battery_adc, MICBAND_BATTERY_ADC_CHANNEL) != RT_EOK) {
    LOG_W("battery adc channel %d enable failed", MICBAND_BATTERY_ADC_CHANNEL);
    return false;
  }

  /* 中值滤波:单发采样会吃到 BLE 发包/录音的瞬态压降,App 侧
   * 百分比跟着抖。三连采取中值,读取本身微秒级,代价可忽略。 */
  rt_uint32_t samples[3];
  for (int i = 0; i < 3; ++i) samples[i] = rt_adc_read(g_battery_adc, MICBAND_BATTERY_ADC_CHANNEL);
  if (samples[0] > samples[1]) { const rt_uint32_t t = samples[0]; samples[0] = samples[1]; samples[1] = t; }
  if (samples[1] > samples[2]) { const rt_uint32_t t = samples[1]; samples[1] = samples[2]; samples[2] = t; }
  if (samples[0] > samples[1]) { const rt_uint32_t t = samples[0]; samples[0] = samples[1]; samples[1] = t; }
  const rt_uint32_t raw = samples[1];
  if (raw == 0) {
    LOG_W("battery adc read returned zero");
    return false;
  }

  const uint32_t sample_mv = raw >= 10000 ? (raw + 5) / 10 : raw;
  uint32_t millivolt = sample_mv;
#if defined(SF32LB52X)
  if (MICBAND_BATTERY_ADC_CHANNEL == 7 && sample_mv < 2600) {
    millivolt = (sample_mv * MICBAND_BATTERY_VBAT_FACTOR_X100 + 50) / 100;
  }
#endif
  if (millivolt < 2500 || millivolt > 4600) {
    LOG_W("battery voltage out of range raw=%lu sample_mv=%lu vbat_mv=%lu",
          (unsigned long)raw,
          (unsigned long)sample_mv,
          (unsigned long)millivolt);
    return false;
  }

  status->available = true;
  status->millivolt = (uint16_t)millivolt;
  status->charging = micband_sf32_power_vbus_present();
  /* 充电补偿:充电电流把端电压抬高,直接查表百分比虚胖、拔线掉
   * 一截。按硬件充电阶段扣除估计值再换算;millivolt 字段保留原始读数供诊断。 */
  const uint16_t comp = status->charging ? micband_sf32_power_charge_comp_mv() : 0;
  const uint16_t pct_mv = millivolt > comp ? (uint16_t)(millivolt - comp) : (uint16_t)millivolt;
  status->percent = battery_percent_from_mv(pct_mv);
  if (status->charging && micband_sf32_power_charge_full()) status->percent = 100;
  /* 多处读取电量共用日志节流. 百分比变化或距上次日志满 60s 时打印. */
  {
    static uint8_t s_last_logged_pct = 0xFF;
    static uint32_t s_last_log_ms = 0;
    const uint32_t log_now = micband_sf32_millis();
    if (status->percent != s_last_logged_pct ||
        log_now - s_last_log_ms >= 60u * 1000u) {
      s_last_logged_pct = status->percent;
      s_last_log_ms = log_now;
      LOG_I("battery adc raw=%lu sample_mv=%lu vbat_mv=%u percent=%u",
            (unsigned long)raw,
            (unsigned long)sample_mv,
            status->millivolt,
            status->percent);
    }
  }
  return true;
}

/*
 * 空闲节流:
 * 按连接/充电/广播状态自适应调整 main 循环等待时间,避免空闲时 50Hz 轮询。
 * 保持 RT_TICK_PER_SECOND=1000:BLE 发包间隔使用 rt_tick_from_millisecond
 * (MICBAND_BLE_NOTIFY_SPACING_MS=2),降低节拍会显著影响 BLE 吞吐;显示与互斥等待
 * 也依赖毫秒转 tick。省电通过减少主循环唤醒实现,而不是降低时基精度。
 *
 * 策略(只在确实无事时拉长):
 *   已连接 / 有在途传输请求 → 20ms
 *   插着电 → 50ms (刷屏显电量、运行充电诊断)
 *   未连接(广播/等待中) → 100ms
 *   彻底空闲(未连接、未插电) → 200ms
 * 且不超过 request_background_work 登记的下一次唤醒时刻。
 *
 * 录音不受影响:采集在自己的线程 + g_pcm_sem 驱动,不靠本循环;电源键是 GPIO 中断;
 * BLE 事件进 mailbox,最坏延迟一个空闲周期。
 */
#define MICBAND_IDLE_MS_ACTIVE 20u
#define MICBAND_IDLE_MS_CHARGING 50u
#define MICBAND_IDLE_MS_DISCONNECTED 100u
#define MICBAND_IDLE_MS_DEEP 200u

static volatile uint32_t g_bg_work_due_ms = 0;

void micband_sf32_power_request_background_work(uint32_t wake_after_ms) {
  /* 登记"最晚何时必须再跑一轮",供 enter_idle 收敛睡眠长度。 */
  if (wake_after_ms == 0) {
    g_bg_work_due_ms = 0;
    return;
  }
  const uint32_t now = rt_tick_get_millisecond();
  const uint32_t due = now + wake_after_ms;
  g_bg_work_due_ms = (due == 0) ? 1 : due; /* 0 作哨兵,避开回绕巧合 */
}

void micband_sf32_power_enter_idle(void) {
  uint32_t idle_ms;
  if (micband_sf32_ble_is_connected() || g_transfer_pending_hint) {
    idle_ms = MICBAND_IDLE_MS_ACTIVE;
  } else if (micband_sf32_power_vbus_present()) {
    idle_ms = MICBAND_IDLE_MS_CHARGING;
  } else if (g_ble.power_on) {
    idle_ms = MICBAND_IDLE_MS_DISCONNECTED;
  } else {
    idle_ms = MICBAND_IDLE_MS_DEEP;
  }

  /* 不越过后台工作的到期时刻(无符号差防 millis 回绕) */
  const uint32_t due = g_bg_work_due_ms;
  if (due != 0) {
    const uint32_t now = rt_tick_get_millisecond();
    const int32_t remain = (int32_t)(due - now);
    if (remain <= 0) {
      idle_ms = MICBAND_IDLE_MS_ACTIVE;
    } else if ((uint32_t)remain < idle_ms) {
      idle_ms = (uint32_t)remain;
    }
  }

  rt_thread_mdelay((rt_int32_t)idle_ms);
}

/** 由 app 层在"有在途传输意图"时置位,使空闲不被拉长(见 enter_idle 策略表)。 */
void micband_sf32_power_set_transfer_pending(bool pending) {
  g_transfer_pending_hint = pending;
}

/*
 * 进 hibernate 前关屏:
 * EnterHibernate 会降 VBAT_LDO 并关 PERI_LDO2_3V3,但背光若挂在另一路
 * 或由面板自身寄存器控制,可能持续耗电。display_start 可能已在低电开机门之前
 * 点亮屏幕,因此休眠前显式关闭显示与背光。
 */
bool micband_sf32_display_prepare_ota(uint32_t timeout_ms) {
  const uint32_t started = rt_tick_get_millisecond();
  if (!g_display.running || !g_display.mutex) return true;
  do {
    if (rt_mutex_take(g_display.mutex, rt_tick_from_millisecond(20)) == RT_EOK) {
      g_display.ota_paused = true;
      const bool busy = g_display.frame_in_progress;
      rt_mutex_release(g_display.mutex);
      if (!busy) return true;
    }
    rt_thread_mdelay(10);
  } while ((uint32_t)(rt_tick_get_millisecond() - started) < timeout_ms &&
           micband_ota_session_active());
  micband_sf32_display_resume_after_ota();
  return false;
}

void micband_sf32_display_resume_after_ota(void) {
  if (g_display.mutex &&
      rt_mutex_take(g_display.mutex, RT_WAITING_FOREVER) == RT_EOK) {
    g_display.ota_paused = false;
    rt_mutex_release(g_display.mutex);
    micband_sf32_display_kick();
  }
}

void micband_sf32_display_power_off(void) {
#ifdef MICBAND_HW_V2
  /* 墨水屏:深睡命令 + 引脚置模拟(内部幂等,未初始化时早退)。断电保像,
   * 关机画面即最后一帧——无背光可关。 */
  micband_sf32_epd_power_off();
#else
  if (!g_display.lcd) return;
  uint8_t brightness = 0;
  rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_SET_BRIGHTNESS, &brightness);
  rt_device_control(g_display.lcd, RTGRAPHIC_CTRL_POWEROFF, RT_NULL);
#endif
}

/*
 * 关电池 ADC 通道(伪关机功耗)。
 *
 * micband_sf32_power_read_battery 每次读都 rt_adc_enable,而全固件**从来没有
 * 对应的 rt_adc_disable** —— 通道就这样一直使能着进 hibernate。ADC/参考源在使能态
 * 是持续偏置电流,属于"伪关机"里可以直接省掉的一路漏电。
 * 只在睡前关(不在每次读后关):避免频繁 enable/disable 引入首读settling 误差。
 */
void micband_sf32_power_release_battery_adc(void) {
  if (!g_battery_adc) return;
  rt_adc_disable(g_battery_adc, MICBAND_BATTERY_ADC_CHANNEL);
}

/* Scheduled sleep uses a single 1Hz WUT to the final wake time. There are no
 * intermediate RTC boots to confuse with a physical key or trip bootguard. */
/* Only the app loop changes this state. Do not rewrite it for every file ACK.
 * Two slots keep the previous verified zone if a power cut interrupts a write. */
static MicbandPhoneZone g_phone_zone = MICBAND_ZONE_UNKNOWN;
static uint32_t g_zone_generation;
static bool g_zone_dirty;

const MicbandPhoneZone *micband_sf32_phone_zone(void) {
  return &g_phone_zone;
}

static bool micband_zone_read(const char *path, MicbandZoneRecord *record) {
  const int fd = open(path, O_RDONLY | O_BINARY, 0);
  if (fd < 0) return false;
  const int n = read(fd, record, sizeof(*record));
  return close(fd) == 0 && n == (int)sizeof(*record) && micband_zone_record_valid(record);
}

static void micband_zone_restore(void) {
  MicbandZoneRecord a, b;
  const bool have_a = micband_zone_read(MICBAND_ZONE_SLOT_A, &a);
  const bool have_b = micband_zone_read(MICBAND_ZONE_SLOT_B, &b);
  if (!have_a && !have_b) return;
  const MicbandZoneRecord *latest = !have_b ||
      (have_a && micband_night_generation_after(a.generation, b.generation)) ? &a : &b;
  g_phone_zone = latest->zone;
  g_zone_generation = latest->generation;
  g_zone_dirty = false;
}

void micband_sf32_sync_phone_zone(const MicbandPhoneZone *zone) {
  if (!g_zone_dirty && memcmp(zone, &g_phone_zone, sizeof(*zone)) == 0) return;
  g_phone_zone = *zone;
  g_zone_dirty = true;
  MicbandZoneRecord record;
  record.magic = MICBAND_ZONE_MAGIC;
  record.generation = g_zone_generation == UINT32_MAX ? 2u : g_zone_generation + 1u;
  record.zone = *zone;
  record.crc32 = micband_night_config_crc32(&record, offsetof(MicbandZoneRecord, crc32));
  const char *path = (record.generation & 1u) ? MICBAND_ZONE_SLOT_A : MICBAND_ZONE_SLOT_B;
  const int fd = open(path, O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0644);
  if (fd >= 0) {
    const int n = write(fd, &record, sizeof(record));
    const bool synced = n == (int)sizeof(record) && fsync(fd) == 0;
    MicbandZoneRecord check;
    if (close(fd) == 0 && synced && micband_zone_read(path, &check) &&
        memcmp(&record, &check, sizeof(check)) == 0) {
      g_zone_generation = record.generation;
      g_zone_dirty = false;
    }
  }
  rt_kprintf("[micband] local offset=%d min next_at=%lu next=%d min saved=%d\n",
             (int)zone->offset_min, (unsigned long)zone->transition_s,
             (int)zone->next_min, g_zone_dirty ? 0 : 1);
}

static MicbandNightWakeRecord g_night_wake_record;
static uint64_t g_night_pending_deadline_ms;
static bool g_night_resume_uncertain;

#ifdef MICBAND_HW_V2
/* .plugpoll 记录下次充电复查时刻, 匹配且未插电时回睡.
 * .nightwake 记录定时关机窗口的截止时间, 提前启动时保持开机.
 * 两种记录独立读取, 避免将定时唤醒误判为插电轮询. */
#define MICBAND_V2_PLUG_POLL_MARKER_PATH "/micband/.plugpoll"
#define MICBAND_V2_PLUG_POLL_MARKER_SLACK_S 90

bool micband_sf32_power_v2_plug_poll_marker_store(uint32_t wake_after_ms) {
  if (!micband_sf32_storage_mount("/micband")) {
    rt_kprintf("[micband] plug-poll marker: storage unavailable, not armed\n");
    return false;
  }

  /* 不让上一次成功写入的 marker 污染这次失败的武装。 */
  if (wake_after_ms == 0) {
    unlink(MICBAND_V2_PLUG_POLL_MARKER_PATH);
    rt_kprintf("[micband] plug-poll marker: zero wake interval, not armed\n");
    return false;
  }
  if (wake_after_ms > MICBAND_REWAKE_MAX_MS) {
    rt_kprintf("[micband] plug-poll marker: wake %lums clamped to %lums\n",
               (unsigned long)wake_after_ms,
               (unsigned long)MICBAND_REWAKE_MAX_MS);
    wake_after_ms = MICBAND_REWAKE_MAX_MS;
  }

  const uint64_t epoch_ms = micband_sf32_clock_epoch_ms();
  if (epoch_ms < MICBAND_NIGHT_CLOCK_SANITY_MS) {
    unlink(MICBAND_V2_PLUG_POLL_MARKER_PATH);
    rt_kprintf("[micband] plug-poll marker: clock invalid, not armed\n");
    return false;
  }
  const uint32_t expected_s =
      (uint32_t)((epoch_ms + (uint64_t)wake_after_ms) / 1000u);

  const int fd = open(MICBAND_V2_PLUG_POLL_MARKER_PATH,
                      O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0644);
  if (fd < 0) {
    rt_kprintf("[micband] plug-poll marker: store open failed\n");
    return false;
  }
  const int n = write(fd, &expected_s, sizeof(expected_s));
  const bool synced = n == (int)sizeof(expected_s) && fsync(fd) == 0;
  close(fd);
  if (!synced) {
    unlink(MICBAND_V2_PLUG_POLL_MARKER_PATH);
    rt_kprintf("[micband] plug-poll marker: store write/sync failed\n");
    return false;
  }
  rt_kprintf("[micband] plug-poll marker: armed +%lums expected=%lu\n",
             (unsigned long)wake_after_ms,
             (unsigned long)expected_s);
  return true;
}

MicbandV2PlugPollMarkerResult micband_sf32_power_v2_plug_poll_marker_consume(
    int64_t *wake_delta_s) {
  if (wake_delta_s) *wake_delta_s = 0;
  if (!micband_sf32_storage_mount("/micband")) {
    return MICBAND_V2_PLUG_POLL_MARKER_IO_ERROR;
  }
  if (access(MICBAND_V2_PLUG_POLL_MARKER_PATH, F_OK) != 0) {
    return MICBAND_V2_PLUG_POLL_MARKER_MISSING;
  }

  uint32_t expected_s = 0;
  const int fd = open(MICBAND_V2_PLUG_POLL_MARKER_PATH, O_RDONLY | O_BINARY, 0);
  if (fd < 0) {
    /* 文件可见却打不开属于 IO 异常；仍尝试删除，避免陈 marker 反复绑架启动。 */
    unlink(MICBAND_V2_PLUG_POLL_MARKER_PATH);
    return MICBAND_V2_PLUG_POLL_MARKER_IO_ERROR;
  }
  const int n = read(fd, &expected_s, sizeof(expected_s));
  close(fd);
  const bool removed = unlink(MICBAND_V2_PLUG_POLL_MARKER_PATH) == 0;
  if (!removed) return MICBAND_V2_PLUG_POLL_MARKER_IO_ERROR;
  if (n != (int)sizeof(expected_s) || expected_s == 0) {
    return MICBAND_V2_PLUG_POLL_MARKER_INVALID;
  }

  const uint64_t epoch_ms = micband_sf32_clock_epoch_ms();
  if (epoch_ms < MICBAND_NIGHT_CLOCK_SANITY_MS) {
    return MICBAND_V2_PLUG_POLL_MARKER_CLOCK_INVALID;
  }
  const int64_t delta_s = (int64_t)(epoch_ms / 1000u) - (int64_t)expected_s;
  if (wake_delta_s) *wake_delta_s = delta_s;
  if (delta_s < -MICBAND_V2_PLUG_POLL_MARKER_SLACK_S ||
      delta_s > MICBAND_V2_PLUG_POLL_MARKER_SLACK_S) {
    return MICBAND_V2_PLUG_POLL_MARKER_OFF_SCHEDULE;
  }
  return MICBAND_V2_PLUG_POLL_MARKER_MATCH;
}
#endif /* MICBAND_HW_V2 */

static bool micband_night_wake_read(MicbandNightWakeRecord *record) {
  if (!record) return false;
  memset(record, 0, sizeof(*record));
  const int fd = open(MICBAND_NIGHT_WAKE_PATH, O_RDONLY | O_BINARY, 0);
  if (fd < 0) return false;
  const int n = read(fd, record, sizeof(*record));
  const bool closed = close(fd) == 0;
  if (!closed || n != (int)sizeof(*record) || !micband_night_wake_valid(record)) {
    errno = EIO;
    return false;
  }
  return true;
}

static bool micband_night_wake_write(const MicbandNightWakeRecord *record) {
  const int fd = open(MICBAND_NIGHT_WAKE_PATH,
                      O_WRONLY | O_CREAT | O_TRUNC | O_BINARY, 0644);
  if (fd < 0) return false;
  const int n = write(fd, record, sizeof(*record));
  const bool synced = n == (int)sizeof(*record) && fsync(fd) == 0;
  const bool closed = close(fd) == 0;
  MicbandNightWakeRecord verified = {0};
  return synced && closed && micband_night_wake_read(&verified) &&
      memcmp(record, &verified, sizeof(verified)) == 0;
}

/* A cached phone time is not proof that it reached the always-on RTC. */
static bool micband_night_rtc_checked(uint64_t *epoch_ms) {
  uint64_t rtc_ms = 0;
  const uint64_t app_ms = micband_sf32_clock_epoch_ms();
  if (app_ms < MICBAND_NIGHT_CLOCK_SANITY_MS ||
      !micband_sf32_rtc_get_epoch_ms(&rtc_ms)) return false;
  const uint64_t difference = app_ms > rtc_ms ? app_ms - rtc_ms : rtc_ms - app_ms;
  if (difference > 5000u) return false;
  *epoch_ms = rtc_ms;
  return true;
}

bool micband_sf32_power_night_override(uint64_t epoch_ms,
                                     uint16_t start_minute, uint16_t end_minute) {
  if (epoch_ms < MICBAND_NIGHT_CLOCK_SANITY_MS) return false;
  if (g_night_resume_uncertain) {
    /* An unreadable intent cannot prove this was not a manual wake. Fail open
     * for this window only; later normal windows still follow the schedule. */
    micband_night_wake_build(&g_night_wake_record, (uint32_t)(epoch_ms / 1000u),
                            start_minute, end_minute);
    g_night_resume_uncertain = false;
    rt_kprintf("[micband] night: resume state unavailable, keep current window awake\n");
  }
  return micband_night_wake_matches(&g_night_wake_record,
      (uint32_t)(epoch_ms / 1000u), start_minute, end_minute);
}

bool micband_sf32_power_night_begin(uint16_t start_minute, uint16_t end_minute) {
  uint64_t rtc_ms = 0;
  const uint64_t app_ms = micband_sf32_clock_epoch_ms();
  g_night_pending_deadline_ms = 0;
  /* On failure keep this boot awake for this window; do not retry I/O every
   * second or stop recording without a durable recovery intent. */
  micband_night_wake_build(&g_night_wake_record, (uint32_t)(app_ms / 1000u),
                          start_minute, end_minute);
  MicbandNightWakeRecord prepared = {0};
  if (!micband_night_rtc_checked(&rtc_ms) ||
      !micband_night_wake_build(&prepared, (uint32_t)(rtc_ms / 1000u),
                                start_minute, end_minute) ||
      !micband_sf32_storage_mount("/micband") ||
      !micband_night_wake_write(&prepared)) {
    rt_kprintf("[micband] night: RTC/intent verification failed; keep awake\n");
    return false;
  }
  g_night_wake_record = prepared;
  g_night_pending_deadline_ms = (uint64_t)g_night_wake_record.end_epoch_s * 1000u;
  rt_kprintf("[micband] night: persisted wake epoch=%lu (single RTC timer)\n",
             (unsigned long)g_night_wake_record.end_epoch_s);
  return true;
}

bool micband_sf32_power_rewake_prepare(uint32_t requested_ms,
                                      uint32_t *remaining_ms,
                                      uint32_t *prepared_at_ms, bool *night) {
  if (!remaining_ms || !prepared_at_ms || !night) return false;
  *night = g_night_pending_deadline_ms != 0;
  *remaining_ms = requested_ms > MICBAND_REWAKE_MAX_MS
      ? MICBAND_REWAKE_MAX_MS : requested_ms;
  *prepared_at_ms = micband_sf32_millis();
  if (!*night) return true;
  uint64_t rtc_ms = 0;
  if (!micband_night_rtc_checked(&rtc_ms)) return false;
  *prepared_at_ms = micband_sf32_millis();
  if (rtc_ms >= g_night_pending_deadline_ms ||
      g_night_pending_deadline_ms - rtc_ms > 86400000u) return false;
  *remaining_ms = (uint32_t)(g_night_pending_deadline_ms - rtc_ms);
  return true;
}


void micband_sf32_power_night_gate(void) {
  rt_kprintf("[micband] boot pwron=%d wsr=0x%08x wer=0x%08x rtc cr=0x%08x isr=0x%08x wutr=0x%08x\n",
             (int)SystemPowerOnModeGet(), (unsigned)hwp_pmuc->WSR,
             (unsigned)hwp_pmuc->WER, (unsigned)hwp_rtc->CR,
             (unsigned)hwp_rtc->ISR, (unsigned)hwp_rtc->WUTR);

  memset(&g_night_wake_record, 0, sizeof(g_night_wake_record));
  g_night_pending_deadline_ms = 0;
  g_night_resume_uncertain = true;
  if (!micband_sf32_storage_mount("/micband")) return;
  micband_zone_restore();
  if (!micband_night_wake_read(&g_night_wake_record)) {
    g_night_resume_uncertain = errno != ENOENT && errno != -ENOENT;
    return;
  }
  g_night_resume_uncertain = false;
  const uint64_t epoch = micband_sf32_clock_epoch_ms();
  if (epoch < MICBAND_NIGHT_CLOCK_SANITY_MS) return;
  /* Do not destroy a valid intent using default settings after a transient
   * config read failure. The app tick checks the fully loaded current config. */
  if (micband_sf32_power_night_override(epoch,
      (uint16_t)g_night_wake_record.start_minute,
      (uint16_t)g_night_wake_record.end_minute)) {
    /* Boot flags may already be consumed. There is no relay timer any more:
     * any early full boot (key/external/reset/recovery) must remain usable. */
    rt_kprintf("[micband] night: early wake, stay on until epoch=%lu\n",
               (unsigned long)g_night_wake_record.end_epoch_s);
  } else if (epoch / 1000u >= g_night_wake_record.end_epoch_s) {
    rt_kprintf("[micband] night: target reached; normal boot\n");
    memset(&g_night_wake_record, 0, sizeof(g_night_wake_record));
    unlink(MICBAND_NIGHT_WAKE_PATH);
  }
}

/* ============ RTC WUT 裸武装 ============
 * HAL_RTC_SetWakeUpTimer 的 .text 可能被链接器丢弃,符号解析到芯片 ROM 版本;
 * 该版本返回 HAL_OK 却不写 CR/WUTR。这里绕开 HAL 直接写寄存器并回读验证。
 * WUCKSEL=1(亚秒 256Hz,PSCLR DivA=128),18 位 WUTR 上限 1024s
 * (与调用方钳位一致)。写后回读验证,失败时暴露错误。
 * irq_enable:关机路径 true(PMU 靠 RTC 中断线唤醒,随后立刻关中断休眠);
 * 醒态自检 false(避免使用行为不明的 ROM 版 IRQ handler)。 */
bool micband_sf32_rtc_wut_arm_raw(uint32_t ms, bool irq_enable) {
  uint64_t counts = ((uint64_t)ms * 256u) / 1000u;
  if (counts == 0) counts = 1;
  if (counts > RTC_WUTR_WUT) counts = RTC_WUTR_WUT;
  hwp_rtc->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
  uint32_t guard = 1000000u;
  while (!(hwp_rtc->ISR & RTC_ISR_WUTWF) && --guard) {
  }
  if (!guard) {
    if (!irq_enable) rt_kprintf("[micband] wut arm: WUTWF wait timeout\n");
    return false;
  }
  hwp_rtc->CR |= RTC_CR_WUCKSEL_Msk; /* 亚秒 256Hz */
  hwp_rtc->WUTR = (uint32_t)counts;
  hwp_rtc->ISR &= ~RTC_ISR_WUTF; /* 清残留标志,防武装即触发 */
  hwp_rtc->CR |= RTC_CR_WUTE | (irq_enable ? RTC_CR_WUTIE : 0u);
  const bool ok = (hwp_rtc->CR & RTC_CR_WUTE) != 0 &&
                  hwp_rtc->WUTR == (uint32_t)counts;
  if (!irq_enable) {
    rt_kprintf("[micband] wut arm raw: %lums=%lu counts %s (cr=0x%08x)\n",
               (unsigned long)ms, (unsigned long)counts,
               ok ? "OK" : "VERIFY-FAILED", (unsigned)hwp_rtc->CR);
  }
  return ok;
}

bool micband_sf32_rtc_wut_arm_seconds_raw(uint32_t seconds) {
  if (seconds == 0 || seconds > 86400u || seconds > RTC_WUTR_WUT) return false;
  hwp_rtc->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
  uint32_t guard = 1000000u;
  while (!(hwp_rtc->ISR & RTC_ISR_WUTWF) && --guard) {}
  if (!guard) return false;
  /* Prescaler B is the calendar's 1Hz clock (A=128, B=256 with LXT32).
   * Do not alter PSCLR or switch the PMU clock; charging timers stay SUBSEC. */
  hwp_rtc->CR &= ~RTC_CR_WUCKSEL_Msk;
  hwp_rtc->WUTR = seconds;
  hwp_rtc->ISR &= ~RTC_ISR_WUTF;
  hwp_rtc->CR |= RTC_CR_WUTE | RTC_CR_WUTIE;
  const uint32_t mask = RTC_CR_WUTE | RTC_CR_WUTIE | RTC_CR_WUCKSEL_Msk;
  return (hwp_rtc->CR & mask) == (RTC_CR_WUTE | RTC_CR_WUTIE) &&
         hwp_rtc->WUTR == seconds;
}

void micband_sf32_rtc_wut_disarm_raw(void) {
  hwp_rtc->CR &= ~(RTC_CR_WUTE | RTC_CR_WUTIE);
  hwp_rtc->ISR &= ~RTC_ISR_WUTF;
}

/* ============ RTC WUT 醒态自检(诊断) ============
 * mbctl {"type":"rtc_test","sec":N}:不休眠,直接武装 WUT N 秒,N+5 秒后
 * 自报寄存器。判读:
 *  武装后 CR.WUTE(bit10)=1;到点后 drv_rtc 中断回调会 Deactivate →
 *    检查时 WUTE=0 且报文 fired=1(经由 ISR.WUTF 曾置位推断)= 定时器+中断全通;
 *  检查时 WUTE 仍=1 且 ISR.WUTF=1 = 计数到点但 NVIC 没送达(中断链断);
 *  检查时 WUTE 仍=1 且 ISR.WUTF=0 = WUT 根本没在计数(时钟/分频断)。 */
static rt_timer_t g_rtc_test_timer;
static uint32_t g_rtc_test_cr_at_arm;

static void rtc_test_report(void *param) {
  (void)param;
  const bool fired = (hwp_rtc->ISR & RTC_ISR_WUTF) != 0;
  rt_kprintf("[micband] rtc_test report: %s cr=0x%08x (arm 时 0x%08x) "
             "isr=0x%08x wutr=0x%08x wer=0x%08x wsr=0x%08x\n",
             fired ? "FIRED" : "NOT-FIRED", (unsigned)hwp_rtc->CR,
             (unsigned)g_rtc_test_cr_at_arm, (unsigned)hwp_rtc->ISR,
             (unsigned)hwp_rtc->WUTR, (unsigned)hwp_pmuc->WER,
             (unsigned)hwp_pmuc->WSR);
  micband_sf32_rtc_wut_disarm_raw(); /* WUT 是周期定时器,测完拆掉 */
}

void micband_sf32_rtc_selftest(uint32_t sec) {
  if (sec == 0 || sec > 300) sec = 30;
  const bool armed = micband_sf32_rtc_wut_arm_raw(sec * 1000u, false);
  g_rtc_test_cr_at_arm = hwp_rtc->CR;
  rt_kprintf("[micband] rtc_test: raw arm %lus %s cr=0x%08x wutr=0x%08x\n",
             (unsigned long)sec, armed ? "ok" : "FAILED",
             (unsigned)g_rtc_test_cr_at_arm, (unsigned)hwp_rtc->WUTR);
  if (!armed) return;
  const rt_tick_t delay = rt_tick_from_millisecond((sec + 5u) * 1000u);
  if (!g_rtc_test_timer) {
    g_rtc_test_timer = rt_timer_create("rtctest", rtc_test_report, RT_NULL,
                                       delay, RT_TIMER_FLAG_ONE_SHOT);
  } else {
    rt_tick_t t = delay;
    rt_timer_control(g_rtc_test_timer, RT_TIMER_CTRL_SET_TIME, &t);
  }
  if (g_rtc_test_timer) rt_timer_start(g_rtc_test_timer);
}

#ifndef RT_USING_PM
/* 空闲 WFI:
 * 无 PM 框架时 RT-Thread 空闲线程是忙等,挂 __WFI 钩子让 CPU 在空闲时进入 WFI,
 * 降低静音聆听时的功耗。52X 的硬件深 WFI 分频器(HPSYS_RCC DWCFGR)在
 * SLEEPDEEP WFI 期间自动降时钟,SysTick 使用固定 800kHz tick 时钟,与 HCLK 解耦;
 * 但 LCD DMA 在途时降频会抽走 DMA 时钟,因此深 WFI 默认禁用,详见下方说明。
 * drift_check 用于检查降频类改动后的时钟漂移。 */
/* 深 WFI 永久禁用:LCD DMA 在途时被 DWCFGR 降频抽时钟会导致半帧冻屏
 * 并让按键反馈消失;保留远程 enabled=1 入口会把已知致命组合带回发布固件。
 * 普通 WFI 继续保留节能收益。 */
static volatile bool g_deep_wfi_on = false;

static void micband_idle_wfi_hook(void) {
  if (g_deep_wfi_on) {
    __DSB();
    __ISB();
    SCB->SCR |= SCB_SCR_SLEEPDEEP_Msk;
    __WFI();
    SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;
  } else {
    __WFI();
  }
}

void micband_sf32_idle_deep_wfi_enable(bool enabled) {
  g_deep_wfi_on = false;
  rt_kprintf("[micband] deep-WFI %s; using plain WFI (dwcfgr=0x%08x)\n",
             enabled ? "enable rejected (LCD DMA safety)" : "OFF",
             (unsigned)hwp_hpsys_rcc->DWCFGR);
}

void micband_sf32_idle_wfi_setup(void) {
  /* HDIV=1:深 WFI 时钟 48MHz。HAL 调用后回读验证,避免与
   * HAL_RTC_SetWakeUpTimer 一样因 ROM 版本静默失效。 */
  HAL_RCC_HCPU_SetDeepWFIDiv(1, 0, 1);
  uint32_t dw = hwp_hpsys_rcc->DWCFGR;
  if ((dw & HPSYS_RCC_DWCFGR_HDIV_Msk) >> HPSYS_RCC_DWCFGR_HDIV_Pos != 1u) {
    MODIFY_REG(hwp_hpsys_rcc->DWCFGR, HPSYS_RCC_DWCFGR_HDIV_Msk,
               MAKE_REG_VAL(1, HPSYS_RCC_DWCFGR_HDIV_Msk,
                            HPSYS_RCC_DWCFGR_HDIV_Pos));
    dw = hwp_hpsys_rcc->DWCFGR;
    rt_kprintf("[micband] SetDeepWFIDiv no-op (ROM?), raw write dwcfgr=0x%08x\n",
               (unsigned)dw);
  }
  /* 官方 52X 音频配方:深 WFI 期间强制保持 HP 时钟域,AUDPRC 采集不断流 */
  hwp_hpsys_rcc->DBGR |= HPSYS_RCC_DBGR_FORCE_HP;
  rt_thread_idle_sethook(micband_idle_wfi_hook);
  rt_kprintf("[micband] idle WFI hook armed, deep-WFI %s dwcfgr=0x%08x dbgr=0x%08x\n",
             g_deep_wfi_on ? "ON" : "OFF", (unsigned)dw,
             (unsigned)hwp_hpsys_rcc->DBGR);
}
#else
void micband_sf32_idle_wfi_setup(void) {}
void micband_sf32_idle_deep_wfi_enable(bool enabled) { (void)enabled; }
#endif

/* 时钟漂移检测:tick 推算的 epoch 与 RTC 真值比较。
 * RTC 秒级粒度,长窗口下漂移远超 1s 才算数。
 * 返回 tick 时钟相对 RTC 的偏移毫秒(正=tick 快)。 */
int32_t micband_sf32_clock_drift_ms(void) {
  uint64_t rtc_ms = 0;
  if (!micband_sf32_rtc_get_epoch_ms(&rtc_ms)) return 0;
  const uint64_t tick_epoch = micband_sf32_clock_epoch_ms();
  if (!tick_epoch) return 0;
  return (int32_t)((int64_t)tick_epoch - (int64_t)rtc_ms);
}

/* (已移除)micband_sf32_recovery_key_pressed:原监听 KEY1/PA10,本板该脚位
 * 无实体按键,"双击重置配对"从未真正可用。起由电源键(PA34)驱动层
 * 判定双击(micband_sf32_power_key_set_double_click_handler),app 层消费。 */

/* ============ mbdump 串口拉文件(调试工具)============ */
#ifdef RT_USING_FINSH
#include <finsh.h>

/* 标准 CRC32(zlib 多项式,与 App 端 java.util.zip.CRC32 及 .crc 边车同算法) */
static uint32_t mbdump_crc32(uint32_t crc, const uint8_t *data, size_t len) {
  crc = ~crc;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int b = 0; b < 8; ++b) {
      crc = (crc >> 1) ^ (0xEDB88320UL & (0UL - (crc & 1UL)));
    }
  }
  return ~crc;
}

/* mbdump <path> [offset] [len]:文件按 hex 逐行吐串口——"MB:<offset十六进制>:<64B hex>",
 * 尾行 "MBDUMP-END size=<n> crc32=<8hex>"。用途:不依赖手机 BLE 直接拉设备文件
 * (音频检查等)。别的线程的日志可能拼进行中把行打坏——PC 端按行头
 * 正则过滤重组,坏行/缺行用 offset+len 参数重拉,最终以 CRC32 对账定完整性。 */
static int mbdump(int argc, char **argv) {
  if (argc < 2) {
    rt_kprintf("usage: mbdump <path> [offset] [len]\n");
    return -1;
  }
  const uint32_t want_off = argc > 2 ? (uint32_t)strtoul(argv[2], RT_NULL, 0) : 0;
  const uint32_t want_len = argc > 3 ? (uint32_t)strtoul(argv[3], RT_NULL, 0) : 0xffffffffUL;
  int fd = open(argv[1], O_RDONLY | O_BINARY, 0);
  if (fd < 0) {
    rt_kprintf("mbdump: open failed %s\n", argv[1]);
    return -1;
  }
  if (want_off != 0 && lseek(fd, (off_t)want_off, SEEK_SET) < 0) {
    close(fd);
    rt_kprintf("mbdump: seek failed\n");
    return -1;
  }
  static const char hex_digits[] = "0123456789abcdef";
  /* 48B/行=108 字符:必须压在 rt_kprintf 的 RT_CONSOLEBUF(128)之下,
   * 避免被控制台缓冲截断 */
  uint8_t buf[48];
  char line[160];
  uint32_t off = want_off;
  uint32_t total = 0;
  uint32_t crc = 0;
  rt_kprintf("MBDUMP-BEGIN %s off=%lu\n", argv[1], (unsigned long)want_off);
  while (total < want_len) {
    uint32_t want = sizeof(buf);
    if (want_len - total < want) want = want_len - total;
    const int n = read(fd, buf, want);
    if (n <= 0) break;
    size_t pos = 0;
    line[pos++] = 'M';
    line[pos++] = 'B';
    line[pos++] = ':';
    for (int shift = 28; shift >= 0; shift -= 4) {
      line[pos++] = hex_digits[(off >> shift) & 0xF];
    }
    line[pos++] = ':';
    for (int i = 0; i < n; ++i) {
      line[pos++] = hex_digits[buf[i] >> 4];
      line[pos++] = hex_digits[buf[i] & 0xF];
    }
    line[pos] = 0;
    rt_kprintf("%s\n", line);
    crc = mbdump_crc32(crc, buf, (size_t)n);
    off += (uint32_t)n;
    total += (uint32_t)n;
  }
  close(fd);
  rt_kprintf("MBDUMP-END size=%lu crc32=%08lx\n", (unsigned long)total, (unsigned long)crc);
  return 0;
}
MSH_CMD_EXPORT(mbdump, dump file as hex lines for serial pull);
#endif /* RT_USING_FINSH */
