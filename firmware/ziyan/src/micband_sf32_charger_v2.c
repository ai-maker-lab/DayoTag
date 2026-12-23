/*
 * v2.0 墨水屏版充电子系统(SCH_v2.0)。
 *
 * 硬件说明:芯片 VBUS 引脚在 v2 悬空——片内 PMU 充电器(v1 的
 * micband_sf32_charger.c 整套 HAL_PMU_Chg*)在本板没有电流路径。
 * 充电由外部 LGS4056HDA 全硬件完成:R16=3k 设定快充约 400mA,4.2V 满充,
 * NTC 温度保护在充电 IC 内部闭环,固件无法也无需干预。
 * 固件可见的只有两根开漏状态线(板上 10k 上拉到 VDD33_VOUT1):
 *   PA05 = BATT_CHRG 低 = 正在充电(含涓流/恒流/恒压各阶段)
 *   PA06 = BATT_DONE 低 = 充电完成
 *
 * 因此本文件把 platform.h 的充电 API 全部实现为 GPIO 语义:
 * vbus_present 使用 1500ms 消抖后的 charging 或 full 状态. 两脚同时
 *   为低的采样无效, 保留已提交状态. 250ms 消抖的快照仅用于屏幕角标.
 * 片内过压闭锁标志恒为 false. 插电时报告标称 400mA, 未插电时为 0.
 *
 * 插电轮询:
 * v2 没有 PMU VBUS 插入边沿唤醒,且 PA05/06 不是 AON 唤醒脚. 低电等待插电时
 * 用 RTC 定期复查(默认 10 分钟). 定时关机单独设置一次 RTC 唤醒.
 * 只有 .plugpoll 与启动时刻匹配时, micband_sf32_power_v2_plug_poll_gate 才处理:
 *   插着电 → 正常继续启动(低压门/充电保持自然接管);
 *   没插电 → 按电量决定回睡档位,整轮不点屏不起 BLE,近零负载;
 *   电池逼近保护板截止(< MICBAND_V2_PLUG_POLL_FLOOR_MV)→ 纯 hibernate
 *     停止轮询保电芯(此时插电依旧会被硬件充电,只是要按键才开机)。
 * 例外:开机门的电源异常守卫调 shutdown 走纯 hibernate——
 * 本文件保持该语义,不得给 shutdown 武装 RTC。
 */

#include "rtconfig.h" /* MICBAND_HW_V2 在此定义,必须先于下面的整文件门 */

#ifdef MICBAND_HW_V2

#include <rthw.h>
#include <rtthread.h>
#include <stdint.h>
#include <string.h>

#include "bf0_hal.h"
#include "bsp_board.h"

#include "micband_sf32_platform.h"

/* 充电状态脚(GPIO1 = PA 口) */
#define MICBAND_V2_PIN_CHRG (5)   /* PA05, BATT_CHRG, 低有效 */
#define MICBAND_V2_PIN_DONE (6)   /* PA06, BATT_DONE, 低有效 */

/* LGS4056HDA PROG=3k 的设定恒流(约 1200V/3k)。硬件定死,固件只作上报。 */
#define MICBAND_V2_CHG_CC_MA (400)

/* 插电轮询周期与停轮地板 */
#define MICBAND_V2_PLUG_POLL_MS (10u * 60u * 1000u)
#define MICBAND_V2_PLUG_POLL_FLOOR_MV (3000)

/* 引脚级去毛刺只负责滤掉亚毫秒尖峰；产品状态还要连续稳定 1.5s 才提交。
 * 公开 getter 只读提交态，保证同一个 app tick 内 vbus/full/hw_state 一致。 */
#define MICBAND_V2_PIN_DEBOUNCE_US (200)
#define MICBAND_V2_STATE_DEBOUNCE_MS (1500u)
#define MICBAND_V2_INIT_STABLE_TIMEOUT_MS (3000u)
/* Display only: never feed this faster state to power policy or App reporting.
 * Normal app polls are <=200ms; a longer gap cannot prove a stable candidate. */
#define MICBAND_V2_UI_DEBOUNCE_MS (250u)
#define MICBAND_V2_UI_MAX_SAMPLE_GAP_MS (250u)

static bool g_v2_chg_ready = false;
static volatile bool g_orderly_shutdown_in_progress = false;

typedef enum {
  MICBAND_V2_CHG_STATE_IDLE = 0,     /* 未插电(或 IC 停充) */
  MICBAND_V2_CHG_STATE_CHARGING = 1, /* CHRG 低:涓流/CC/CV 任一阶段 */
  MICBAND_V2_CHG_STATE_FULL = 2,     /* DONE 低:充电完成 */
  MICBAND_V2_CHG_STATE_INVALID = 0xff, /* CHRG/DONE 同时拉低:瞬态或硬件异常 */
} MicbandV2ChgState;

static MicbandV2ChgState g_v2_chg_committed = MICBAND_V2_CHG_STATE_IDLE;
static MicbandV2ChgState g_v2_chg_candidate = MICBAND_V2_CHG_STATE_IDLE;
static bool g_v2_chg_committed_valid = false;
static bool g_v2_chg_candidate_valid = false;
static uint32_t g_v2_chg_candidate_since_ms = 0;
static uint32_t g_v2_chg_state_seq = 0;
static MicbandV2ChgState g_v2_ui_committed = MICBAND_V2_CHG_STATE_IDLE;
static MicbandV2ChgState g_v2_ui_candidate = MICBAND_V2_CHG_STATE_IDLE;
static MicbandV2ChgState g_v2_ui_last_raw = MICBAND_V2_CHG_STATE_INVALID;
static bool g_v2_ui_committed_valid = false;
static bool g_v2_ui_candidate_valid = false;
static bool g_v2_ui_sample_seen = false;
static uint32_t g_v2_ui_candidate_since_ms = 0;
static uint32_t g_v2_ui_last_sample_ms = 0;

static bool micband_v2_pin_low(uint16_t pin) {
  GPIO_TypeDef *gpio = hwp_gpio1;
  GPIO_PinState first = HAL_GPIO_ReadPin(gpio, pin);
  HAL_Delay_us(MICBAND_V2_PIN_DEBOUNCE_US);
  GPIO_PinState second = HAL_GPIO_ReadPin(gpio, pin);
  if (first != second) {
    /* 抖动窗口:再读一次以其为准(开漏线只有插拔瞬间才会抖) */
    HAL_Delay_us(MICBAND_V2_PIN_DEBOUNCE_US);
    second = HAL_GPIO_ReadPin(gpio, pin);
  }
  return second == GPIO_PIN_RESET;
}

static const char *micband_v2_chg_state_name(MicbandV2ChgState state) {
  switch (state) {
    case MICBAND_V2_CHG_STATE_IDLE: return "idle";
    case MICBAND_V2_CHG_STATE_CHARGING: return "charging";
    case MICBAND_V2_CHG_STATE_FULL: return "full";
    case MICBAND_V2_CHG_STATE_INVALID: return "invalid";
    default: return "?";
  }
}

/* 一次逻辑采样只读取一组 CHRG/DONE，避免各 getter 分头采样后互相矛盾。 */
static MicbandV2ChgState micband_v2_chg_raw_state(void) {
  if (!g_v2_chg_ready) return MICBAND_V2_CHG_STATE_IDLE;
  const bool charging_low = micband_v2_pin_low(MICBAND_V2_PIN_CHRG);
  const bool done_low = micband_v2_pin_low(MICBAND_V2_PIN_DONE);
  if (charging_low && done_low) return MICBAND_V2_CHG_STATE_INVALID;
  if (charging_low) return MICBAND_V2_CHG_STATE_CHARGING;
  if (done_low) return MICBAND_V2_CHG_STATE_FULL;
  return MICBAND_V2_CHG_STATE_IDLE;
}

static void micband_v2_chg_ui_sample(MicbandV2ChgState raw, uint32_t now_ms) {
  if (g_v2_ui_sample_seen &&
      (uint32_t)(now_ms - g_v2_ui_last_sample_ms) >
          MICBAND_V2_UI_MAX_SAMPLE_GAP_MS) {
    g_v2_ui_candidate_valid = false;
  }
  g_v2_ui_sample_seen = true;
  g_v2_ui_last_sample_ms = now_ms;
  g_v2_ui_last_raw = raw;
  if (raw == MICBAND_V2_CHG_STATE_INVALID) {
    g_v2_ui_candidate_valid = false;
    return;
  }
  if (!g_v2_ui_candidate_valid || raw != g_v2_ui_candidate) {
    g_v2_ui_candidate = raw;
    g_v2_ui_candidate_valid = true;
    g_v2_ui_candidate_since_ms = now_ms;
    return;
  }
  if ((uint32_t)(now_ms - g_v2_ui_candidate_since_ms) <
      MICBAND_V2_UI_DEBOUNCE_MS) return;
  if (g_v2_ui_committed_valid && raw == g_v2_ui_committed) return;
  g_v2_ui_committed = raw;
  g_v2_ui_committed_valid = true;
  rt_kprintf("[micband][charge-ui] commit=%s stable_ms=%lu\n",
             micband_v2_chg_state_name(raw),
             (unsigned long)(now_ms - g_v2_ui_candidate_since_ms));
}

/* raw -> candidate -> committed。INVALID 不进入候选，稳定态也不会被瞬态污染。 */
static bool micband_v2_chg_sample(uint32_t now_ms) {
  const MicbandV2ChgState raw = micband_v2_chg_raw_state();
  micband_v2_chg_ui_sample(raw, now_ms);
  static bool s_invalid_reported = false;
  if (raw == MICBAND_V2_CHG_STATE_INVALID) {
    if (!s_invalid_reported) {
      rt_kprintf("[micband][charge] raw=invalid chrg=low done=low; keep stable=%s\n",
                 micband_v2_chg_state_name(g_v2_chg_committed));
      s_invalid_reported = true;
    }
    return false;
  }
  s_invalid_reported = false;

  if (!g_v2_chg_candidate_valid || raw != g_v2_chg_candidate) {
    g_v2_chg_candidate = raw;
    g_v2_chg_candidate_valid = true;
    g_v2_chg_candidate_since_ms = now_ms;
    rt_kprintf("[micband][charge] candidate=%s debounce=%lums\n",
               micband_v2_chg_state_name(raw),
               (unsigned long)MICBAND_V2_STATE_DEBOUNCE_MS);
    return false;
  }

  if ((uint32_t)(now_ms - g_v2_chg_candidate_since_ms) <
      MICBAND_V2_STATE_DEBOUNCE_MS) {
    return false;
  }
  if (g_v2_chg_committed_valid && raw == g_v2_chg_committed) return false;

  const MicbandV2ChgState previous = g_v2_chg_committed;
  g_v2_chg_committed = raw;
  g_v2_chg_committed_valid = true;
  g_v2_chg_state_seq += 1u;
  if (g_v2_chg_state_seq == 0) g_v2_chg_state_seq = 1;
  rt_kprintf("[micband][charge] commit seq=%lu %s->%s stable_ms=%lu\n",
             (unsigned long)g_v2_chg_state_seq,
             micband_v2_chg_state_name(previous),
             micband_v2_chg_state_name(raw),
             (unsigned long)(now_ms - g_v2_chg_candidate_since_ms));
  return true;
}

static MicbandV2ChgState micband_v2_chg_state(void) {
  return g_v2_chg_committed_valid ? g_v2_chg_committed
                                  : MICBAND_V2_CHG_STATE_IDLE;
}

bool micband_sf32_charger_init(void) {
  GPIO_InitTypeDef init;
  init.Mode = GPIO_MODE_INPUT;
  init.Pull = GPIO_NOPULL; /* 板上 R12/R13 10k 上拉,芯片内不再叠加 */
  init.Pin = MICBAND_V2_PIN_CHRG;
  HAL_GPIO_Init(hwp_gpio1, &init);
  init.Pin = MICBAND_V2_PIN_DONE;
  HAL_GPIO_Init(hwp_gpio1, &init);
  g_v2_chg_ready = true;

  /* 开机门马上依赖充电态，先在这里完成首次 1.5s 稳定确认。噪声持续超过
   * 3s 时保守提交 idle：硬件仍会充电，但软件不会因假充电误走高负载路径。 */
  const uint32_t stable_start_ms = rt_tick_get_millisecond();
  while (!g_v2_chg_committed_valid &&
         (uint32_t)(rt_tick_get_millisecond() - stable_start_ms) <
             MICBAND_V2_INIT_STABLE_TIMEOUT_MS) {
    micband_v2_chg_sample(rt_tick_get_millisecond());
    if (!g_v2_chg_committed_valid) rt_thread_mdelay(50);
  }
  if (!g_v2_chg_committed_valid) {
    g_v2_chg_committed = MICBAND_V2_CHG_STATE_IDLE;
    g_v2_chg_committed_valid = true;
    g_v2_chg_state_seq = 1;
    rt_kprintf("[micband][charge] initial state unstable for %lums; fail-safe idle\n",
               (unsigned long)MICBAND_V2_INIT_STABLE_TIMEOUT_MS);
  }

  const MicbandV2ChgState st = micband_v2_chg_state();
  rt_kprintf("[micband] charger v2 (LGS4056 gpio) ready, state=%s cc_hw=%dmA\n",
             micband_v2_chg_state_name(st),
             MICBAND_V2_CHG_CC_MA);
  /* 两板共用占位构建标记, 板型和版本见 device_status.hw 和 fw_version. */
  rt_kprintf("[micband] OTA_BUILD_TAG=%s\n", "ota-v1");
  return true;
}

bool micband_sf32_power_vbus_present(void) {
  return micband_v2_chg_state() != MICBAND_V2_CHG_STATE_IDLE;
}

bool micband_sf32_power_charge_full(void) {
  return micband_v2_chg_state() == MICBAND_V2_CHG_STATE_FULL;
}

bool micband_sf32_power_charge_ui_snapshot(bool *vbus, bool *full) {
  /* Read-only, no new GPIO sample. While raw is invalid or a different state is
   * still pending, leave the displayed state untouched. Also reject stale boot
   * snapshots after the low-battery gate's 5s polling or long scheduler stalls. */
  if (!vbus || !full || !g_v2_ui_committed_valid ||
      g_v2_ui_last_raw != g_v2_ui_committed ||
      (uint32_t)(rt_tick_get_millisecond() - g_v2_ui_last_sample_ms) >
          MICBAND_V2_UI_MAX_SAMPLE_GAP_MS) return false;
  *vbus = g_v2_ui_committed != MICBAND_V2_CHG_STATE_IDLE;
  *full = g_v2_ui_committed == MICBAND_V2_CHG_STATE_FULL;
  return true;
}

/* 配置好 GPIO 后置为就绪. 若首次稳定采样超时, 初始状态按 idle 处理. */
bool micband_sf32_power_charger_ready(void) { return g_v2_chg_ready; }

/* V2 由外部硬件保护. device_diag.chg_ovp 仅表示片内闭锁, 此处恒为 false. */
bool micband_sf32_power_charge_ovp_latched(void) { return false; }

uint8_t micband_sf32_power_charge_hw_state(void) {
  return (uint8_t)micband_v2_chg_state();
}

const char *micband_sf32_power_charge_hw_state_name(uint8_t state) {
  return micband_v2_chg_state_name((MicbandV2ChgState)state);
}

bool micband_sf32_power_charge_path_active(void) {
  const MicbandV2ChgState state = micband_v2_chg_state();
  return state == MICBAND_V2_CHG_STATE_CHARGING ||
         state == MICBAND_V2_CHG_STATE_FULL;
}

uint32_t micband_sf32_power_charge_cc_applied_ma(void) {
  return micband_sf32_power_vbus_present() ? MICBAND_V2_CHG_CC_MA : 0;
}

/*
 * 充电态电压虚高补偿:400mA 在电芯内阻+走线(v1 按 ~230mΩ 回路估)上约抬 90mV。
 * CHRG 单线分不出 CC/CV——统一按折中 60mV 扣(CC 初期略欠、CV 尾段略超,
 * 误差对百分比曲线的影响 < 一格)。设备标定法同 v1:同一电量拔线前后各读一次。
 */
uint16_t micband_sf32_power_charge_comp_mv(void) {
  switch (micband_v2_chg_state()) {
    case MICBAND_V2_CHG_STATE_CHARGING: return 60;
    default: return 0;
  }
}

/*
 * 充电维护轮询(app tick 调用)。v1 在这里做 OVP 自恢复与 init 重试——v2 都没有
 * 对应硬件;保留的是插电期诊断(10s 一行状态+电压斜率)与插拔边沿日志,
 * 串口一眼定性"在充/充满/没充"。
 */
void micband_sf32_power_charge_poll(void) {
  static uint32_t s_last_log_ms = 0;
  static uint16_t s_last_mv = 0;
  static uint32_t s_last_mv_ms = 0;
  static uint8_t s_last_state = 0xff;

  const uint32_t now = rt_tick_get_millisecond();
  micband_v2_chg_sample(now);
  const MicbandV2ChgState st = micband_v2_chg_state();

  if ((uint8_t)st != s_last_state) {
    rt_kprintf("[micband] chg v2 state -> %s\n",
               micband_sf32_power_charge_hw_state_name((uint8_t)st));
    s_last_state = (uint8_t)st;
    if (st == MICBAND_V2_CHG_STATE_IDLE) s_last_mv = 0;
  }
  if (st == MICBAND_V2_CHG_STATE_IDLE) return;

  if (s_last_log_ms != 0 && (now - s_last_log_ms) < 10000) return;
  s_last_log_ms = now;
  MicbandSf32BatteryStatus batt;
  if (!micband_sf32_power_read_battery(&batt) || !batt.available) return;
  int32_t slope_mv_per_min = 0;
  if (s_last_mv != 0 && now > s_last_mv_ms) {
    const uint32_t dt_ms = now - s_last_mv_ms;
    if (dt_ms >= 1000) {
      slope_mv_per_min =
          (int32_t)(((int32_t)batt.millivolt - (int32_t)s_last_mv) * 60000 / (int32_t)dt_ms);
    }
  }
  s_last_mv = batt.millivolt;
  s_last_mv_ms = now;
  rt_kprintf("[micband] chg v2 %s vbat=%umV pct=%u slope=%dmV/min\n",
             micband_sf32_power_charge_hw_state_name((uint8_t)st),
             batt.millivolt,
             batt.percent,
             (int)slope_mv_per_min);
}

void micband_sf32_power_shutdown(void) {
  micband_sf32_power_shutdown_rewake(0);
}

bool micband_sf32_power_orderly_shutdown_in_progress(void) {
  return g_orderly_shutdown_in_progress;
}

/*
 * rewake_ms>0:武装 RTC 唤醒后 hibernate(保持原有语义)。
 * rewake_ms=0:解除 RTC 唤醒,纯 hibernate——只有按键能唤醒(v2 没有插电
 * 边沿唤醒),供电源异常守卫等"明确要求停止自动重醒"的路径使用。
 * 与 v1 的差别:去掉 HAL_PMU_EnableChgWakeup(VBUS 悬空,该唤醒源不会触发);
 * 其余睡前关断序列保持 v1(SD NAND 断电防背馈 + PSRAM 深度掉电),
 * 另加墨水屏原子清白/深睡/释放引脚。
 */
void micband_sf32_power_shutdown_rewake(uint32_t rewake_ms) {
  /* Set this before waiting for the EPD lifecycle lock. A current frame plus
   * the final white frame can validly outlive the 120s app-stall sentinel; an
   * intentional shutdown must never be reset halfway through either waveform. */
  g_orderly_shutdown_in_progress = true;
  /* 同 v1——关机序列停音频后空闲不得再进 SLEEPDEEP,先灭深 WFI。 */
  micband_sf32_idle_deep_wfi_enable(false);
  /* A previous WUT must not fire during an in-flight frame and final white. */
  micband_sf32_rtc_wut_disarm_raw();
  HAL_PMU_DisableRtcWakeup();
  rt_kprintf("[micband] preparing hibernate (power-key wake; v2: no vbus-edge wake)\n");
  /* 清白、深睡和六脚释放必须是一个原子 EPD 生命周期事务；分成两个 API
   * 会允许显示线程在两步之间插入 charge/repair 帧，留下残影或半帧。
   * shutdown latch 同时拒绝本轮晚到的显示请求。 */
  micband_sf32_epd_clear_white_and_power_off();
  micband_sf32_audio_stop();
  micband_sf32_power_release_battery_adc();
  uint32_t remaining_ms = 0;
  uint32_t prepared_at_ms = 0;
  bool night = false;
  const bool prepared = rewake_ms == 0 || micband_sf32_power_rewake_prepare(
      rewake_ms, &remaining_ms, &prepared_at_ms, &night);
  /* The prepare hook may use storage. Nothing after SD/PSRAM power-off may. */
  rt_kprintf("[micband] final rewake prepared=%d night=%d remaining=%lums\n",
             prepared ? 1 : 0, night ? 1 : 0, (unsigned long)remaining_ms);
  const bool key_wake_ok = HAL_PMU_SelectWakeupPin(0, 34 - 24) == HAL_OK &&
      HAL_PMU_EnablePinWakeup(0, 2 /* positive edge */) == HAL_OK;
  if (!key_wake_ok) {
    rt_kprintf("[micband] power-key pin wakeup enable FAILED\n");
  }
  rt_thread_mdelay(50); /* Drain logs before powering down memory. */
#ifdef MICBAND_SDCARD_POWER_FROM_VOUT2
  /* 同 v1 先四根 SPI 线置模拟(防 IO 经保护二极管反向供电),再断 LDO3。 */
  HAL_PIN_Set_Analog(PAD_PA24, 1);
  HAL_PIN_Set_Analog(PAD_PA25, 1);
  HAL_PIN_Set_Analog(PAD_PA28, 1);
  HAL_PIN_Set_Analog(PAD_PA29, 1);
  HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, false, true);
#endif
#ifdef BSP_USING_PSRAM1
  /* 同 v1 PSRAM 深度掉电(VDDSIP 硬连,hibernate 断不掉电) */
  {
    extern int rt_psram_deep_power_down(char *name);
    rt_psram_deep_power_down("psram1");
  }
#endif
  rt_hw_interrupt_disable();
  /* Final SRAM-only section: no logs, waits, storage or PSRAM-backed work. */
  if (rewake_ms > 0) {
    bool armed = false;
    uint32_t delay_ms = remaining_ms;
    if (night) {
      const uint32_t elapsed_ms = micband_sf32_millis() - prepared_at_ms;
      delay_ms = elapsed_ms < remaining_ms ? remaining_ms - elapsed_ms : 0;
    }
    /* Hibernate clears wake status then waits 100ms; avoid a near-first-tick race. */
    for (unsigned attempt = 0;
         prepared && (!night || key_wake_ok) &&
             delay_ms > (night ? 2000u : 0u) && attempt < 2;
         ++attempt) {
      const bool timer_ok = night
          ? micband_sf32_rtc_wut_arm_seconds_raw(delay_ms / 1000u +
                                                 (delay_ms % 1000u != 0u))
          : micband_sf32_rtc_wut_arm_raw(delay_ms, true);
      if (timer_ok && HAL_PMU_EnableRtcWakeup() == HAL_OK &&
          (hwp_pmuc->WER & PMUC_WER_RTC) != 0u) {
        armed = true;
        break;
      }
    }
    if (!armed) {
      micband_sf32_rtc_wut_disarm_raw();
      HAL_PMU_DisableRtcWakeup();
      if (night) {
        /* The persisted night deadline exempts this early recovery boot. */
        HAL_PMU_Reboot();
        while (1) {}
      }
      /* Low-battery rescue keeps its existing key-only fallback. */
    }
  }
  HAL_PMU_EnterHibernate();
  while (1) {
  }
}

/*
 * 插电轮询入口(app_init 里 platform_init 之后、一切重活之前调):
 * 只处理"匹配 .plugpoll 预期时刻且没插电"的一种情况——近零负载回睡;
 * 其余一律放行正常启动。不能再用 SystemPowerOnModeGet/PMUC WSR：它们
 * 在 app 层已被 SFBL/DFU 消费，设备上无法可靠区分 RTC 与按键唤醒。
 */
void micband_sf32_power_v2_plug_poll_gate(void) {
  int64_t wake_delta_s = 0;
  const MicbandV2PlugPollMarkerResult marker =
      micband_sf32_power_v2_plug_poll_marker_consume(&wake_delta_s);
  switch (marker) {
    case MICBAND_V2_PLUG_POLL_MARKER_MATCH:
      rt_kprintf("[micband] plug-poll gate: scheduled wake delta=%lds\n",
                 (long)wake_delta_s);
      break;
    case MICBAND_V2_PLUG_POLL_MARKER_MISSING:
      rt_kprintf("[micband] plug-poll gate: marker missing, allow normal boot\n");
      return;
    case MICBAND_V2_PLUG_POLL_MARKER_CLOCK_INVALID:
      rt_kprintf("[micband] plug-poll gate: clock invalid, allow normal boot\n");
      return;
    case MICBAND_V2_PLUG_POLL_MARKER_OFF_SCHEDULE:
      rt_kprintf("[micband] plug-poll gate: wake %lds off schedule (key/reset?), "
                 "allow normal boot\n",
                 (long)wake_delta_s);
      return;
    case MICBAND_V2_PLUG_POLL_MARKER_INVALID:
      rt_kprintf("[micband] plug-poll gate: marker invalid, allow normal boot\n");
      return;
    case MICBAND_V2_PLUG_POLL_MARKER_IO_ERROR:
    default:
      rt_kprintf("[micband] plug-poll gate: marker IO unavailable, allow normal boot\n");
      return;
  }

  if (micband_sf32_power_vbus_present()) {
    rt_kprintf("[micband] plug-poll wake: charger present, continue boot\n");
    return;
  }

  MicbandSf32BatteryStatus batt;
  bool have_reading = false;
  for (int attempt = 0; attempt < 3; ++attempt) {
    if (micband_sf32_power_read_battery(&batt) && batt.available) {
      have_reading = true;
      break;
    }
    rt_thread_mdelay(50);
  }
  if (have_reading && batt.millivolt < MICBAND_V2_PLUG_POLL_FLOOR_MV) {
    /* 电芯逼近保护板截止:停止轮询保电芯。插电后硬件照充,按键即可开机。 */
    rt_kprintf("[micband] plug-poll wake: no charger, vbat=%umV below floor, "
               "stop polling (plain hibernate)\n",
               batt.millivolt);
    micband_sf32_power_shutdown();
  }
  rt_kprintf("[micband] plug-poll wake: no charger (vbat=%umV), re-sleep %lus\n",
             have_reading ? batt.millivolt : 0,
             (unsigned long)(MICBAND_V2_PLUG_POLL_MS / 1000));
  if (!micband_sf32_power_v2_plug_poll_marker_store(MICBAND_V2_PLUG_POLL_MS)) {
    rt_kprintf("[micband] plug-poll wake: next marker store failed; next wake will "
               "fail open\n");
  }
  micband_sf32_power_shutdown_rewake(MICBAND_V2_PLUG_POLL_MS);
}

uint32_t micband_sf32_power_v2_plug_poll_ms(void) { return MICBAND_V2_PLUG_POLL_MS; }

/*
 * 复位风暴断路器计数清零(同 v1:计数在 HPSYS_AON RESERVE1,魔数 0xB007)。
 * V2 bootguard 不使用片内充电寄存器. 触发保护时先清计数再休眠,
 * 下次按键唤醒可重新尝试启动. 见 bootguard/micband_boot_guard.inc.
 */
void micband_sf32_power_boot_guard_clear(void) {
  hwp_hpsys_aon->RESERVE1 = 0xB0070000u;
}

#endif /* MICBAND_HW_V2 */
