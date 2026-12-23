/*
 * SF32LB52 片内充电器配置与低压电源动作。
 *
 * 充电参数配置为与电池匹配:快充 300mA(标称 450mAh 约 0.67C)、
 * 预充 30mA、4.2V 满充、10% CC 截止。
 * 1. VBUS/EOC/过压中断:过压立即停充(与 SDK sifli_charge 参考驱动同款保护);
 * 2. device_status.charging 表示 VBUS 在位,充满由 EOC 单独判断;
 * 3. 休眠使能插电边沿和按键唤醒,定时关机或充电复查另设 RTC.
 */

#include <rthw.h>
#include <rtthread.h>
#include <stdint.h>
#include <string.h>

#include "bf0_hal.h"
#include "bf0_sys_cfg.h"

#include "micband_sf32_platform.h"
#include "micband_charge_diag.h"

/* v2 墨水屏版硬件的芯片 VBUS 引脚悬空,片内充电器无电流路径——本文件整体
 * 让位给 micband_sf32_charger_v2.c(GPIO 状态版),按板级宏二选一编译。 */
#ifndef MICBAND_HW_V2

/* 充电参数 */
#define MICBAND_CHG_CC_CURRENT_MA (300)          /* 快充恒流 */
#define MICBAND_CHG_PRECC_CURRENT_MA (30.0f)     /* 深放预充 30mA */
#define MICBAND_CHG_FULL_VOLT_MV (4200)          /* 满充目标电压 */
#define MICBAND_CHG_REP_VOLT_MV (4200 - 135)     /* 复充门槛 */
#define MICBAND_CHG_VBAT_HIGH_MV (4800)          /* 电池过压保护 */
#define MICBAND_CHG_EOC_CC_PERCENT (10)          /* 截止电流 = 10% CC */

/* 无工厂标定时的兜底标定值(与 SDK sifli_charge 参考驱动一致) */
#define MICBAND_CHG_DEFAULT_CC_MN (0x8)
#define MICBAND_CHG_DEFAULT_CC_MP (0x14)
#define MICBAND_CHG_DEFAULT_CV_VCTRL (0x27)
#define MICBAND_CHG_DEFAULT_BG_VREF (0x7)

static PMU_ChgHandleTypeDef g_chg_handle;
static bool g_chg_ready = false;
static volatile bool g_orderly_shutdown_in_progress = false;
/* 实际生效的配置回读值(诊断用:与请求值不符即说明被芯片钳位/未落地) */
static uint32_t g_chg_cc_applied_ma = 0;
static uint32_t g_chg_precc_applied_x10 = 0;
/*
 * 过压保护自恢复:VBAT_HIGH 触发时停止充电;记录时刻与次数,
 * 由 micband_sf32_power_charge_poll 在电压回落后重新使能
 * (有次数上限,持续过压不硬顶)。阈值 4800mV,标定缺失/ADC 失真时可能误触。
 */
static volatile bool g_chg_ovp_latched = false;
static volatile uint32_t g_chg_ovp_at_ms = 0;
static volatile uint8_t g_chg_ovp_recover_count = 0;
#define MICBAND_CHG_OVP_RECOVER_DELAY_MS (10 * 1000)
#define MICBAND_CHG_OVP_RECOVER_MAX (3)
/* 配额用尽后的告警节流:故障态要持续可见,但别把串口刷爆 */
#define MICBAND_CHG_OVP_EXHAUSTED_LOG_MS (60 * 1000)
/* 初始化失败后的运行期重试:若只在开机试一次,失败后 g_chg_ready 保持 false,
 * vbus_present 在未就绪时返回 false,会让低电开机门误判"没插电"而直接休眠。 */
#define MICBAND_CHG_INIT_RETRY_MS (30 * 1000)
#define MICBAND_CHG_INIT_RETRY_MAX (10)
/* 快速预算用尽后的慢速重试间隔(预算用尽不再等于永久放弃) */
#define MICBAND_CHG_INIT_RETRY_SLOW_MS (10 * 60 * 1000)

static void micband_chg_irq_callback(PMU_ChgHandleTypeDef *handle, uint32_t status) {
  micband_diag_event(MICBAND_DIAG_CHARGE_IRQ, status, 0, 0);
  if (status & (1 << PMU_CHG_IRQ_VBUS_RDY)) {
    rt_kprintf("[micband] charger vbus=%d\n",
               (int)HAL_PMU_ChgReadStatus(handle, PMU_CHG_IRQ_VBUS_RDY));
  }
  if (status & (1 << PMU_CHG_IRQ_EOC)) {
    rt_kprintf("[micband] charger eoc=%d\n",
               (int)HAL_PMU_ChgReadStatus(handle, PMU_CHG_IRQ_EOC));
  }
  if (status & (1 << PMU_CHG_IRQ_VBAT_HIGH)) {
    /* 电池过压:立即停充,并登记待恢复(见 g_chg_ovp_latched 说明) */
    HAL_PMU_ChgStopForceCharging(handle);
    HAL_PMU_ChgEnable(handle, false);
    g_chg_ovp_latched = true;
    g_chg_ovp_at_ms = rt_tick_get_millisecond();
    rt_kprintf("[micband] charger vbat high, charging disabled (will retry)\n");
  }
}

/** 硬件充电状态机(CHG_SR.CHG_STATE):OFF/PWRUP/IDLE/PRECC/CC/CV/EOC。 */
uint8_t micband_sf32_power_charge_hw_state(void) {
  if (!g_chg_ready) return 0;
  return (uint8_t)HAL_PMU_ChgGetHwState(&g_chg_handle);
}

const char *micband_sf32_power_charge_hw_state_name(uint8_t state) {
  switch (state) {
    case HAL_PMU_CHG_HW_ST_OFF: return "off";
    case HAL_PMU_CHG_HW_ST_PWRUP: return "pwrup";
    case HAL_PMU_CHG_HW_ST_IDLE: return "idle";
    case HAL_PMU_CHG_HW_ST_PRECC: return "precc";  /* 涓流:VBAT 低于预充→CC 门槛 */
    case HAL_PMU_CHG_HW_ST_CC: return "cc";        /* 快充恒流:应为 300mA */
    case HAL_PMU_CHG_HW_ST_CV: return "cv";
    case HAL_PMU_CHG_HW_ST_EOC: return "eoc";
    default: return "?";
  }
}

bool micband_sf32_power_charge_path_active(void) {
  if (!g_chg_ready || g_chg_ovp_latched ||
      !micband_sf32_power_vbus_present()) {
    return false;
  }
  switch (HAL_PMU_ChgGetHwState(&g_chg_handle)) {
    case HAL_PMU_CHG_HW_ST_PWRUP:
    case HAL_PMU_CHG_HW_ST_PRECC:
    case HAL_PMU_CHG_HW_ST_CC:
    case HAL_PMU_CHG_HW_ST_CV:
    case HAL_PMU_CHG_HW_ST_EOC:
      return true;
    default:
      return false;
  }
}

uint32_t micband_sf32_power_charge_cc_applied_ma(void) { return g_chg_cc_applied_ma; }

/*
 * 充电态电压虚高补偿:充电电流在电芯内阻+走线上抬高端电压,
 * 直接查表会让百分比虚胖约 10 个点、一拔线掉一截。按硬件阶段给估计扣除:
 * CC 300mA 按 ~230mΩ 回路阻抗估 70mV;CV 电流已收敛估 30mV;PRECC 30mA 估
 * 10mV;EOC/未充电为 0。均为估计值,设备标定法:同一电量下拔线前后各读一次
 * 电压,差值即该阶段真实补偿。
 */
uint16_t micband_sf32_power_charge_comp_mv(void) {
  if (!g_chg_ready) return 0;
  switch (HAL_PMU_ChgGetHwState(&g_chg_handle)) {
    case HAL_PMU_CHG_HW_ST_CC: return 70;
    case HAL_PMU_CHG_HW_ST_CV: return 30;
    case HAL_PMU_CHG_HW_ST_PRECC: return 10;
    default: return 0;
  }
}

/* 充电器子系统是否就绪。未就绪时 vbus_present/charge_full 只能返回 false,
 * 那是"不知道",不是"没插电"——调用方(尤其低电开机门)必须区分这两者。 */
bool micband_sf32_power_charger_ready(void) { return g_chg_ready; }

/* 过压闭锁期间禁充, 认证后通过 device_diag.chg_ovp 上报. */
bool micband_sf32_power_charge_ovp_latched(void) { return g_chg_ovp_latched; }

/**
 * 充电维护轮询(app tick 调用):
 * 1) 过压误触发后的自恢复(电压回落 + 延时 + 有限次数);
 * 2) 周期打印硬件状态/电压斜率,用于定性"到底在涓流还是快充、输入是否被限流"。
 */
void micband_sf32_power_charge_poll(void) {
  const uint32_t now = rt_tick_get_millisecond();

  /*
   * 未就绪则运行期重试。初始化失败可能来自瞬态(LCPU 配置通道未就绪、
   * 工厂标定读取失败),重试可恢复充电器状态;若未重试且 vbus_present 恒 false,
   * 低电开机门会误判为无充电器并休眠。
   */
  if (!g_chg_ready) {
    static uint32_t s_init_retry_at_ms = 0;
    static uint16_t s_init_retry_count = 0;
    /* 快速预算(10 次×30s)用尽后降为 10 分钟一次并持续重试,
     * 保持插电检测和低电分流可用;慢速重试开销可忽略。 */
    const uint32_t interval_ms = s_init_retry_count < MICBAND_CHG_INIT_RETRY_MAX
                                     ? MICBAND_CHG_INIT_RETRY_MS
                                     : MICBAND_CHG_INIT_RETRY_SLOW_MS;
    if (s_init_retry_at_ms == 0 || (now - s_init_retry_at_ms) >= interval_ms) {
      s_init_retry_at_ms = now;
      if (s_init_retry_count < 0xFFFF) s_init_retry_count += 1;
      rt_kprintf("[micband] charger not ready, re-init attempt %d%s\n",
                 (int)s_init_retry_count,
                 s_init_retry_count > MICBAND_CHG_INIT_RETRY_MAX ? " (slow)" : "");
      micband_sf32_charger_init(); /* 成功则内部置 g_chg_ready */
    }
    return;
  }

  if (g_chg_ovp_latched && (now - g_chg_ovp_at_ms) >= MICBAND_CHG_OVP_RECOVER_DELAY_MS) {
    if (g_chg_ovp_recover_count < MICBAND_CHG_OVP_RECOVER_MAX &&
        HAL_PMU_ChgReadStatus(&g_chg_handle, PMU_CHG_IRQ_VBAT_HIGH) == 0) {
      g_chg_ovp_latched = false;
      g_chg_ovp_recover_count += 1;
      HAL_PMU_ChgEnable(&g_chg_handle, true);
      rt_kprintf("[micband] charger re-enabled after ovp (attempt %d)\n",
                 (int)g_chg_ovp_recover_count);
    } else {
      g_chg_ovp_at_ms = now; /* 仍过压/配额用尽:延后再看 */
      /* 恢复预算用尽后保持闭锁. 旧版此处没有日志, 现在定期告警,
       * 并通过 device_diag.chg_ovp 上报. */
      if (g_chg_ovp_recover_count >= MICBAND_CHG_OVP_RECOVER_MAX) {
        static uint32_t s_ovp_log_ms = 0;
        if (s_ovp_log_ms == 0 || (now - s_ovp_log_ms) >= MICBAND_CHG_OVP_EXHAUSTED_LOG_MS) {
          s_ovp_log_ms = now;
          rt_kprintf("[micband] !!! charging DISABLED by ovp latch (budget %d used up); "
                     "unplug to reset !!!\n",
                     (int)MICBAND_CHG_OVP_RECOVER_MAX);
        }
      }
    }
  }

  /* 充电诊断:插电期间每 10s 一行,拔电不打。斜率用于反推真实充电电流。 */
  static uint32_t s_last_log_ms = 0;
  static uint16_t s_last_mv = 0;
  static uint32_t s_last_mv_ms = 0;
  if (!micband_sf32_power_vbus_present()) {
    s_last_mv = 0;
    /*
     * 拔电即复位 OVP 恢复配额。重新插入充电器后允许再次尝试恢复过压保护,
     * 避免误触发后一直闭锁到重启。
     */
    if (g_chg_ovp_latched || g_chg_ovp_recover_count != 0) {
      g_chg_ovp_latched = false;
      g_chg_ovp_recover_count = 0;
      HAL_PMU_ChgEnable(&g_chg_handle, true); /* 为下次插电恢复使能 */
      rt_kprintf("[micband] charger unplugged, ovp latch/budget reset\n");
    }
    return;
  }
  if (s_last_log_ms != 0 && (now - s_last_log_ms) < 10000) return;
  s_last_log_ms = now;
  MicbandSf32BatteryStatus batt;
  if (!micband_sf32_power_read_battery(&batt) || !batt.available) return;
  int32_t slope_mv_per_min = 0;
  if (s_last_mv != 0 && now > s_last_mv_ms) {
    const uint32_t dt_ms = now - s_last_mv_ms;
    if (dt_ms >= 1000) {
      slope_mv_per_min = (int32_t)(((int32_t)batt.millivolt - (int32_t)s_last_mv) * 60000 / (int32_t)dt_ms);
    }
  }
  s_last_mv = batt.millivolt;
  s_last_mv_ms = now;
  const uint8_t hw = micband_sf32_power_charge_hw_state();
  rt_kprintf("[micband] chg hw=%s(0x%02x) vbat=%umV pct=%u slope=%dmV/min cc_cfg=%lumA eoc=%d ovp=%d\n",
             micband_sf32_power_charge_hw_state_name(hw),
             (unsigned)hw,
             batt.millivolt,
             batt.percent,
             (int)slope_mv_per_min,
             (unsigned long)g_chg_cc_applied_ma,
             (int)HAL_PMU_ChgReadStatus(&g_chg_handle, PMU_CHG_IRQ_EOC),
             (int)g_chg_ovp_latched);
}

void PMUC_IRQHandler(void) {
  rt_interrupt_enter();
  HAL_PMU_IRQHandler(&g_chg_handle);
  rt_interrupt_leave();
}

bool micband_sf32_charger_init(void) {
  PMU_ChgCalParamTypeDef cal;
  FACTORY_CFG_CHARGER_T cfg;

  memset(&cal, 0, sizeof(cal)); /* vbat_step=0 时 HAL 回退 20mV/码 */
  cal.cc_mn = MICBAND_CHG_DEFAULT_CC_MN;
  cal.cc_mp = MICBAND_CHG_DEFAULT_CC_MP;
  cal.cv_vctrl = MICBAND_CHG_DEFAULT_CV_VCTRL;
  cal.bg = MICBAND_CHG_DEFAULT_BG_VREF;
  cal.rep_vctrl = MICBAND_CHG_DEFAULT_CV_VCTRL - 7;
  if (BSP_CONFIG_get(FACTORY_CFG_ID_CHARGER, (uint8_t *)&cfg, sizeof(cfg))) {
    cal.cc_mn = cfg.cc_mn;
    cal.cc_mp = cfg.cc_mp;
    cal.cv_vctrl = cfg.cv_vctrl;
    cal.bg = cfg.prog_v1p2;
    cal.rep_vctrl = cfg.cv_vctrl - 7;
  } else {
    rt_kprintf("[micband] charger factory cal missing, using defaults\n");
  }

  /*
   * 初始化有界重试:失败时 platform_init 仍会继续启动,芯片停留在硬件默认档;
   * 因此失败要重试并输出醒目告警。
   */
  HAL_StatusTypeDef init_status = HAL_ERROR;
  for (int attempt = 1; attempt <= 3; ++attempt) {
    init_status = HAL_PMU_ChgInit(&g_chg_handle, &cal);
    if (init_status == HAL_OK) break;
    rt_kprintf("[micband] charger init failed (attempt %d/3)\n", attempt);
    rt_thread_mdelay(20);
  }
  if (init_status != HAL_OK) {
    rt_kprintf("[micband] !!! CHARGER INIT FAILED, falling back to HW default (~60mA) !!!\n");
    return false;
  }
  HAL_PMU_EnableChgWakeup();

  const uint32_t volt = HAL_PMU_ChgConfigTargetVolt(&g_chg_handle, MICBAND_CHG_FULL_VOLT_MV);
  HAL_PMU_ChgConfigRepVolt(&g_chg_handle, MICBAND_CHG_REP_VOLT_MV);
  HAL_PMU_ChgConfigVbatHighVolt(&g_chg_handle, MICBAND_CHG_VBAT_HIGH_MV);
  const uint32_t cc = HAL_PMU_ChgConfigCcCurrent(&g_chg_handle, MICBAND_CHG_CC_CURRENT_MA);
  const float precc = HAL_PMU_ChgConfigPreCcCurrent(&g_chg_handle, MICBAND_CHG_PRECC_CURRENT_MA);
  HAL_PMU_ChgConfigEocCc(&g_chg_handle, MICBAND_CHG_EOC_CC_PERCENT);

  HAL_NVIC_DisableIRQ(PMUC_IRQn);
  HAL_PMU_ChgRegisterCallback(&g_chg_handle, micband_chg_irq_callback);
  HAL_PMU_ChgConfigIRQ(&g_chg_handle, PMU_CHG_IRQ_VBUS_RDY, PMU_CHG_IRQ_TRIG_MODE_DOUBLE_EDGE);
  HAL_PMU_ChgConfigIRQ(&g_chg_handle, PMU_CHG_IRQ_VBAT_HIGH, PMU_CHG_IRQ_TRIG_MODE_POS_EDGE);
  HAL_PMU_ChgConfigIRQ(&g_chg_handle, PMU_CHG_IRQ_EOC, PMU_CHG_IRQ_TRIG_MODE_POS_EDGE);
  HAL_NVIC_SetPriority(PMUC_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(PMUC_IRQn);

  HAL_PMU_ChgEnable(&g_chg_handle, true);
  g_chg_ready = true;
  g_chg_cc_applied_ma = cc;
  g_chg_precc_applied_x10 = (uint32_t)(precc * 10.0f);
  rt_kprintf("[micband] charger ready cc=%lumA precc_x10=%dmA target=%lumV\n",
             (unsigned long)cc,
             (int)(precc * 10.0f),
             (unsigned long)volt);
  /*
   * 回读校验:HAL 的 Config* 在 handle 状态非 READY 或请求值超上限时
   * 返回 0 且不配置参数;回读 0 表示仍在硬件默认档。这里显式比对并告警。
   */
  if (cc != MICBAND_CHG_CC_CURRENT_MA) {
    rt_kprintf("[micband] !!! CC mismatch: requested %dmA but applied %lumA !!!\n",
               (int)MICBAND_CHG_CC_CURRENT_MA,
               (unsigned long)cc);
  }
  if (g_chg_precc_applied_x10 == 0) {
    rt_kprintf("[micband] !!! PRECC not applied (requested %dmA) !!!\n",
               (int)MICBAND_CHG_PRECC_CURRENT_MA);
  }
  /* 占位构建标记. 两板相同, 实际版本见 device_status.fw_version. */
  rt_kprintf("[micband] OTA_BUILD_TAG=%s\n", "ota-v1");
  return true;
}

bool micband_sf32_power_vbus_present(void) {
  if (!g_chg_ready) return false;
  return HAL_PMU_ChgReadStatus(&g_chg_handle, PMU_CHG_IRQ_VBUS_RDY) > 0;
}

bool micband_sf32_power_charge_full(void) {
  if (!g_chg_ready) return false;
  return HAL_PMU_ChgReadStatus(&g_chg_handle, PMU_CHG_IRQ_EOC) > 0;
}

void micband_sf32_power_shutdown(void) {
  micband_sf32_power_shutdown_rewake(0);
}

bool micband_sf32_power_orderly_shutdown_in_progress(void) {
  return g_orderly_shutdown_in_progress;
}

/*
 * rewake_ms>0 时另设 RTC. 充电保持超时可定时复查,
 * 避免 VBUS 已在位时只能等待下一次插入. 唤醒后重新执行开机检查.
 * 定时关机按已保存的 UTC 截止时间设置 1Hz 计时器, 不受充电复查时长限制.
 * rewake_ms=0 时解除 RTC 定时唤醒.
 */
void micband_sf32_power_shutdown_rewake(uint32_t rewake_ms) {
  /* Publish before any display/audio wait. If an orderly shutdown blocks in
   * a legitimate peripheral transaction, the independent app-stall sentinel
   * must not mistake it for an application hang and reset the whole MCU. */
  g_orderly_shutdown_in_progress = true;
  /* 关机序列前先灭深 WFI——序列会停音频,空闲若再进 SLEEPDEEP 将
   * 失去唤醒源,mdelay 永停,设备卡死在"半关机"。 */
  micband_sf32_idle_deep_wfi_enable(false);
  /* A previous WUT must not fire while the display/audio shutdown is waiting. */
  micband_sf32_rtc_wut_disarm_raw();
  HAL_PMU_DisableRtcWakeup();
  rt_kprintf("[micband] preparing hibernate (charger + power-key wake)\n");
  /*
   * 睡前显式关外设:EnterHibernate 会降 VBAT_LDO 并关 PERI_LDO2_3V3,
   * 但背光若在另一路会持续耗电。关闭显示与停止音频后休眠;
   * 两个调用都是幂等的(未初始化时内部早退)。
   */
  micband_sf32_display_power_off();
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
  HAL_PMU_EnableChgWakeup();
  const bool key_wake_ok = HAL_PMU_SelectWakeupPin(0, 34 - 24) == HAL_OK &&
      HAL_PMU_EnablePinWakeup(0, 2 /* positive edge */) == HAL_OK;
  if (!key_wake_ok) {
    rt_kprintf("[micband] power-key pin wakeup enable FAILED\n");
  }
  rt_thread_mdelay(50); /* Drain logs before powering down memory. */
#ifdef MICBAND_SDCARD_POWER_FROM_VOUT2
  /* hibernate 漏电原因:HAL_PMU_EnterHibernate(52X)只关 LDO2(屏轨),
   * 从不碰 LDO3/VOUT2——而那是焊死 SD NAND(MKDV1GCL)的供电轨,bsp_power.c 又
   * 刻意全程保持(运行期正确:存储必须常供)。于是整个休眠期 NAND 带电,且
   * HPSYS 掉电后 CS/CLK/pull 全悬空,带电 NAND 悬空片选烧 mA 级电流。设备
   * 反推:软关机后仅 4h15m 就把 15% 保命电量吸干到 RTC 停摆,
   * 漏电约 7-9mA——"黑屏一夜穿仓到保护板截止"的真正原因。
   * 睡前:先四根 SPI 线置模拟态(防 IO 经保护二极管反向供电,与
   * BSP_MicbandSdRecoveryPowerCycle 同序),再真正切断 LDO3。所有唤醒路径
   * (VBUS 边沿/电源键/RTC 重醒)都经完整重启,board init 会重新上电存储。 */
  HAL_PIN_Set_Analog(PAD_PA24, 1);
  HAL_PIN_Set_Analog(PAD_PA25, 1);
  HAL_PIN_Set_Analog(PAD_PA28, 1);
  HAL_PIN_Set_Analog(PAD_PA29, 1);
  HAL_PMU_ConfigPeriLdo(PMU_PERI_LDO3_3V3, false, true);
#endif
#ifdef BSP_USING_PSRAM1
  /* PSRAM 深度掉电(第二刀,残余 ~0.5mA 嫌疑):VDDSIP 不走可控 LDO18
   * (rtconfig 无 HAL_VDDSIP_LDO18_ENABLE,轨为硬连),hibernate 断不掉电;
   * 封装内 APM PSRAM 待机数百 µA 整夜常驻。此刻音频已停、屏已关,PSRAM 只有
   * 静态缓冲(链接图核实:.RW_PSRAM1 全是音频/显示 arena,堆与线程栈都在
   * SRAM),DPD 后无任何访问;所有唤醒路径均经完整重启,驱动全新初始化。
   * 与 52 参考板 bsp_power.c 深睡钩子同源做法,只是那边用 half-sleep 保数据,
   * 我们不回来,直接最深档。 */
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
      /* Low-battery rescue keeps its existing key/charger-only fallback. */
    }
  }
  HAL_PMU_EnterHibernate();
  while (1) {
  }
}

/*
 * 复位风暴断路器计数清零(配对 bootloader bootguard/micband_boot_guard.inc)。
 * 计数在 HPSYS_AON RESERVE1(52X 的 RTC backup 0-9 全被 SDK 占用;RESERVE0 是
 * SDK ram-hook)。魔数 0xB007 防掉电脏值;应用开机走到清零点 = 电源健康,
 * bootloader 的"连续 3 次未达应用层"判据由此归零。
 */
void micband_sf32_power_boot_guard_clear(void) {
  hwp_hpsys_aon->RESERVE1 = 0xB0070000u;
}

#endif /* !MICBAND_HW_V2 */
