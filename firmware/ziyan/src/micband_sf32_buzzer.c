/*
 * v2 蜂鸣器(SCH_v2.0):PA33=BUZZER_CTL → SI1304 NMOS → 4kHz 蜂鸣器(VBAT 供电)。
 * PA33 经 52x 任意脚定时器路由复用为 GPTIM2_CH1(板级 bsp_pinmux),对应
 * rt PWM 设备 "pwmt2" 通道 1。板上 R18 100k 下拉保证 PWM 未使能时静音。
 *
 * 器件标称 4kHz 谐振——无源/有源两种可能都以 50% 占空 4kHz 驱动覆盖
 * (有源件对 PWM 也响,只是音色差异;可通过 buzz 命令试听确认)。
 *
 * 播放模型:pattern = 若干 {响, 停} 毫秒段,软定时器逐段步进,play 即回,
 * 不阻塞调用方(事件点大多在 BLE/tick 上下文)。play_blocking 仅供关机路径:
 * hibernate 会瞬间断走一切,必须等提示音放完再睡。
 */

#include "rtconfig.h" /* MICBAND_HW_V2 在此定义,必须先于下面的整文件门 */

#ifdef MICBAND_HW_V2

#include <rtthread.h>
#include <rtdevice.h>
#include <stdlib.h>
#include <drivers/rt_drv_pwm.h>

#include "micband_sf32_platform.h"
#include "micband_buzzer_config.h"

#define LOG_TAG "mbbuzz"
#include "log.h"

#define MICBAND_BUZZER_PWM_DEVICE "pwmt2"
#define MICBAND_BUZZER_PWM_CHANNEL 1
#define MICBAND_BUZZER_FREQ_HZ 4000
#define MICBAND_BUZZER_PERIOD_NS (1000000000UL / MICBAND_BUZZER_FREQ_HZ)

typedef struct {
  uint16_t on_ms;
  uint16_t off_ms;
} MicbandBuzzStep;

/* 各 pattern 以 on_ms=0 结尾 */
static const MicbandBuzzStep k_buzz_boot[] = {{60, 80}, {60, 0}, {0, 0}};
static const MicbandBuzzStep k_buzz_shutdown[] = {{400, 0}, {0, 0}};
static const MicbandBuzzStep k_buzz_pairing[] = {{50, 70}, {50, 70}, {50, 0}, {0, 0}};
static const MicbandBuzzStep k_buzz_bound[] = {{80, 0}, {0, 0}};
static const MicbandBuzzStep k_buzz_low_batt[] = {{250, 150}, {250, 0}, {0, 0}};
/* 速记开/关:v2 墨水屏刷新约 21s,改用蜂鸣器即时反馈。
 * 开=两短(与 BOOT 的两短区分:间隔更紧凑),关=一长短促。 */
static const MicbandBuzzStep k_buzz_idea_on[] = {{45, 45}, {45, 0}, {0, 0}};
static const MicbandBuzzStep k_buzz_idea_off[] = {{140, 0}, {0, 0}};
/* repair 提示音:单次 240ms,便于在手持/环境噪声下确认,
 * 也区别于速记开启的"两短"。 */
static const MicbandBuzzStep k_buzz_repair[] = {{240, 0}, {0, 0}};
static const MicbandBuzzStep k_buzz_warning[] = {{90, 0}, {0, 0}};

#define MICBAND_BUZZ_QUEUE_CAPACITY 8
typedef struct {
  MicbandBuzzPattern pattern;
  const char *source; /* 所有生产调用均传静态字符串 */
  uint32_t seq;
} MicbandBuzzRequest;

static struct rt_device_pwm *g_buzz_pwm;
static rt_timer_t g_buzz_timer;
static rt_mutex_t g_buzz_mutex;
static const MicbandBuzzStep *g_buzz_step;   /* 当前段;NULL=空闲 */
static volatile bool g_buzz_tone_on;         /* 当前段处于"响"半区 */
static MicbandBuzzRequest g_buzz_current;
static bool g_buzz_current_valid;
static MicbandBuzzRequest g_buzz_queue[MICBAND_BUZZ_QUEUE_CAPACITY];
static uint8_t g_buzz_queue_head;
static uint8_t g_buzz_queue_count;
static uint32_t g_buzz_next_seq;
static volatile uint32_t g_buzz_last_completed_seq;
/* Stay silent until storage has restored the user's level before the boot cue. */
static volatile uint8_t g_buzz_level = MICBAND_BUZZER_OFF;

static const char *buzz_pattern_name(MicbandBuzzPattern pattern) {
  switch (pattern) {
    case MICBAND_BUZZ_BOOT: return "boot";
    case MICBAND_BUZZ_SHUTDOWN: return "shutdown";
    case MICBAND_BUZZ_PAIRING: return "pairing";
    case MICBAND_BUZZ_BOUND: return "bound";
    case MICBAND_BUZZ_LOW_BATT: return "low-batt";
    case MICBAND_BUZZ_IDEA_ON: return "idea-on";
    case MICBAND_BUZZ_IDEA_OFF: return "idea-off";
    case MICBAND_BUZZ_REPAIR: return "repair";
    case MICBAND_BUZZ_WARNING: return "warning";
    default: return "unknown";
  }
}

static bool buzz_tone(bool on) {
  if (!g_buzz_pwm) return false;
  if (on && g_buzz_level != MICBAND_BUZZER_OFF) {
    const bool quick_note = g_buzz_current_valid &&
        (g_buzz_current.pattern == MICBAND_BUZZ_IDEA_ON ||
         g_buzz_current.pattern == MICBAND_BUZZ_IDEA_OFF);
    const rt_err_t set_ret =
        rt_pwm_set(g_buzz_pwm, MICBAND_BUZZER_PWM_CHANNEL,
                   MICBAND_BUZZER_PERIOD_NS,
                   micband_buzzer_target_pulse_ns(MICBAND_BUZZER_PERIOD_NS,
                       micband_buzzer_target_percent(g_buzz_level, quick_note)));
    if (set_ret != RT_EOK) {
      LOG_E("pwm set failed ret=%d", (int)set_ret);
      return false;
    }
    const rt_err_t enable_ret =
        rt_pwm_enable(g_buzz_pwm, MICBAND_BUZZER_PWM_CHANNEL);
    if (enable_ret != RT_EOK) {
      LOG_E("pwm enable failed ret=%d", (int)enable_ret);
      (void)rt_pwm_disable(g_buzz_pwm, MICBAND_BUZZER_PWM_CHANNEL);
      return false;
    }
  } else {
    const rt_err_t disable_ret =
        rt_pwm_disable(g_buzz_pwm, MICBAND_BUZZER_PWM_CHANNEL);
    if (disable_ret != RT_EOK) {
      LOG_E("pwm disable failed ret=%d", (int)disable_ret);
      return false;
    }
  }
  return true;
}

/* 软定时器回调:段内"响→停"半区切换,段间前进;全部走完归于静音。 */
static const MicbandBuzzStep *buzz_pattern_steps(MicbandBuzzPattern pattern) {
  switch (pattern) {
    case MICBAND_BUZZ_BOOT: return k_buzz_boot;
    case MICBAND_BUZZ_SHUTDOWN: return k_buzz_shutdown;
    case MICBAND_BUZZ_PAIRING: return k_buzz_pairing;
    case MICBAND_BUZZ_BOUND: return k_buzz_bound;
    case MICBAND_BUZZ_LOW_BATT: return k_buzz_low_batt;
    case MICBAND_BUZZ_IDEA_ON: return k_buzz_idea_on;
    case MICBAND_BUZZ_IDEA_OFF: return k_buzz_idea_off;
    case MICBAND_BUZZ_REPAIR: return k_buzz_repair;
    case MICBAND_BUZZ_WARNING: return k_buzz_warning;
    default: return RT_NULL;
  }
}

static void buzz_start_locked(const MicbandBuzzRequest *request) {
  const MicbandBuzzStep *steps = request ? buzz_pattern_steps(request->pattern) : RT_NULL;
  if (!request || !steps || steps->on_ms == 0) return;
  g_buzz_current = *request;
  g_buzz_current_valid = true;
  g_buzz_step = steps;
  g_buzz_tone_on = true;
  LOG_I("buzz start seq=%lu ms=%lu pattern=%s source=%s queued=%u",
        (unsigned long)request->seq,
        (unsigned long)rt_tick_get_millisecond(),
        buzz_pattern_name(request->pattern),
        request->source ? request->source : "unknown",
        (unsigned)g_buzz_queue_count);
  buzz_tone(true);
  rt_tick_t t = rt_tick_from_millisecond(steps->on_ms);
  rt_timer_control(g_buzz_timer, RT_TIMER_CTRL_SET_TIME, &t);
  rt_timer_start(g_buzz_timer);
}

static bool buzz_pop_locked(MicbandBuzzRequest *request) {
  if (!request || g_buzz_queue_count == 0) return false;
  *request = g_buzz_queue[g_buzz_queue_head];
  g_buzz_queue_head = (uint8_t)((g_buzz_queue_head + 1u) % MICBAND_BUZZ_QUEUE_CAPACITY);
  g_buzz_queue_count -= 1u;
  return true;
}

static void buzz_finish_locked(void) {
  if (g_buzz_current_valid) {
    LOG_I("buzz done seq=%lu ms=%lu pattern=%s source=%s",
          (unsigned long)g_buzz_current.seq,
          (unsigned long)rt_tick_get_millisecond(),
          buzz_pattern_name(g_buzz_current.pattern),
          g_buzz_current.source ? g_buzz_current.source : "unknown");
    g_buzz_last_completed_seq = g_buzz_current.seq;
  }
  g_buzz_current_valid = false;
  g_buzz_step = RT_NULL;
  MicbandBuzzRequest next;
  if (buzz_pop_locked(&next)) buzz_start_locked(&next);
}

static void buzz_timer_cb(void *parameter) {
  (void)parameter;
  if (!g_buzz_mutex || rt_mutex_take(g_buzz_mutex, RT_WAITING_FOREVER) != RT_EOK) return;
  if (!g_buzz_step) {
    rt_mutex_release(g_buzz_mutex);
    return;
  }

  if (g_buzz_tone_on) {
    /* 响半区结束 → 停半区(或直接进下一段) */
    buzz_tone(false);
    g_buzz_tone_on = false;
    const uint16_t off = g_buzz_step->off_ms;
    g_buzz_step += 1;
    if (g_buzz_step->on_ms == 0) {
      buzz_finish_locked();
      rt_mutex_release(g_buzz_mutex);
      return;
    }
    rt_tick_t t = rt_tick_from_millisecond(off ? off : 1);
    rt_timer_control(g_buzz_timer, RT_TIMER_CTRL_SET_TIME, &t);
    rt_timer_start(g_buzz_timer);
  } else {
    /* 停半区结束 → 响下一段 */
    buzz_tone(true);
    g_buzz_tone_on = true;
    rt_tick_t t = rt_tick_from_millisecond(g_buzz_step->on_ms);
    rt_timer_control(g_buzz_timer, RT_TIMER_CTRL_SET_TIME, &t);
    rt_timer_start(g_buzz_timer);
  }
  rt_mutex_release(g_buzz_mutex);
}

bool micband_sf32_buzzer_init(void) {
  if (g_buzz_pwm) return true;
  g_buzz_pwm = (struct rt_device_pwm *)rt_device_find(MICBAND_BUZZER_PWM_DEVICE);
  if (!g_buzz_pwm) {
    LOG_W("buzzer pwm device %s not found", MICBAND_BUZZER_PWM_DEVICE);
    return false;
  }
  g_buzz_mutex = rt_mutex_create("mbbuzzq", RT_IPC_FLAG_PRIO);
  if (!g_buzz_mutex) {
    g_buzz_pwm = RT_NULL;
    return false;
  }
  g_buzz_timer = rt_timer_create("mbbuzz", buzz_timer_cb, RT_NULL,
                                 rt_tick_from_millisecond(50),
                                 RT_TIMER_FLAG_ONE_SHOT | RT_TIMER_FLAG_SOFT_TIMER);
  if (!g_buzz_timer) {
    rt_mutex_delete(g_buzz_mutex);
    g_buzz_mutex = RT_NULL;
    g_buzz_pwm = RT_NULL;
    return false;
  }
  LOG_I("buzzer ready (%s ch%d, %dHz)", MICBAND_BUZZER_PWM_DEVICE,
        MICBAND_BUZZER_PWM_CHANNEL, MICBAND_BUZZER_FREQ_HZ);
  return true;
}

uint8_t micband_sf32_buzzer_level(void) { return g_buzz_level; }

bool micband_sf32_buzzer_set_level(uint8_t level) {
  if (level > MICBAND_BUZZER_ON) return false;
  if (!g_buzz_mutex) {
    g_buzz_level = level;
    return true;
  }
  if (rt_mutex_take(g_buzz_mutex, RT_WAITING_FOREVER) != RT_EOK) return false;
  g_buzz_level = level;
  bool ok = true;
  if (level == MICBAND_BUZZER_OFF) {
    rt_timer_stop(g_buzz_timer);
    ok = buzz_tone(false);
    g_buzz_step = RT_NULL;
    g_buzz_current_valid = false;
    g_buzz_tone_on = false;
    g_buzz_queue_head = 0;
    g_buzz_queue_count = 0;
    g_buzz_last_completed_seq = g_buzz_next_seq;
  } else if (g_buzz_tone_on) {
    ok = buzz_tone(true);
  }
  rt_mutex_release(g_buzz_mutex);
  return ok;
}

static uint32_t buzz_submit(MicbandBuzzPattern pattern, const char *source) {
  if (!g_buzz_pwm || !g_buzz_timer || !g_buzz_mutex) return 0;
  const MicbandBuzzStep *steps = buzz_pattern_steps(pattern);
  if (!steps || steps->on_ms == 0) return 0;
  if (rt_mutex_take(g_buzz_mutex, RT_WAITING_FOREVER) != RT_EOK) return 0;
  if (g_buzz_level == MICBAND_BUZZER_OFF) {
    rt_mutex_release(g_buzz_mutex);
    return 0;
  }

  /* 额外合并同时到达的 repair 请求；同一次双击事件在 app 层只提交一次，
   * 不依赖本播放窗口去重。新 repair 不走普通 FIFO：立即抢占当前低优先级
   * 提示，并丢弃已排队的普通提示，因此即使队列满也不会吞掉 repair。 */
  if (pattern == MICBAND_BUZZ_REPAIR && g_buzz_current_valid &&
      g_buzz_current.pattern == MICBAND_BUZZ_REPAIR) {
    const uint32_t active_seq = g_buzz_current.seq;
    LOG_I("buzz repair coalesced seq=%lu source=%s",
          (unsigned long)active_seq, source ? source : "unknown");
    rt_mutex_release(g_buzz_mutex);
    return active_seq;
  }

  g_buzz_next_seq += 1u;
  if (g_buzz_next_seq == 0) g_buzz_next_seq = 1;
  MicbandBuzzRequest request = {pattern, source ? source : "unknown", g_buzz_next_seq};
  if (pattern == MICBAND_BUZZ_REPAIR) {
    if (g_buzz_current_valid) {
      LOG_I("buzz preempt seq=%lu pattern=%s by repair seq=%lu",
            (unsigned long)g_buzz_current.seq,
            buzz_pattern_name(g_buzz_current.pattern),
            (unsigned long)request.seq);
      rt_timer_stop(g_buzz_timer);
      (void)buzz_tone(false);
    }
    if (g_buzz_queue_count > 0) {
      LOG_I("buzz repair dropped queued=%u", (unsigned)g_buzz_queue_count);
    }
    g_buzz_current_valid = false;
    g_buzz_step = RT_NULL;
    g_buzz_tone_on = false;
    g_buzz_queue_head = 0;
    g_buzz_queue_count = 0;
    buzz_start_locked(&request);
  } else if (!g_buzz_current_valid) {
    buzz_start_locked(&request);
  } else if (g_buzz_queue_count < MICBAND_BUZZ_QUEUE_CAPACITY) {
    const uint8_t tail = (uint8_t)((g_buzz_queue_head + g_buzz_queue_count) %
                                   MICBAND_BUZZ_QUEUE_CAPACITY);
    g_buzz_queue[tail] = request;
    g_buzz_queue_count += 1u;
    LOG_I("buzz queued seq=%lu ms=%lu pattern=%s source=%s depth=%u",
          (unsigned long)request.seq,
          (unsigned long)rt_tick_get_millisecond(),
          buzz_pattern_name(pattern), request.source, (unsigned)g_buzz_queue_count);
  } else {
    LOG_W("buzz drop seq=%lu ms=%lu pattern=%s source=%s reason=queue-full",
          (unsigned long)request.seq,
          (unsigned long)rt_tick_get_millisecond(),
          buzz_pattern_name(pattern), request.source);
    request.seq = 0;
  }
  rt_mutex_release(g_buzz_mutex);
  return request.seq;
}

void micband_sf32_buzzer_play_tagged(MicbandBuzzPattern pattern, const char *source) {
  (void)buzz_submit(pattern, source);
}

void micband_sf32_buzzer_play(MicbandBuzzPattern pattern) {
  micband_sf32_buzzer_play_tagged(pattern, "legacy");
}

void micband_sf32_buzzer_play_blocking_tagged(MicbandBuzzPattern pattern,
                                              const char *source) {
  const uint32_t seq = buzz_submit(pattern, source);
  /* 单个 pattern <1s；队列最坏约8s，10s兜底防异常卡死。 */
  for (int i = 0; seq != 0 && i < 500 && g_buzz_last_completed_seq < seq; ++i) {
    rt_thread_mdelay(20);
  }
  buzz_tone(false); /* 兜底静音 */
}

void micband_sf32_buzzer_play_blocking(MicbandBuzzPattern pattern) {
  micband_sf32_buzzer_play_blocking_tagged(pattern, "legacy-blocking");
}

#ifdef RT_USING_FINSH
#include <finsh.h>
static int buzz(int argc, char **argv) {
  if (!micband_sf32_buzzer_init()) {
    rt_kprintf("buzzer init failed\n");
    return -1;
  }
  const int n = argc > 1 ? atoi(argv[1]) : 0;
  rt_kprintf("buzz pattern %d\n", n);
  micband_sf32_buzzer_play_tagged((MicbandBuzzPattern)n, "shell");
  return 0;
}
MSH_CMD_EXPORT(buzz, buzzer test: buzz [0-7]);
#endif

#endif /* MICBAND_HW_V2 */
