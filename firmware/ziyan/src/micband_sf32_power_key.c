/*
 * 方屏和圆屏共用 PA34. 驱动判定手势后由应用分配单击用途.
 *
 *   单击(40ms <= 按住时间 < 800ms) 通常切换录音标记.
 *   单击优先确认配对, V2 还可隐藏设备号. 已消费的点击不切换录音.
 *   快速双击清配对并恢复广播. 按住满 6s 请求重启.
 *   不足 40ms 或达到 800ms 但不足 6s 的按压不作点击处理.
 *
 * GPIO IRQ 只采集“电平 + 时刻”并唤醒专用 worker。去抖、手势判定、日志和
 * app 回调都在 worker 上下文执行；这样 BLE 文件同步和串口刷日志再密集，也不
 * 会把阻塞操作塞进按键中断，更不会漏掉双击 repair。
 */

#include <rtthread.h>
#include <rtdevice.h>
#include <rthw.h>

#include "micband_sf32_platform.h"
#include "micband_charge_diag.h"
#include "bf0_hal.h"

/* Local diagnostic firmware only. Release builds keep this off even when the
 * V1 console is enabled; an explicit build flag is required because synthetic
 * double-click dispatches the real pair-reset callback. */
#ifndef MICBAND_ENABLE_LOCAL_KEY_DIAG
#define MICBAND_ENABLE_LOCAL_KEY_DIAG 0
#endif
#if MICBAND_ENABLE_LOCAL_KEY_DIAG == 1 && \
    defined(BSP_USING_BOARD_SF32LB52_MICBAND_V1) && \
    !defined(MICBAND_HW_V2) && defined(RT_USING_FINSH)
#define POWER_KEY_LOCAL_DIAG 1
#include <finsh.h>
#include <string.h>
#else
#define POWER_KEY_LOCAL_DIAG 0
#endif

#define POWER_KEY_PIN                 (34) /* GPIO_A34 = RT pin 34 */
#define POWER_KEY_LONG_PRESS_MS       (6000)
#define POWER_KEY_CLICK_MAX_MS        (800)
#define POWER_KEY_DOUBLE_GAP_MS       (450) /* 首击松开至第二击按下的最大间隔 */
#define POWER_KEY_DEBOUNCE_MS         (30)
#define POWER_KEY_MIN_CLICK_MS        (40)
#define POWER_KEY_DOUBLE_MIN_GAP_MS   (60)
#define POWER_KEY_LEVEL_RECONCILE_MS  (50) /* IRQ 丢沿时轮询实脚，禁止短按被拖成长按重启 */
#define POWER_KEY_CHARGING_POLL_MS    (10) /* 外接电源时覆盖最短 40ms 合法点击 */
#define POWER_KEY_EVENT_QUEUE_SIZE    (16)
/* Re-pair now stops the driver and updates the binding on the key worker.
 * Match the main thread's stack for the same filesystem and driver calls. */
#define POWER_KEY_WORKER_STACK        (6144)
#define POWER_KEY_WORKER_PRIORITY     (17)
#define POWER_KEY_WORKER_TICK         (10)
#define POWER_KEY_TAG                 "[micband] power key"

typedef struct {
  rt_tick_t tick;
  rt_uint8_t level;
} PowerKeyRawEvent;

static PowerKeyRawEvent g_power_key_events[POWER_KEY_EVENT_QUEUE_SIZE];
static volatile rt_uint8_t g_power_key_event_head;
static volatile rt_uint8_t g_power_key_event_tail;
static volatile rt_uint32_t g_power_key_event_overflow;
static rt_sem_t g_power_key_event_sem = RT_NULL;
static rt_thread_t g_power_key_worker_thread = RT_NULL;

/* 回调指针的赋值/读取在本 MCU 上是单字原子操作。回调仅在 worker 中执行。 */
static void (*g_click_handler)(void) = RT_NULL;
static void (*g_double_handler)(void) = RT_NULL;

#if POWER_KEY_LOCAL_DIAG
#define POWER_KEY_DIAG_QUEUE_SIZE 4u
#define POWER_KEY_DIAG_MAX_AGE_MS 5000u
#define POWER_KEY_DIAG_SOURCE 0x53594e54u /* "SYNT", KEY_* event c field */
typedef struct {
  rt_uint32_t id;
  rt_tick_t queued_tick;
  rt_uint8_t kind; /* 1=single, 2=double; no long/reboot command */
} PowerKeyDiagRequest;
static PowerKeyDiagRequest g_power_key_diag_queue[POWER_KEY_DIAG_QUEUE_SIZE];
static rt_uint8_t g_power_key_diag_head, g_power_key_diag_tail, g_power_key_diag_count;
static rt_uint32_t g_power_key_diag_accepted, g_power_key_diag_dispatched;
static rt_uint32_t g_power_key_diag_dispatch_single, g_power_key_diag_dispatch_double;
static rt_uint32_t g_power_key_diag_rejected, g_power_key_diag_last_id;
static int g_power_key_diag_ready, g_power_key_diag_last_result;
/* Only the key worker writes dispatch source; IRQ and shell never change it. */
static rt_uint8_t g_power_key_diag_dispatch_kind;
static rt_uint32_t g_power_key_diag_dispatch_id;
#endif

/* 以下手势状态只由 power_key_worker 读写。 */
static rt_tick_t g_press_tick;
static rt_tick_t g_first_press_tick;
static rt_tick_t g_first_release_tick;
static bool g_physical_single_dispatch;
static volatile uint32_t g_last_single_click_ms;
static int g_last_level;
static rt_tick_t g_debounce_tick;
static int g_debounce_level;
static int g_debounce_pending;
static int g_key_down;
static int g_click_pending;
static int g_double_candidate;
static int g_double_dispatch_pending;
static int g_suppress_current_press;
static int g_ignore_until_release;
static int g_long_fired;
/* 由 poll_charging_chip 更新, 控制插电期间的 10ms 引脚补采样.
 * 信号量唤醒保证插拔后及时切换. */
static volatile int g_charging_live_poll;
static rt_tick_t g_charging_last_sample_tick;

void micband_sf32_power_key_set_click_handler(void (*handler)(void)) {
  g_click_handler = handler;
}

void micband_sf32_power_key_set_double_click_handler(void (*handler)(void)) {
  g_double_handler = handler;
}

void micband_sf32_power_key_set_charging(bool charging) {
  const int enabled = charging ? 1 : 0;
  if (g_charging_live_poll == enabled) return;
  g_charging_live_poll = enabled;
  g_charging_last_sample_tick = enabled ? rt_tick_get() : 0;
  if (g_power_key_event_sem) rt_sem_release(g_power_key_event_sem);
}

static rt_tick_t power_key_ms_to_tick(uint32_t ms) {
  rt_tick_t ticks = rt_tick_from_millisecond(ms);
  return ticks == 0 ? 1 : ticks;
}

static unsigned long power_key_tick_to_ms(rt_tick_t ticks) {
  return (unsigned long)(((rt_uint64_t)ticks * 1000u) / RT_TICK_PER_SECOND);
}

uint32_t micband_sf32_power_key_last_single_click_ms(void) {
  return g_last_single_click_ms;
}

bool micband_sf32_power_key_single_press_ms(uint32_t *pressed_ms) {
  if (!g_physical_single_dispatch || !pressed_ms) return false;
  *pressed_ms = (uint32_t)power_key_tick_to_ms(g_first_press_tick);
  return true;
}

static void power_key_clear_gesture(void) {
  g_key_down = 0;
  g_click_pending = 0;
  g_double_candidate = 0;
  g_double_dispatch_pending = 0;
  g_suppress_current_press = 0;
  g_long_fired = 0;
}

static void power_key_resync_from_pin(const char *reason) {
  const int level = rt_pin_read(POWER_KEY_PIN) ? 1 : 0;
  power_key_clear_gesture();
  g_last_level = level;
  g_debounce_pending = 0;
  /* 若初始化时实体键已按下，不把“半次按压”误算为点击或长按；等松开归零。 */
  g_ignore_until_release = level != 0;
  rt_kprintf(POWER_KEY_TAG " state resynced (%s, level=%d%s)\n",
             reason ? reason : "unknown", level,
             g_ignore_until_release ? ", wait-release" : "");
}

static void power_key_dispatch_single(void) {
#if POWER_KEY_LOCAL_DIAG
  const int synthetic = g_power_key_diag_dispatch_kind == 1;
#endif
#if POWER_KEY_LOCAL_DIAG
  if (synthetic) {
    micband_diag_event(MICBAND_DIAG_KEY_SINGLE, g_power_key_diag_dispatch_id,
                      rt_tick_get(), POWER_KEY_DIAG_SOURCE);
  } else
#endif
  {
    if (!g_click_pending) return;
    g_physical_single_dispatch = true;
    g_last_single_click_ms = (uint32_t)power_key_tick_to_ms(g_first_release_tick);
    micband_diag_event(MICBAND_DIAG_KEY_SINGLE, g_first_release_tick, g_key_down, 0);
    g_click_pending = 0;
  }
  /* 按键反馈必须先于串口诊断。UART 堵塞不能把速记亮圈挡在日志之后。 */
  if (g_click_handler) g_click_handler();
  g_physical_single_dispatch = false;
#if POWER_KEY_LOCAL_DIAG
  if (synthetic) {
    rt_kprintf(POWER_KEY_TAG " synthetic single id=%lu (not a GPIO gesture)\n",
               (unsigned long)g_power_key_diag_dispatch_id);
  } else
#endif
  {
    rt_kprintf(POWER_KEY_TAG " single click dispatched\n");
  }
}

static void power_key_dispatch_double(void) {
#if POWER_KEY_LOCAL_DIAG
  if (g_power_key_diag_dispatch_kind == 2) {
    micband_diag_event(MICBAND_DIAG_KEY_DOUBLE, g_power_key_diag_dispatch_id,
                      rt_tick_get(), POWER_KEY_DIAG_SOURCE);
    rt_kprintf(POWER_KEY_TAG " synthetic double id=%lu -> pair reset (not GPIO)\n",
               (unsigned long)g_power_key_diag_dispatch_id);
  } else
#endif
  {
    if (!g_double_dispatch_pending) return;
    g_double_dispatch_pending = 0;
  }
  if (g_double_handler) g_double_handler();
}

extern void drv_reboot(void);

static void power_key_dispatch_long(void) {
  if (!g_key_down || g_long_fired) return;
  /* 最终重启前必须以实体脚仍为高为准。充电/刷屏繁忙时若 GPIO 松手沿漏掉，
   * RAM 里的 g_key_down 会一直为真；旧逻辑会在 6s 后把一次普通点击误判为
   * 长按并重启。这里是不可绕过的安全门，宁可吞掉一次异常手势，也不能
   * 仅凭缓存状态重启整机。 */
  if (rt_pin_read(POWER_KEY_PIN) == 0) {
    micband_diag_event(MICBAND_DIAG_KEY_REJECT, 4,
                      power_key_tick_to_ms(rt_tick_get() - g_press_tick),
                      rt_tick_get());
    rt_kprintf(POWER_KEY_TAG " missed release recovered before long-press reboot\n");
    power_key_resync_from_pin("long-press-live-low");
    return;
  }
  /* 松手沿正在 30ms 稳定判定时，不能在长按截止点误重启。 */
  if (g_debounce_pending && !g_debounce_level &&
      rt_pin_read(POWER_KEY_PIN) == 0) {
    return;
  }
  g_long_fired = 1;
  micband_diag_event(MICBAND_DIAG_KEY_LONG, g_press_tick, rt_tick_get(), 0);
  g_click_pending = 0;
  g_double_candidate = 0;
  rt_kprintf(POWER_KEY_TAG " long press %dms -> reboot\n",
             POWER_KEY_LONG_PRESS_MS);
  /* 按键主动重启不计入 boot guard 的异常启动次数。 */
  micband_sf32_power_boot_guard_clear();
  rt_thread_mdelay(50);
  drv_reboot();
}

/* edge_before=true 时，恰好在 450ms 到达的第二次 DOWN 仍算双击，因此单击
 * 只在“严格超过”窗口后先派发；无边沿的超时唤醒则在 >=450ms 派发。 */
static void power_key_dispatch_due(rt_tick_t now, int edge_before) {
  if (g_key_down && !g_long_fired &&
      (now - g_press_tick) >= power_key_ms_to_tick(POWER_KEY_LONG_PRESS_MS)) {
    power_key_dispatch_long();
  }
  if (g_click_pending) {
    const rt_tick_t elapsed = now - g_first_release_tick;
    const rt_tick_t window = power_key_ms_to_tick(POWER_KEY_DOUBLE_GAP_MS);
    /* 第二次 DOWN 已在窗口内到达、正在做稳定判定时，先等 30ms 去抖结果，
     * 不能抢先把首击派发出去。若它弹回，pending 会取消并正常派发单击。 */
    const int second_down_debouncing =
        g_debounce_pending && g_debounce_level &&
        (g_debounce_tick - g_first_release_tick) <= window;
    if (second_down_debouncing) return;
    if (elapsed > window || (!edge_before && elapsed >= window)) {
      power_key_dispatch_single();
    }
  }
}

static void power_key_process_edge(const PowerKeyRawEvent *event) {
  const int level = event->level ? 1 : 0;
  const rt_tick_t now = event->tick;
  micband_diag_event(MICBAND_DIAG_KEY_STABLE, level, now,
      (g_click_pending ? 1u : 0u) | (g_ignore_until_release ? 2u : 0u));

  /* 初始化时若键已按下，只等待第一次松手；此分支优先于去抖，避免刚启动
   * 30ms 内松手后仍永久停在 wait-release。 */
  if (g_ignore_until_release) {
    g_last_level = level;
    if (!level) {
      g_ignore_until_release = 0;
      power_key_clear_gesture();
      rt_kprintf(POWER_KEY_TAG " initial held key released\n");
    }
    return;
  }

  g_last_level = level;

  if (level) {
    g_key_down = 1;
    g_long_fired = 0;
    g_press_tick = now;
    g_suppress_current_press = 0;

    if (g_click_pending) {
      const rt_tick_t gap = now - g_first_release_tick;
      if (gap >= power_key_ms_to_tick(POWER_KEY_DOUBLE_MIN_GAP_MS)) {
        g_click_pending = 0;
        g_double_candidate = 1;
      } else {
        /* 首击松手后的触点回弹：保留首击判别窗，并吞掉这整次伪按压。 */
        g_suppress_current_press = 1;
        micband_diag_event(MICBAND_DIAG_KEY_REJECT, 1, gap, now);
        rt_kprintf(POWER_KEY_TAG " down ignored (bounce after release)\n");
        return;
      }
    }
    rt_kprintf(POWER_KEY_TAG " down\n");
    return;
  }

  if (!g_key_down) return;
  g_key_down = 0;
  if (g_suppress_current_press) {
    g_suppress_current_press = 0;
    g_double_candidate = 0;
    return;
  }

  const rt_tick_t held = now - g_press_tick;
  const unsigned long held_ms = power_key_tick_to_ms(held);
  rt_kprintf(POWER_KEY_TAG " up after %lums\n", held_ms);

  if (held < power_key_ms_to_tick(POWER_KEY_MIN_CLICK_MS)) {
    micband_diag_event(MICBAND_DIAG_KEY_REJECT, 2, held_ms, now);
    /* 若第二击本身是幽灵短按，恢复首击，仍按原首击松开时刻计 450ms。 */
    if (g_double_candidate) {
      g_double_candidate = 0;
      g_click_pending = 1;
    }
    rt_kprintf(POWER_KEY_TAG " up ignored (phantom click %lums)\n", held_ms);
    return;
  }

  if (held < power_key_ms_to_tick(POWER_KEY_CLICK_MAX_MS)) {
    if (g_double_candidate) {
      g_double_candidate = 0;
      micband_diag_event(MICBAND_DIAG_KEY_DOUBLE, held_ms,
                        g_press_tick - g_first_release_tick, now);
      rt_kprintf(POWER_KEY_TAG " double click -> pair reset\n");
      g_double_dispatch_pending = 1;
    } else {
      g_click_pending = 1;
      g_first_press_tick = g_press_tick;
      g_first_release_tick = now;
    }
    return;
  }

  /* 800ms~6s 按压作废；长按回调正常情况下已在到达 6s 时执行。 */
  micband_diag_event(MICBAND_DIAG_KEY_REJECT, 3, held_ms, now);
  g_double_candidate = 0;
  g_click_pending = 0;
}

/* 原始 GPIO 沿先成为候选；电平连续稳定 30ms 才进入手势状态机。这样不会
 * 出现“短于 30ms 的最终松手沿被直接丢弃，6 秒后误判长按重启”的隐患。 */
static void power_key_process_raw_event(const PowerKeyRawEvent *event) {
  const int level = event->level ? 1 : 0;
  if (level == g_last_level) {
    g_debounce_pending = 0; /* 弹回当前稳定电平，候选作废 */
    return;
  }
  g_debounce_level = level;
  g_debounce_tick = event->tick;
  g_debounce_pending = 1;
}

static void power_key_commit_debounce_if_due(rt_tick_t now, int trust_event_stream) {
  if (!g_debounce_pending ||
      (now - g_debounce_tick) < power_key_ms_to_tick(POWER_KEY_DEBOUNCE_MS)) {
    return;
  }

  /* 若队列里已有时间更晚的沿，期间没有别的 IRQ 就足以证明候选稳定；队列
   * 排干时则读一次实脚，避免 worker 调度延迟后提交已经弹回的旧电平。 */
  if (!trust_event_stream) {
    const int live_level = rt_pin_read(POWER_KEY_PIN) ? 1 : 0;
    if (live_level != g_debounce_level) {
      g_debounce_pending = 0;
      if (live_level != g_last_level) {
        g_debounce_level = live_level;
        g_debounce_tick = now;
        g_debounce_pending = 1;
      }
      return;
    }
  }

  PowerKeyRawEvent stable = {
      .tick = g_debounce_tick,
      .level = (rt_uint8_t)g_debounce_level,
  };
  g_debounce_pending = 0;
  power_key_process_edge(&stable);
}

static int power_key_event_pop(PowerKeyRawEvent *event) {
  const rt_base_t irq = rt_hw_interrupt_disable();
  const rt_uint8_t tail = g_power_key_event_tail;
  if (tail == g_power_key_event_head) {
    rt_hw_interrupt_enable(irq);
    return 0;
  }
  *event = g_power_key_events[tail];
  g_power_key_event_tail =
      (rt_uint8_t)((tail + 1u) % POWER_KEY_EVENT_QUEUE_SIZE);
  rt_hw_interrupt_enable(irq);
  return 1;
}

static rt_uint32_t power_key_event_overflow_take(void) {
  const rt_base_t irq = rt_hw_interrupt_disable();
  const rt_uint32_t count = g_power_key_event_overflow;
  if (count != 0) {
    g_power_key_event_overflow = 0;
    /* 丢过边沿后不能继续拼旧手势；清空队列并从实体脚重新同步，防止误重启。 */
    g_power_key_event_tail = g_power_key_event_head;
  }
  rt_hw_interrupt_enable(irq);
  return count;
}

static rt_int32_t power_key_next_wait(void) {
  const rt_tick_t now = rt_tick_get();
  rt_tick_t wait = 0;
  int have_deadline = 0;

  if (g_key_down && !g_long_fired) {
    const rt_tick_t deadline = power_key_ms_to_tick(POWER_KEY_LONG_PRESS_MS);
    const rt_tick_t elapsed = now - g_press_tick;
    const rt_tick_t long_wait = elapsed >= deadline ? 1 : deadline - elapsed;
    const rt_tick_t reconcile = power_key_ms_to_tick(POWER_KEY_LEVEL_RECONCILE_MS);
    wait = long_wait < reconcile ? long_wait : reconcile;
    have_deadline = 1;
  }
  if (g_click_pending) {
    const rt_tick_t deadline = power_key_ms_to_tick(POWER_KEY_DOUBLE_GAP_MS);
    const rt_tick_t elapsed = now - g_first_release_tick;
    const rt_tick_t click_wait = elapsed >= deadline ? 1 : deadline - elapsed;
    if (!have_deadline || click_wait < wait) wait = click_wait;
    have_deadline = 1;
  }
  if (g_debounce_pending) {
    const rt_tick_t deadline = power_key_ms_to_tick(POWER_KEY_DEBOUNCE_MS);
    const rt_tick_t elapsed = now - g_debounce_tick;
    const rt_tick_t debounce_wait = elapsed >= deadline ? 1 : deadline - elapsed;
    if (!have_deadline || debounce_wait < wait) wait = debounce_wait;
    have_deadline = 1;
  }
  /* 充电/JDI 事务偶发掩蔽 PA34 的首次 DOWN 边沿。只在 VBUS 在位时 10ms
   * 轮询，覆盖 40ms 的最短合法点击；拔电后仍由 IRQ 唤醒，不增加待机功耗。 */
  if (g_charging_live_poll) {
    const rt_tick_t live_wait = power_key_ms_to_tick(POWER_KEY_CHARGING_POLL_MS);
    if (!have_deadline || live_wait < wait) wait = live_wait;
    have_deadline = 1;
  }
  return have_deadline ? (rt_int32_t)wait : RT_WAITING_FOREVER;
}

/* GPIO 中断通常会提供完整的 DOWN/UP 两个沿；但显示 DMA、充电 IRQ 或厂商
 * GPIO 栈异常时，不能假设任意一个沿永不丢失。充电期间每 10ms、按住期间每 50ms
 * 对照实体脚，缓存与实脚不一致就走原有 30ms 去抖路径补回该沿。这样首次
 * DOWN 丢失仍能单击亮圈/双击 repair，瞬态毛刺也不会直接进入手势状态机。 */
static void power_key_reconcile_live_level(rt_tick_t now) {
  if ((!g_key_down && !g_charging_live_poll) || g_debounce_pending) return;
  const int live_level = rt_pin_read(POWER_KEY_PIN) ? 1 : 0;
  const rt_tick_t previous_sample = g_charging_last_sample_tick;
  if (g_charging_live_poll) g_charging_last_sample_tick = now;
  if (live_level == g_last_level) return;
  g_debounce_level = live_level;
  /* DOWN IRQ 丢失时,真实按下发生在"上次确认低"和"本次确认高"之间。
   * 以最多 10ms 的前一采样点作保守起点，避免一个真实 40ms 最短点击因
   * 发现晚了 10ms 而被误判为 30ms 毛刺；UP 不回溯，防止虚增按住时长。 */
  g_debounce_tick = live_level && previous_sample != 0 ? previous_sample : now;
  g_debounce_pending = 1;
  micband_diag_event(MICBAND_DIAG_KEY_RAW, live_level, now, 1u);
  rt_kprintf(POWER_KEY_TAG " missed IRQ edge recovered from live pin level=%d\n",
             live_level);
  /* 看见一次漏沿就幂等重开 IRQ；拔电后恢复为纯中断驱动。 */
  rt_pin_irq_enable(POWER_KEY_PIN, PIN_IRQ_ENABLE);
}

#if POWER_KEY_LOCAL_DIAG
static void power_key_diag_consume(void) {
  PowerKeyDiagRequest request;
  const rt_base_t irq = rt_hw_interrupt_disable();
  if (g_power_key_diag_count == 0) {
    rt_hw_interrupt_enable(irq);
    return;
  }
  request = g_power_key_diag_queue[g_power_key_diag_tail];
  g_power_key_diag_tail = (g_power_key_diag_tail + 1u) % POWER_KEY_DIAG_QUEUE_SIZE;
  --g_power_key_diag_count;
  const int raw_pending = g_power_key_event_head != g_power_key_event_tail ||
                          g_power_key_event_overflow != 0;
  rt_hw_interrupt_enable(irq);

  int result = request.kind;
  if (request.kind != 1 && request.kind != 2) {
    result = -4;
  } else if ((rt_tick_t)(rt_tick_get() - request.queued_tick) >
      power_key_ms_to_tick(POWER_KEY_DIAG_MAX_AGE_MS)) {
    result = -1; /* Expired requests must not perform a surprising late repair. */
  } else if (raw_pending || g_key_down || g_click_pending || g_double_candidate ||
             g_double_dispatch_pending || g_debounce_pending || g_ignore_until_release) {
    result = -2; /* Physical input takes precedence; do not alter its state. */
  } else if ((request.kind == 1 && !g_click_handler) ||
             (request.kind == 2 && !g_double_handler)) {
    result = -3;
  }
  if (result > 0) {
    g_power_key_diag_dispatch_kind = request.kind;
    g_power_key_diag_dispatch_id = request.id;
    if (request.kind == 1) power_key_dispatch_single();
    else power_key_dispatch_double();
    g_power_key_diag_dispatch_kind = 0;
  } else {
    rt_kprintf(POWER_KEY_TAG " synthetic id=%lu rejected=%d (age=-1 busy=-2 handler=-3 kind=-4)\n",
               (unsigned long)request.id, result);
  }
  const rt_base_t done_irq = rt_hw_interrupt_disable();
  g_power_key_diag_last_id = request.id;
  g_power_key_diag_last_result = result;
  if (result > 0) {
    ++g_power_key_diag_dispatched;
    if (request.kind == 1) ++g_power_key_diag_dispatch_single;
    else ++g_power_key_diag_dispatch_double;
  } else ++g_power_key_diag_rejected;
  rt_hw_interrupt_enable(done_irq);
}
#endif

static void power_key_worker(void *parameter) {
  (void)parameter;
  for (;;) {
    (void)rt_sem_take(g_power_key_event_sem, power_key_next_wait());

    const rt_uint32_t overflow = power_key_event_overflow_take();
    if (overflow != 0) {
      micband_diag_event(MICBAND_DIAG_KEY_OVERFLOW, overflow, 0, 0);
      rt_kprintf(POWER_KEY_TAG " event queue overflow x%lu; safe resync\n",
                 (unsigned long)overflow);
      power_key_resync_from_pin("queue-overflow");
      continue;
    }

    PowerKeyRawEvent event;
    while (power_key_event_pop(&event)) {
      /* 后一个沿本身证明前一个候选电平至少稳定到了这个时刻。 */
      power_key_commit_debounce_if_due(event.tick, 1);
      if (event.level) {
        /* 恰在 450ms 到达的第二次 DOWN 要先于单击超时结算。 */
        power_key_dispatch_due(event.tick, 1);
        power_key_process_raw_event(&event);
      } else {
        /* 松手沿先成为去抖候选。否则用户在 6s 边界已松手时，
         * 还会先按旧高电平误派发长按重启。 */
        power_key_process_raw_event(&event);
        power_key_dispatch_due(event.tick, 1);
      }
    }
    power_key_commit_debounce_if_due(rt_tick_get(), 0);
    power_key_reconcile_live_level(rt_tick_get());
    /* 先排干边沿再结算超时，避免恰在 450ms 入队的第二按被抢先当成单击。 */
    power_key_dispatch_due(rt_tick_get(), 0);
    power_key_dispatch_double();
#if POWER_KEY_LOCAL_DIAG
    /* At most one local request per wake, after all physical edges/deadlines.
     * No GPIO writes, fabricated edges, debounce bypass for physical inputs,
     * or direct shell-thread business callbacks. */
    power_key_diag_consume();
#endif
  }
}

/* GPIO ISR 严禁打印、启停定时器或执行业务回调。BLE 同步期即使日志/worker
 * 很忙，中断仍能完整记录四个双击边沿，再由高优先级专用任务顺序处理。 */
static void power_key_irq(void *args) {
  (void)args;
  const PowerKeyRawEvent event = {
      .tick = rt_tick_get(),
      .level = (rt_uint8_t)(rt_pin_read(POWER_KEY_PIN) ? 1 : 0),
  };
  const rt_uint8_t head = g_power_key_event_head;
  const rt_uint8_t next =
      (rt_uint8_t)((head + 1u) % POWER_KEY_EVENT_QUEUE_SIZE);
  if (next == g_power_key_event_tail) {
    g_power_key_event_overflow += 1u;
  } else {
    g_power_key_events[head] = event;
    g_power_key_event_head = next;
  }
  /* 固定长度内存入队；不在 IRQ 做文件 I/O、打印或调度。 */
  micband_diag_event(MICBAND_DIAG_KEY_RAW, event.level, event.tick,
                    g_power_key_event_overflow);
  if (g_power_key_event_sem) rt_sem_release(g_power_key_event_sem);
}

static void power_key_init_cleanup(void) {
#if POWER_KEY_LOCAL_DIAG
  g_power_key_diag_ready = 0;
#endif
  if (g_power_key_worker_thread) {
    rt_thread_delete(g_power_key_worker_thread);
    g_power_key_worker_thread = RT_NULL;
  }
  if (g_power_key_event_sem) {
    rt_sem_delete(g_power_key_event_sem);
    g_power_key_event_sem = RT_NULL;
  }
}

int micband_power_key_init(void) {
  g_power_key_event_sem = rt_sem_create("pwrkey", 0, RT_IPC_FLAG_FIFO);
  if (!g_power_key_event_sem) {
    rt_kprintf(POWER_KEY_TAG " event semaphore create failed\n");
    return -RT_ENOMEM;
  }
  g_power_key_worker_thread = rt_thread_create(
      "pwrkey", power_key_worker, RT_NULL, POWER_KEY_WORKER_STACK,
      POWER_KEY_WORKER_PRIORITY, POWER_KEY_WORKER_TICK);
  if (!g_power_key_worker_thread) {
    rt_kprintf(POWER_KEY_TAG " worker create failed\n");
    power_key_init_cleanup();
    return -RT_ENOMEM;
  }

  /* 原理图 v1.2：SW2/MCU_PWRKEY 经 R13 5.1k 接 VSYS_3V3，R5 10k 硬件
   * 下拉，常态 0、按下 1。PA34 配置只允许本驱动拥有；其他初始化只能读取，
   * 不能再次 rt_pin_mode，否则 SDK 的 GPIO input 初始化会顺带关闭 IRQ。 */
  HAL_PIN_Set(PAD_PA34, GPIO_A34, PIN_NOPULL, 1);
  rt_pin_mode(POWER_KEY_PIN, PIN_MODE_INPUT);
  g_power_key_event_head = 0;
  g_power_key_event_tail = 0;
  g_power_key_event_overflow = 0;
  g_charging_live_poll = 0;
  g_charging_last_sample_tick = 0;
  power_key_resync_from_pin("init");

  const rt_err_t attach_ret = rt_pin_attach_irq(
      POWER_KEY_PIN, PIN_IRQ_MODE_RISING_FALLING, power_key_irq, RT_NULL);
  if (attach_ret != RT_EOK) {
    rt_kprintf(POWER_KEY_TAG " irq attach failed ret=%ld\n", (long)attach_ret);
    power_key_init_cleanup();
    return attach_ret;
  }
  const rt_err_t enable_ret =
      rt_pin_irq_enable(POWER_KEY_PIN, PIN_IRQ_ENABLE);
  if (enable_ret != RT_EOK) {
    rt_kprintf(POWER_KEY_TAG " irq enable failed ret=%ld\n", (long)enable_ret);
    rt_pin_detach_irq(POWER_KEY_PIN);
    power_key_init_cleanup();
    return enable_ret;
  }
  const rt_err_t startup_ret = rt_thread_startup(g_power_key_worker_thread);
  if (startup_ret != RT_EOK) {
    rt_kprintf(POWER_KEY_TAG " worker startup failed ret=%ld\n", (long)startup_ret);
    rt_pin_irq_enable(POWER_KEY_PIN, PIN_IRQ_DISABLE);
    rt_pin_detach_irq(POWER_KEY_PIN);
    power_key_init_cleanup();
    return startup_ret;
  }

  rt_kprintf(POWER_KEY_TAG
             " armed (pin=PA%d level=%d, worker-prio=%d, double-gap=%dms, "
             "long-press=%dms)\n",
             POWER_KEY_PIN, g_last_level, POWER_KEY_WORKER_PRIORITY,
             POWER_KEY_DOUBLE_GAP_MS, POWER_KEY_LONG_PRESS_MS);
#if POWER_KEY_LOCAL_DIAG
  g_power_key_diag_ready = 1;
#endif
  return RT_EOK;
}
INIT_APP_EXPORT(micband_power_key_init);

#if POWER_KEY_LOCAL_DIAG
static int mbkey(int argc, char **argv) {
  if (argc != 2 || !argv || !argv[1]) {
    rt_kprintf("mbkey single|double|status (local synthetic test; double clears pairing only)\n");
    return -RT_ERROR;
  }
  if (strcmp(argv[1], "status") == 0) {
    const rt_base_t irq = rt_hw_interrupt_disable();
    const int ready = g_power_key_diag_ready;
    const unsigned queued = g_power_key_diag_count;
    const rt_uint32_t accepted = g_power_key_diag_accepted;
    const rt_uint32_t single = g_power_key_diag_dispatch_single;
    const rt_uint32_t double_click = g_power_key_diag_dispatch_double;
    const rt_uint32_t rejected = g_power_key_diag_rejected;
    const rt_uint32_t last_id = g_power_key_diag_last_id;
    const int last_result = g_power_key_diag_last_result;
    rt_hw_interrupt_enable(irq);
    rt_kprintf("[mbkey] synthetic ready=%d pending=%u accepted=%lu rejected=%lu\n",
               ready, queued, (unsigned long)accepted, (unsigned long)rejected);
    rt_kprintf("[mbkey] synthetic dispatch_single=%lu dispatch_double=%lu last_id=%lu result=%d\n",
               (unsigned long)single, (unsigned long)double_click,
               (unsigned long)last_id, last_result);
    return RT_EOK;
  }
  const rt_uint8_t kind = strcmp(argv[1], "single") == 0 ? 1u :
                         strcmp(argv[1], "double") == 0 ? 2u : 0u;
  if (!kind) {
    rt_kprintf("[mbkey] rejected: only single, double, status are supported\n");
    return -RT_ERROR;
  }
  const rt_base_t irq = rt_hw_interrupt_disable();
  if (!g_power_key_diag_ready || !g_power_key_worker_thread || !g_power_key_event_sem ||
      (kind == 1 ? !g_click_handler : !g_double_handler) ||
      g_power_key_diag_count >= POWER_KEY_DIAG_QUEUE_SIZE) {
    ++g_power_key_diag_rejected;
    rt_hw_interrupt_enable(irq);
    rt_kprintf("[mbkey] synthetic rejected: worker/handler not ready or queue full\n");
    return -RT_ERROR;
  }
  const rt_uint32_t id = ++g_power_key_diag_accepted;
  PowerKeyDiagRequest *request = &g_power_key_diag_queue[g_power_key_diag_head];
  request->id = id;
  request->kind = kind;
  request->queued_tick = rt_tick_get();
  g_power_key_diag_head = (g_power_key_diag_head + 1u) % POWER_KEY_DIAG_QUEUE_SIZE;
  ++g_power_key_diag_count;
  rt_hw_interrupt_enable(irq);
  rt_kprintf("[mbkey] synthetic queued id=%lu kind=%s; observe worker result\n",
             (unsigned long)id, argv[1]);
  rt_sem_release(g_power_key_event_sem);
  return RT_EOK;
}
MSH_CMD_EXPORT(mbkey, Local synthetic key diagnostic single double status);
#endif
