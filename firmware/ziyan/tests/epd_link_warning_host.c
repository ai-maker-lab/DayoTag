/* Linked by test_epd_link_warning.py. Only the RTOS, artwork and device I/O
 * are simulated. The production display thread runs to its next wait. */
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "micband_sf32_platform.h"
#include "micband_epd_status_patch.h"

typedef int rt_device_t, rt_mutex_t, rt_sem_t, rt_thread_t;
struct rt_device_graphic_info { int unused; };
#define RT_NULL 0
#define RT_EOK 0
#define RT_WAITING_FOREVER -1
#define L2_RET_BSS_SECT(name)
#define LOG_I(...)
#define LOG_W(...)
#define LOG_E(...)
#define micband_diag_event(...)
#define micband_display_v2_priority(urgent) ((void)0)
enum { PAD_PA37 = 37, PAD_PA38, PAD_PA39, PAD_PA40, PAD_PA41, PAD_PA42 };
#define rt_tick_from_millisecond(ms) (ms)

uint32_t now_ms;
static bool auth_bound;
bool micband_sf32_auth_bound(void) { return auth_bound; }
bool micband_ota_session_active(void);
static unsigned wait_ms, wakes, pulses, stock;
static unsigned stock_off, released;
static bool shutting_down, fail_stock;
static bool locked[3], busy, reverse_clear, fail_drive;
static uint16_t background = 0xffff, band[240 * 16];
static uint32_t g_diag_frame_id, g_diag_submitted_lines;
static struct { char id_suffix[5]; char device_name[32]; } g_ble;

static uint32_t rt_tick_get_millisecond(void) { return now_ms; }
static void rt_thread_mdelay(unsigned ms) { now_ms += ms; }
static void rt_sem_release(rt_sem_t sem) { ++wakes; }
static void rt_sem_take(rt_sem_t sem, int ms);
static int rt_mutex_take(rt_mutex_t m, int timeout) {
  assert((m == 1 || m == 2) && !locked[m]);
  locked[m] = true;
  return RT_EOK;
}
static void rt_mutex_release(rt_mutex_t m) {
  assert(locked[m]);
  locked[m] = false;
}

bool micband_sf32_app_wallpaper_cleanup_allowed(void) { return false; }
bool micband_sf32_power_orderly_shutdown_in_progress(void) { return shutting_down; }
void micband_sf32_power_shutdown(void) { abort(); }
bool micband_sf32_storage_open_read(const char *path, MicbandSf32File *f) { return false; }
int32_t micband_sf32_storage_read(MicbandSf32File *f, void *p, size_t n) { abort(); }
bool micband_sf32_storage_close(MicbandSf32File *f) { abort(); }
static bool epd_mutex_ensure(void) { return true; }
static bool epd_init_locked(void) { return true; }
static void HAL_PIN_Set_Analog(unsigned pin, int enable) {
  assert(shutting_down && locked[2] && enable == 1 && pin == PAD_PA37 + released);
  ++released;
}
static bool epd_recover_controller_locked(void) { abort(); }
static bool epd_busy_now(void) { return busy; }
static bool epd_hw_reset(const char *reason) { return true; }
static bool epd_send_init_seq(void) { return true; }
static bool epd_write_cmd(unsigned cmd) { return true; }
static bool epd_write_data(const void *data, unsigned n) { return true; }
static bool epd_cmd_data(unsigned cmd, const void *data, unsigned n) {
  busy = cmd == 0x12 || cmd == 4 || cmd == 2;
  return true;
}
static bool epd_wait_ready(const char *stage, unsigned timeout) {
  busy = false;
  if (!strcmp(stage, "drf")) {
    ++stock;
    return !fail_stock;
  }
  if (!strcmp(stage, "pof")) ++stock_off;
  if (strcmp(stage, "ui-drf")) return true;
  ++pulses;
  if (reverse_clear) {
    reverse_clear = false;
    micband_sf32_display_set_business_warning(true);
  }
  return !fail_drive;
}

static void micband_display_render_wallpaper(const MicbandSf32WallpaperStatus *wallpaper) {
  for (unsigned i = 0; i < sizeof(band) / sizeof(band[0]); ++i) band[i] = background;
}
static const char *expected_code = "";
static void micband_display_draw_connection_overlay(const char *text, const char *hint);
static void micband_display_render_connection_overlay(const char *text, const char *hint) {
  assert(!strcmp(text, expected_code));
  micband_display_draw_connection_overlay(text, hint);
}
static bool micband_display_wait_lcd_ready(void) { abort(); }
static bool micband_display_flush_band(unsigned y, unsigned lines) { abort(); }
static void micband_display_fill_ring(int width, uint16_t color) { abort(); }

#include "warning_under_test.inc"

static void rt_sem_take(rt_sem_t sem, int ms) {
  assert(!locked[1] && !locked[2]);
  wait_ms = ms;
  g_display.running = false;
}
static void render(void) {
  g_display.running = true;
  micband_display_thread(NULL);
  assert(!g_display.frame_in_progress);
  g_display.running = true;
}

bool submit_warning(bool show) {
  micband_sf32_display_set_business_warning(show);
  return g_display.business_warning_visible;
}

void check_frame(bool warning, unsigned expected_pulses) {
  render();
  assert(stock == 1 && pulses == expected_pulses);
  if (!expected_pulses) assert(g_diag_frame_id == 1);
  assert(g_epd_panel_content_known && g_epd_fast_ui.warning == warning);
  assert(!g_display.status_dirty && g_display.presented_generation == g_display.desired_generation);
}

void start_panel(void) {
  g_display.mutex = 1;
  g_epd_mutex = 2;
  g_epd_ready = true;
  g_display.render_sem = 1;
  g_display.available = g_display.rotate = g_display.wallpaper.active = true;
  g_display.width = g_display.height = 240;
  g_display.buffer = band;
  g_display.buffer_lines = 16;
  micband_display_request_locked(MICBAND_DISPLAY_REASON_BOOT, true);
  check_frame(false, 0);
  micband_sf32_display_set_bound_connection(true);
}

static void power_off_twice(bool refresh) {
  const unsigned before = stock, fast = pulses;
  shutting_down = true;
  assert(micband_sf32_epd_clear_white_and_power_off() == !fail_stock);
  assert(stock == before + refresh && stock_off == stock);
  assert(g_epd_shutdown_latched && !g_epd_ready && g_epd_asleep && released == 6);
  if (fail_stock || g_epd_fast_fault) {
    assert(!g_epd_panel_content_known);
  } else {
    assert(g_epd_panel_content_known && !epd_fast_active(&g_epd_fast_ui));
    for (unsigned i = 0; i < sizeof(g_epd_presented); ++i) assert(g_epd_presented[i] == 0x11);
  }
  assert(micband_sf32_epd_clear_white_and_power_off());
  assert(stock == before + refresh && stock_off == stock && pulses == fast);
  assert(released == 6 && !locked[2]);
}

void check_shutdown(const char *scenario) {
  if (!strcmp(scenario, "black") || !strcmp(scenario, "to-white")) background = 0;
  if (!strcmp(scenario, "color") || !strcmp(scenario, "qr")) background = 0xf800;
  start_panel();
  bool refresh = true;
  if (!strcmp(scenario, "white") || !strcmp(scenario, "pending-show")) {
    if (!strcmp(scenario, "pending-show")) {
      assert(submit_warning(true));
      assert(g_display.status_dirty && !g_epd_fast_ui.warning);
    }
    refresh = false;
  } else if (!strcmp(scenario, "to-white") || !strcmp(scenario, "to-black")) {
    // A throttled wallpaper replaces the work buffer but never reaches the panel.
    memset(g_display_shadow, background ? 0 : 0xff, sizeof(g_display_shadow));
    assert(!micband_sf32_epd_flush_fast_ui(g_display_shadow, 240, 240, false, false, false, 0, false, NULL));
    assert(g_epd_last_result == MICBAND_SF32_EPD_THROTTLED && g_epd_frame[0] != g_epd_presented[0]);
    refresh = background == 0;
  } else if (!strcmp(scenario, "charge") || !strcmp(scenario, "full")) {
    const bool full = !strcmp(scenario, "full");
    micband_sf32_display_set_charging(true, full ? 100 : 50, full);
    check_frame(false, 1);
    assert(g_epd_fast_ui.charge == (full ? 2 : 1));
  } else if (!strcmp(scenario, "qr")) {
    strcpy(g_ble.id_suffix, "00AF");
    strcpy(g_ble.device_name, "Micband-00AF");
    micband_sf32_display_show_pairable_id();
    render();
    assert(stock == 2 && g_display.pairable_id_presented && !g_epd_fast_ui.id[0]);
    assert(!micband_sf32_epd_flush_fast_ui(g_display_shadow, 240, 240, true, false,
                                           true, 0, false, "00AF"));
    assert(g_epd_last_result == MICBAND_SF32_EPD_UNSUPPORTED && stock == 2 && !pulses);
  } else if (!strcmp(scenario, "id")) {
    memcpy(g_ble.id_suffix, "A1B2", 5);
    micband_sf32_display_show_pairable_id();
    check_frame(false, 1);
    assert(!strcmp(g_epd_fast_ui.id, "A1B2"));
  } else if (!strcmp(scenario, "black")) {
    assert(g_epd_presented[0] == 0);
  } else if (!strcmp(scenario, "color")) {
    // No reversible dots on red. Only the original non-white base needs clearing.
    assert(submit_warning(true));
    render();
    assert(g_diag_frame_id == 2 && g_epd_fast_ui.warning && !g_epd_wallpaper_has_fast_marks);
    assert(stock == 1 && pulses == 0 && g_epd_panel_content_known);
  } else {
    assert(submit_warning(true));
    check_frame(true, 1);
    if (!strcmp(scenario, "pending-clear") || !strcmp(scenario, "cleared")) {
      assert(!submit_warning(false));
      assert(g_display.status_dirty && g_epd_fast_ui.warning);
      if (!strcmp(scenario, "cleared")) {
        now_ms += 1000;
        check_frame(false, 2);
        assert(g_epd_wallpaper_has_fast_marks);
        refresh = false;
      }
    } else if (!strcmp(scenario, "failed-clear")) {
      fail_stock = true;
    } else {
      assert(!strcmp(scenario, "warning"));
    }
  }
  power_off_twice(refresh);
}

void check_pair_reset(void) {
  const uint32_t wallpaper = g_epd_fast_source_crc;
  memcpy(g_ble.id_suffix, "A1B2", 5);
  const uint32_t id_reasons = MICBAND_DISPLAY_REASON_ID | MICBAND_DISPLAY_REASON_LINK;
  micband_sf32_display_show_pairable_id();
  assert(g_display.force_refresh && g_display.urgent_generation == g_display.desired_generation);
  assert(g_display.refresh_reason_mask == id_reasons);
  check_frame(false, 1);
  assert(!strcmp(g_epd_fast_ui.id, "A1B2"));

  now_ms += 1000;
  expected_code = "012345";
  micband_sf32_display_set_pairing_code(expected_code);
  render();
  assert(stock == 2 && g_epd_fast_source_crc != wallpaper && !g_epd_fast_ui.id[0]);

  // Reset while the legacy code is still on screen. Only the ID is a fast overlay.
  now_ms += 1000;
  expected_code = "";
  micband_sf32_display_show_pairable_id();
  assert(g_display.force_refresh && g_display.urgent_generation == g_display.desired_generation);
  assert(g_display.refresh_reason_mask == (id_reasons | MICBAND_DISPLAY_REASON_PAIRING));
  render();
  assert(stock == 3 && g_epd_fast_source_crc == wallpaper);
  assert(!strcmp(g_epd_fast_ui.id, "A1B2") && pulses == 2);
  assert(g_display.presented_generation == g_display.desired_generation);

  // Only a matching, complete visual ID permits the QR foundation.
  strcpy(g_ble.id_suffix, "F000");
  strcpy(g_ble.device_name, "Micband-F000");
  micband_sf32_display_show_pairable_id();
  render();
  assert(stock == 4 && g_display.pairable_id_presented && !g_epd_fast_ui.id[0]);
  const uint32_t qr_crc = g_epd_fast_source_crc;
  assert(qr_crc != wallpaper);
  MicbandPairQr expected;
  assert(micband_pair_qr_encode(&expected, 2, "F000"));
  for (unsigned y = 47; y < 192; ++y) {
    for (unsigned x = 47; x < 192; ++x) {
      const bool dark = x >= 67 && x < 172 && y >= 67 && y < 172 &&
          micband_pair_qr_dark(&expected, (x - 67) / 5, (y - 67) / 5);
      assert(epd_fast_base_color(239 - x, 239 - y) == (dark ? 0 : 1));
    }
  }
  now_ms += 1000;
  micband_sf32_display_set_charging(true, 70, false);
  micband_sf32_display_set_business_warning(true);
  render();
  assert(stock == 4 && pulses == 3 && g_epd_fast_source_crc == qr_crc);
  assert(g_epd_fast_ui.charge == 1 && g_epd_fast_ui.warning && !g_epd_fast_ui.id[0]);
  now_ms += 1000;
  assert(micband_sf32_display_hide_pairable_id());
  render();
  assert(stock == 5 && !g_display.pairable_id_presented && g_epd_fast_source_crc == wallpaper);
  assert(!micband_sf32_display_hide_pairable_id());

  micband_sf32_display_show_pairable_id();
  render();
  assert(stock == 6 && g_epd_fast_source_crc == qr_crc);
  expected_code = "012345";
  micband_sf32_display_set_pairing_code(expected_code);
  render();
  assert(stock == 7 && !g_display.pairable_id_presented && g_epd_fast_source_crc != qr_crc);
  expected_code = "";
  micband_sf32_display_show_pairable_id();
  render();
  assert(stock == 8 && g_display.pairable_id_presented);
  auth_bound = true;
  micband_sf32_display_set_bound_connection(true);
  render();
  assert(stock == 9 && g_epd_fast_source_crc == wallpaper && !g_display.pair_qr_may_show);
  micband_sf32_display_set_bound_connection(false);
  micband_sf32_display_set_bound_connection(true);
  assert(!g_display.status_dirty && !g_display.pairable_id_requested);
}

void check_recovery(void) {
  check_frame(false, 2);
  now_ms += 1000;
  micband_sf32_display_set_business_warning(true);
  check_frame(true, 3);

  // The old clear finishes after a new W was requested. Respect the cooldown.
  now_ms += 1000;
  reverse_clear = true;
  micband_sf32_display_set_business_warning(false);
  render();
  assert(g_display.business_warning_visible && !g_epd_fast_ui.warning && pulses == 4);
  assert(g_display.status_dirty && g_display.presented_generation + 1 == g_display.desired_generation);
  assert(wait_ms == 250);
  now_ms += wait_ms;
  check_frame(true, 5);

  // A changed source cannot authorize a status-only erase or a full redraw.
  now_ms += 1000;
  background = 0;
  const unsigned shown = g_display.presented_generation;
  micband_sf32_display_set_business_warning(false);
  render();
  assert(!g_display.business_warning_visible && g_epd_fast_ui.warning && g_epd_last_result == MICBAND_SF32_EPD_UNSUPPORTED);
  assert(g_display.presented_generation == shown && g_display.desired_generation != shown);
  assert(!g_display.status_dirty && !g_display.io_recovery_scheduled);
  const unsigned frames = g_diag_frame_id, signals = wakes;
  for (unsigned i = 0; i < 100; ++i) {
    assert(wait_ms == 30000);
    now_ms += wait_ms;
    render();
  }
  background = 0xffff;
  render();
  assert(wakes == signals && g_diag_frame_id == frames && pulses == 5 && stock == 1);
  assert(g_display.presented_generation == shown && !g_display.io_recovery_scheduled);
  micband_sf32_display_set_charging(true, 50, false);
  check_frame(false, 6);
  assert(g_epd_fast_ui.charge == 1);

  // A failed pulse leaves unknown pixels. Even an independent full-frame
  // request must not override the fault latch.
  now_ms += 1000;
  micband_sf32_display_set_business_warning(true);
  check_frame(true, 7);
  now_ms += 1000;
  fail_drive = true;
  micband_sf32_display_set_business_warning(false);
  render();
  assert(pulses == 8 && g_epd_fast_fault && !g_epd_panel_content_known);
  fail_drive = false;
  const unsigned failed_frame = g_diag_frame_id;
  micband_sf32_display_kick();
  render();
  assert(g_diag_frame_id == failed_frame + 1);
  assert(pulses == 8 && stock == 1 && g_epd_fast_fault && !g_epd_panel_content_known);
  assert(g_display.presented_generation != g_display.desired_generation);
  power_off_twice(false);
}
