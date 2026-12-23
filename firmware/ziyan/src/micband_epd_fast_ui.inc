/* Private GDEH0154E01 trial: only known black/white endpoints may be driven. */
#include "micband_epd_adaptive_glyphs.h"
#include "micband_pair_qr.h"
#include "micband_epd_fast_wave.h"

#define EPD_FAST_GAP_MS 250u
static uint8_t g_epd_fast_lut[MICBAND_EPD_WAVE_BYTES];
static uint8_t g_epd_fast_white_erase[MICBAND_EPD_WAVE_BYTES];
static bool g_epd_fast_loaded;
static uint32_t g_epd_fast_source_crc;

/* Keep the two bends readable without solid clusters at the bottom. */
static const uint16_t g_epd_fast_w_shape[EPD_ADAPTIVE_WARNING_HEIGHT] = {
  0x1002,0x0000,0x0800,0x0001,0x1000,0x0000,0x0002,0x0804,
  0x1040,0x0002,0x1040,0x1080,0x0042,0x1080,0x1042,0x0884,
  0x0528,0x0110,0x0210,
};

static bool epd_fast_id_dot(unsigned x, unsigned y, uint8_t cell) {
  if (!cell) return false;
  /* Keep every font cell, with a second dot where hex digits need separation. */
  static const uint8_t double_dot[7] = {0x11u,0x01u,0x14u,0x0fu,0x12u,0x10u,0x19u};
  const unsigned col = ((cell - 1u) % 35u) % 5u, row = ((cell - 1u) % 35u) / 5u;
  const unsigned dx = (x - EPD_ADAPTIVE_ID_INK_X) % EPD_ADAPTIVE_ID_GLYPH_STRIDE;
  const unsigned px = (2u * col + 1u) * EPD_ADAPTIVE_ID_GLYPH_WIDTH / 10u;
  const unsigned py = EPD_ADAPTIVE_ID_INK_Y + row * EPD_ADAPTIVE_ID_GLYPH_HEIGHT / 7u +
                      (row == 6u ? 1u : 0u);
  return dx == px && (y == py || (y == py + 1u && (double_dot[row] & (1u << col))));
}

static bool epd_fast_ink(unsigned x, unsigned y, const EpdFastUi *state) {
  const unsigned area = epd_adaptive_potential(x, y);
  if (area == EPD_ADAPTIVE_AREA_WARNING)
    return state->warning &&
        (g_epd_fast_w_shape[y - EPD_ADAPTIVE_WARNING_Y] &
         (1u << (x - EPD_ADAPTIVE_WARNING_X))) != 0u;
  if (area == EPD_ADAPTIVE_AREA_CHARGE)
    return ((x | y) & 1u) == 0u && state->charge &&
        epd_adaptive_cell(x, y, state->charge, false, NULL);
  if (area == EPD_ADAPTIVE_AREA_ID)
    return state->id[0] && epd_fast_id_dot(x, y, epd_adaptive_id_cell_validated(x, y, state->id));
  return false;
}

static unsigned epd_fast_base_color(unsigned x, unsigned y) {
  return (g_epd_presented[y * (MICBAND_EPD_WIDTH / 2u) + x / 2u] >>
          (x & 1u ? 0u : 4u)) & 15u;
}

static bool epd_fast_id_ink_available(const EpdFastUi *state) {
  if (!state->id[0]) return false;
  for (unsigned y = EPD_ADAPTIVE_ID_INK_Y; y < EPD_ADAPTIVE_ID_INK_Y + EPD_ADAPTIVE_ID_INK_HEIGHT; ++y)
    for (unsigned x = EPD_ADAPTIVE_ID_INK_X; x < EPD_ADAPTIVE_ID_INK_X + EPD_ADAPTIVE_ID_INK_WIDTH; ++x)
      if (epd_fast_ink(x, y, state) && epd_fast_base_color(
          MICBAND_EPD_WIDTH - 1u - x, MICBAND_EPD_HEIGHT - 1u - y) <= MICBAND_EPD_WHITE) return true;
  return false;
}


/* Both waveforms are computed from micband_epd_fast_wave_params.h on first use.
 * A profile that is not charge balanced builds nothing and leaves the path disabled. */
static bool epd_fast_load_locked(void) {
  if (g_epd_fast_loaded) return true;
  g_epd_fast_loaded =
      micband_epd_wave_build(g_epd_fast_lut, &k_epd_wave_normal) &&
      micband_epd_wave_build(g_epd_fast_white_erase, &k_epd_wave_white_erase);
  LOG_I("EPDFAST profile computed valid=%u", (unsigned)g_epd_fast_loaded);
  return g_epd_fast_loaded;
}

static bool epd_fast_target(EpdFastUi *target, uint8_t charge, bool warning, const char *id) {
  if (charge > 2u) return false;
  memset(target, 0, sizeof(*target));
  target->charge = charge;
  target->warning = warning;
  if (!id || !*id) return true;
  for (unsigned i = 0; i < 4; ++i) {
    const char c = id[i];
    if (c >= '0' && c <= '9') target->id[i] = c;
    else if (c >= 'A' && c <= 'F') target->id[i] = c;
    else if (c >= 'a' && c <= 'f') target->id[i] = (char)(c - 'a' + 'A');
    else return false;
  }
  return id[4] == '\0';
}

static bool epd_fast_active(const EpdFastUi *state) {
  return state->charge || state->warning || state->id[0];
}

static unsigned epd_fast_capabilities(void) {
  return g_epd_fast_base ? 7u : 0u;
}

static bool epd_fast_mask_row(uint8_t row[MICBAND_EPD_WIDTH], unsigned y,
                              const EpdFastUi *state) {
  memset(row, 0, MICBAND_EPD_WIDTH);
  if (!epd_fast_active(state)) return true;
  for (unsigned x = 0; x < MICBAND_EPD_WIDTH; ++x) {
    if (!epd_fast_ink(MICBAND_EPD_WIDTH - 1u - x, MICBAND_EPD_HEIGHT - 1u - y, state))
      continue;
    const unsigned base = epd_fast_base_color(x, y);
    /* Note: no calibrated return to arbitrary native colour. Leave it alone. */
    if (base > MICBAND_EPD_WHITE) continue;
    row[x] = base == MICBAND_EPD_BLACK ? 1u : 2u;
  }
  return true;
}

enum {
  EPD_FAST_WHITE_ERASE = 1u,
  EPD_FAST_BLACK_SHOW = 2u,
};

/* Selector 1 is shared by white restoration and black-background show. */
static int epd_fast_delta_row(uint8_t out[MICBAND_EPD_WIDTH / 2u], unsigned y,
                              const EpdFastUi *previous, const EpdFastUi *next,
                              unsigned *roles) {
  uint8_t old[MICBAND_EPD_WIDTH], desired[MICBAND_EPD_WIDTH];
  if (!epd_fast_mask_row(old, y, previous) || !epd_fast_mask_row(desired, y, next)) return -1;
  memset(out, 0, MICBAND_EPD_WIDTH / 2u);
  int changed = 0;
  for (unsigned x = 0; x < MICBAND_EPD_WIDTH; ++x) {
    if (!old[x] && !desired[x]) continue;
    const unsigned shift = x & 1u ? 0u : 4u;
    const unsigned base =
        (g_epd_presented[y * (MICBAND_EPD_WIDTH / 2u) + x / 2u] >> shift) & 15u;
    const uint8_t show = base == MICBAND_EPD_BLACK ? 1u :
                         base == MICBAND_EPD_WHITE ? 2u : 0u;
    if (!show || (old[x] && old[x] != show) || (desired[x] && desired[x] != show)) return -1;
    if (old[x] == desired[x]) continue;
    const uint8_t code = desired[x] ? show : (uint8_t)(3u - show);
    if (roles && code == 1u)
      *roles |= desired[x] ? EPD_FAST_BLACK_SHOW : EPD_FAST_WHITE_ERASE;
    out[x / 2u] |= (uint8_t)(code << shift);
    ++changed;
  }
  return changed;
}


static bool epd_fast_cycle(const char *stage, uint32_t timeout) {
  const uint32_t begin = rt_tick_get_millisecond();
  while (!epd_busy_now() && rt_tick_get_millisecond() - begin < 1000u) rt_thread_mdelay(1);
  return epd_busy_now() && epd_wait_ready(stage, timeout);
}

/* Existing transaction and power fencing, with an explicit LUT for the pass. */
static bool epd_fast_pulse_locked(const EpdFastUi *next, bool *hibernate,
                                  const uint8_t *lut) {
  if (micband_sf32_power_orderly_shutdown_in_progress() || (!g_epd_asleep && epd_busy_now())) return false;
  if (g_epd_asleep) {
    if (!epd_hw_reset("ui-wake") || !epd_send_init_seq()) return false;
    g_epd_asleep = false;
  }
  g_epd_fast_config = true;
  static const uint8_t cmd[] = {0x30, 0x41, 0xe0, 0xe6};
  static const uint8_t val[] = {0x04, 0x00, 0x02, 0x19};
  static const uint8_t psr[] = {0x0f, 0xa9};
  for (unsigned i = 0; i < sizeof(cmd); ++i) {
    if (!epd_cmd_data(cmd[i], &val[i], 1)) return false;
  }
  if (!epd_cmd_data(0x00, psr, sizeof(psr)) ||
      !epd_cmd_data(0x20, lut, sizeof(g_epd_fast_lut)) ||
      !epd_write_cmd(0x10) || !epd_wait_ready("ui-dtm", MICBAND_EPD_WAIT_DTM_MS)) return false;
  uint8_t row[MICBAND_EPD_WIDTH / 2u];
  for (unsigned y = 0; y < MICBAND_EPD_HEIGHT; ++y) {
    if (epd_fast_delta_row(row, y, &g_epd_fast_ui, next, NULL) < 0 ||
        !epd_write_data(row, sizeof(row))) return false;
  }
  if (micband_sf32_power_orderly_shutdown_in_progress()) return false;
  const uint8_t zero = 0;
  bool drf = false;
  if (epd_cmd_data(0x04, RT_NULL, 0) && epd_fast_cycle("ui-pon", MICBAND_EPD_WAIT_PON_MS)) {
    rt_thread_mdelay(10);
    const uint32_t timeout = lut == g_epd_fast_white_erase ? 2000u : MICBAND_EPD_WAIT_DRF_MS;
    drf = epd_cmd_data(0x12, &zero, 1) && epd_fast_cycle("ui-drf", timeout);
  }
  const bool pof = epd_wait_ready("ui-drain", MICBAND_EPD_WAIT_POF_MS) &&
      epd_cmd_data(0x02, &zero, 1) && epd_fast_cycle("ui-pof", MICBAND_EPD_WAIT_POF_MS);
  if (!pof) {
    g_epd_ready = false;
    g_epd_shutdown_latched = true;
    for (unsigned pad = PAD_PA37; pad <= PAD_PA42; ++pad) HAL_PIN_Set_Analog(pad, 1);
    *hibernate = true;
    return false;
  }
  rt_thread_mdelay(20);
  const uint8_t sleep = 0xa5;
  g_epd_asleep = epd_cmd_data(0x07, &sleep, 1);
  return drf && g_epd_asleep;
}

/* Preserve pure black and white after error diffusion. Native pixels are
 * rotated 180 degrees and packed two per byte, high nibble first. */
static void epd_restore_pair_qr(const uint16_t *fb) {
  for (unsigned y = MICBAND_QR_ORIGIN; y < MICBAND_QR_ORIGIN + MICBAND_QR_SIZE; ++y) {
    const unsigned ny = MICBAND_EPD_HEIGHT - 1u - y;
    for (unsigned x = MICBAND_QR_ORIGIN; x < MICBAND_QR_ORIGIN + MICBAND_QR_SIZE; ++x) {
      const unsigned nx = MICBAND_EPD_WIDTH - 1u - x;
      const unsigned shift = (nx & 1u) ? 0u : 4u;
      const unsigned ink = fb[y * MICBAND_EPD_WIDTH + x] ? MICBAND_EPD_WHITE : MICBAND_EPD_BLACK;
      uint8_t *cell = &g_epd_frame[ny * (MICBAND_EPD_WIDTH / 2u) + nx / 2u];
      *cell = (uint8_t)((*cell & ~(15u << shift)) | (ink << shift));
    }
  }
}

static bool g_epd_fast_pair_qr;

bool micband_sf32_epd_flush_fast_ui(const uint16_t *fb, uint16_t width, uint16_t height,
                                   bool force, bool status_only, bool pair_qr, uint8_t charge,
                                   bool warning, const char *id) {
  EpdFastUi next;
  g_epd_last_result = MICBAND_SF32_EPD_UNSUPPORTED;
  if (!fb || width != MICBAND_EPD_WIDTH || height != MICBAND_EPD_HEIGHT ||
      (pair_qr && id && id[0]) || !epd_fast_target(&next, charge, warning, id)) return false;
  if (!epd_mutex_ensure() || rt_mutex_take(g_epd_mutex, rt_tick_from_millisecond(100)) != RT_EOK) {
    g_epd_last_result = MICBAND_SF32_EPD_LOCK_BUSY;
    return false;
  }
  bool hibernate = false;
  if (g_epd_shutdown_latched || micband_sf32_power_orderly_shutdown_in_progress()) goto done;
  epd_dither_frame(fb);
  if (pair_qr) epd_restore_pair_qr(fb);
  const uint32_t original_crc = epd_crc32(g_epd_frame, sizeof(g_epd_frame));
  uint32_t now = rt_tick_get_millisecond();
  if (!g_epd_panel_content_known || !g_epd_fast_base ||
      pair_qr != g_epd_fast_pair_qr || original_crc != g_epd_fast_source_crc) {
    /* Never use an event-triggered fallback to clean up an uncertain overlay. */
    if (status_only || g_epd_fast_fault) {
      LOG_W("EPDFAST rejected known=%u foundation=%u fault=%u wallpaper_match=%u",
            (unsigned)g_epd_panel_content_known, (unsigned)g_epd_fast_base,
            (unsigned)g_epd_fast_fault, (unsigned)(original_crc == g_epd_fast_source_crc));
      goto done;
    }
    if (!force && g_epd_flush_count && now - g_epd_last_flush_ms < MICBAND_EPD_MIN_REFRESH_MS) {
      g_epd_retry_due_ms = g_epd_last_flush_ms + MICBAND_EPD_MIN_REFRESH_MS;
      g_epd_last_result = MICBAND_SF32_EPD_THROTTLED;
      goto done;
    }
    /* Do not reserve glyph pixels in a user's wallpaper. */
    const uint32_t crc = original_crc;
    const bool ok = epd_init_locked() && epd_refresh_locked();
    epd_record_refresh_result(ok, crc);
    if (!ok) {
      g_epd_last_result = MICBAND_SF32_EPD_IO_FAILED;
      if (!g_epd_shutdown_latched) (void)epd_recover_controller_locked();
      goto done;
    }
    g_epd_fast_source_crc = original_crc;
    g_epd_fast_pair_qr = pair_qr;
    g_epd_fast_base = true;
    LOG_I("EPDFAST foundation softdots base=%08lx source=%08lx caps=%u reserved=0 stock=%lu",
          (unsigned long)crc, (unsigned long)original_crc,
          epd_fast_capabilities(), (unsigned long)g_epd_flush_count);
    now = rt_tick_get_millisecond();
  }
  const unsigned supported = epd_fast_capabilities();
  const unsigned requested = (next.charge ? 1u : 0u) |
      (next.warning ? 2u : 0u) | (next.id[0] ? 4u : 0u);
  const bool unsupported = (requested & ~supported) != 0u;
  /* An unsupported new item must not prevent a supported old item clearing. */
  if (!(supported & 1u)) next.charge = 0;
  if (!(supported & 2u)) next.warning = false;
  if (!(supported & 4u)) memset(next.id, 0, sizeof(next.id));
  const MicbandSf32EpdFlushResult success = unsupported ? MICBAND_SF32_EPD_UNSUPPORTED :
                                                        MICBAND_SF32_EPD_PRESENTED;
  if (!epd_fast_active(&next) && !epd_fast_active(&g_epd_fast_ui)) {
    g_epd_last_result = success;
    goto done;
  }
  if (!g_epd_fast_base || g_epd_fast_fault || !epd_fast_load_locked()) goto done;
  if (next.charge == g_epd_fast_ui.charge && next.warning == g_epd_fast_ui.warning &&
      memcmp(next.id, g_epd_fast_ui.id, sizeof(next.id)) == 0) {
    g_epd_last_result = success;
    goto done;
  }
  const uint32_t gap = EPD_FAST_GAP_MS;
  if (g_epd_fast_last_ms && now - g_epd_fast_last_ms < gap) {
    g_epd_retry_due_ms = g_epd_fast_last_ms + gap;
    g_epd_last_result = MICBAND_SF32_EPD_THROTTLED;
    goto done;
  }
  uint8_t row[MICBAND_EPD_WIDTH / 2u];
  unsigned changes = 0, roles = 0;
  for (unsigned y = 0; y < MICBAND_EPD_HEIGHT; ++y) {
    const int n = epd_fast_delta_row(row, y, &g_epd_fast_ui, &next, &roles);
    if (n < 0) {
      goto done;
    }
    changes += (unsigned)n;
  }
  const uint8_t *lut = g_epd_fast_lut;
  /* Keep the original single-pulse route when code 1 has both meanings. */
  const bool white_erase = roles == EPD_FAST_WHITE_ERASE;
  const bool pulse_ok = !changes || epd_fast_pulse_locked(&next, &hibernate,
      white_erase ? g_epd_fast_white_erase : lut);
  if (!pulse_ok) {
    g_epd_panel_content_known = false;
    g_epd_fast_fault = true;
    LOG_E("EPDFAST parked; no redraw");
    goto done;
  }
  if (changes) {
    g_epd_fast_last_ms = rt_tick_get_millisecond();
    g_epd_wallpaper_has_fast_marks = true;
  }
  g_epd_fast_ui = next;
  g_epd_last_result = success;
  LOG_I("EPDFAST charge=%u w=%u idshown=%u changed=%u total=%lums stock=%lu white_erase=%u",
        (unsigned)next.charge, (unsigned)next.warning, (unsigned)(next.id[0] != 0),
        changes, (unsigned long)(rt_tick_get_millisecond() - now), (unsigned long)g_epd_flush_count,
        (unsigned)white_erase);
done:;
  const bool presented = g_epd_last_result == MICBAND_SF32_EPD_PRESENTED;
  rt_mutex_release(g_epd_mutex);
  if (hibernate) micband_sf32_power_shutdown();
  return presented;
}

bool micband_sf32_epd_fast_id_state(bool *visible) {
  if (!visible || !g_epd_mutex ||
      rt_mutex_take(g_epd_mutex, rt_tick_from_millisecond(100)) != RT_EOK) return false;
  const bool known = g_epd_fast_base && g_epd_panel_content_known;
  if (known) *visible = g_epd_fast_pair_qr || epd_fast_id_ink_available(&g_epd_fast_ui);
  rt_mutex_release(g_epd_mutex);
  return known;
}
