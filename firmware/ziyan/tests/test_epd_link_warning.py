"""Exercise the V2 W policy, display thread and differential refresh without hardware."""
from pathlib import Path
import re
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()

platform = (src / "micband_sf32_platform_port.c").read_text()
epd = (src / "micband_sf32_epd.c").read_text()


def functions(source, names):
    parts = []
    for name in names.split():
        pattern = r'^(?:extern "C" |static )?\w+ ' + name + r'\([^;{}]*\)\s*\{.*?^\}'
        match = re.search(pattern, source, re.M | re.S)
        if not match:
            raise AssertionError(f"Missing production function {name}")
        parts.append(match.group())
    return "\n".join(parts) + "\n"


# Select declarations and complete functions by symbol, independent of line numbers.
env = platform.rindex("typedef struct {", 0, platform.index("} MicbandDisplayEnv;"))
display = (
    epd[epd.index("#define MICBAND_EPD_WIDTH"):epd.index("extern rt_err_t rt_hw_spi_device_attach")] +
    epd[epd.index("static const struct {"):epd.index("static bool epd_refresh_locked(")] +
    functions(epd, """
        micband_sf32_epd_last_flush_result micband_sf32_epd_retry_after_ms
        epd_refresh_locked epd_record_refresh_result
    """) +
    '#include "micband_epd_fast_ui.inc"\n' +
    functions(epd, """
        micband_sf32_epd_clean_wallpaper epd_deep_sleep_and_release_pins_locked
        micband_sf32_epd_clear_white_and_power_off
    """) +
    re.search(r"^#define MICBAND_DISPLAY_REFRESH_MS .*", platform, re.M).group() + "\n" +
    re.search(r"^#define MICBAND_RGB565.*\n.*", platform, re.M).group() + "\n" +
    platform[env:platform.index("static MicbandBleEnv g_ble;", env)] +
    "\nstatic MicbandDisplayEnv g_display;\n" +
    functions(platform, """
        micband_display_qr_ready micband_display_request_locked micband_display_request_urgent_locked
        micband_display_generation_after micband_display_generation_at_or_after
        micband_display_v2_retry_delay micband_display_v2_recovery_delay
        micband_font_row micband_display_fill_rect micband_display_text_width
        micband_display_blend_rgb565 micband_display_blend_rect
        micband_display_draw_char_blend micband_display_draw_text_blend
        micband_display_draw_pair_qr micband_display_draw_connection_overlay
        micband_display_flush_rotated micband_display_render micband_display_thread
        micband_sf32_display_set_pairing_code micband_sf32_display_show_pairable_id
        micband_sf32_display_hide_pairable_id micband_sf32_display_kick micband_sf32_display_set_charging
        micband_sf32_display_set_business_warning micband_sf32_display_set_bound_connection
    """)
)
tick = functions(app, "business_usability_tick micband_sf32_idea_recording_active")
fixture = r'''
#include <cassert>
#include <cstring>
#include "micband_button_pairing_policy.h"
#define MICBAND_HW_V2 1
static bool ota, bound = true, visible;
static bool g_pair_reset_in_progress, g_storage_ready, g_recording_ready;
static bool g_auth_session_ok;
static uint32_t g_auth_session_generation;
static unsigned paints, beeps;
extern "C" {
  extern uint32_t now_ms;
  void micband_sf32_display_set_bound_connection(bool);
  bool submit_warning(bool);
  void start_panel();
  void check_frame(bool, unsigned);
  void check_recovery();
  void check_pair_reset();
  void check_shutdown(const char *);
}
static micband_policy::BusinessUsabilityState g_business_usability = {};
struct MicbandSf32BleStatus { bool connected, notify_enabled; uint32_t conn_generation; };
static MicbandSf32BleStatus link;
extern "C" bool micband_ota_session_active() { return ota; }
static bool auth_enforced() { return bound; }
static void micband_sf32_ble_get_status(MicbandSf32BleStatus *out) { *out = link; }
static uint32_t micband_sf32_millis() { return now_ms; }
// Count even redundant requests, and read the target back from the real setter.
static void micband_sf32_display_set_business_warning(bool show) {
  ++paints;
  visible = submit_warning(show);
}
enum { MICBAND_BUZZ_WARNING };
static void micband_sf32_buzzer_play_tagged(int pattern, const char *reason) {
  assert(pattern == MICBAND_BUZZ_WARNING && !strcmp(reason, "business-unusable-120s"));
  ++beeps;
}
static void rt_kprintf(const char *) {}
'''
checks = r'''
int main(int argc, char **argv) {
  if (argc == 3 && !strcmp(argv[1], "shutdown")) {
    check_shutdown(argv[2]);
    return 0;
  }
  start_panel();
  if (argc == 2 && !strcmp(argv[1], "pair-reset")) {
    check_pair_reset();
    return 0;
  }
  micband_policy::business_usability_reset(&g_business_usability);
  business_usability_tick(); assert(!visible && paints == 0 && beeps == 0);
  g_storage_ready = true;
  link.connected = true;
  g_auth_session_ok = true;
  g_auth_session_generation = link.conn_generation = 1;
  link.notify_enabled = g_recording_ready = true;
  business_usability_tick(); assert(!visible && paints == 0);
  // Reconnect during grace, then try an unauthenticated new generation.
  now_ms = UINT32_MAX - 9000;
  link.connected = false;
  micband_sf32_display_set_bound_connection(false);
  business_usability_tick();
  now_ms += 5000;
  link.connected = true;
  micband_sf32_display_set_bound_connection(true);
  business_usability_tick(); assert(!visible && !paints && !beeps);
  check_frame(false, 0);
  now_ms = 0;
  link.connected = false;
  business_usability_tick(); assert(!visible && !paints);
  now_ms = 5000;
  link.connected = true; link.conn_generation = 2;
  business_usability_tick(); assert(!visible && !paints);
  now_ms = 9999;
  business_usability_tick(); assert(!visible && !paints);
  now_ms = 10000;
  business_usability_tick(); assert(visible && paints == 1 && beeps == 0);
  check_frame(true, 1);
  now_ms = 119999;
  business_usability_tick(); assert(visible && paints == 1 && beeps == 0);
  now_ms = 120000;
  business_usability_tick(); assert(visible && paints == 1 && beeps == 1);
  link.connected = true; link.conn_generation = 2;
  business_usability_tick(); assert(visible && paints == 1);
  // A physical reconnect cannot clear W until this generation authenticates.
  // Simulate 50 minutes without waiting in real time. No periodic repaint or beep.
  for (now_ms = 121000; now_ms <= 50u * 60000u; now_ms += 1000) {
    business_usability_tick();
    assert(visible && paints == 1 && beeps == 1);
  }
  now_ms = 50u * 60000u;
  micband_sf32_display_set_bound_connection(true);
  g_auth_session_generation = 2; link.notify_enabled = g_recording_ready = false;
  business_usability_tick(); assert(!visible && paints == 2 && beeps == 1);
  check_frame(false, 2);
  link.notify_enabled = g_recording_ready = true;
  business_usability_tick();
  now_ms += 60000;
  business_usability_tick(); assert(paints == 2 && beeps == 1);
  ota = true; link.connected = false;
  business_usability_tick(); assert(!visible && paints == 2);
  ota = false;
  now_ms = UINT32_MAX - 5000;
  business_usability_tick(); assert(!visible && paints == 2);
  now_ms += 10000;
  business_usability_tick(); assert(visible && paints == 3 && beeps == 1);
  g_pair_reset_in_progress = true;
  business_usability_tick(); assert(!visible && paints == 4);
  g_pair_reset_in_progress = false; bound = false;
  business_usability_tick(); assert(!visible && paints == 4);
  check_recovery();
}
'''
with tempfile.TemporaryDirectory(prefix="dayotag-link-warning-") as tmp:
    path = Path(tmp)
    (path / "test.cpp").write_text(fixture + tick + checks)
    (path / "warning_under_test.inc").write_text(display)
    tests = Path(__file__).resolve().parent
    subprocess.run(["cc", "-std=c11", "-Werror", "-DMICBAND_HW_V2", "-I", str(src),
                    "-I", str(tests / "wallpaper_host"), "-I", str(path), "-c",
                    str(tests / "epd_link_warning_host.c"), str(src / "micband_epd_status_patch.c"),
                    str(src / "micband_pair_qr.c")],
                   cwd=path, check=True, timeout=30)
    subprocess.run(["c++", "-std=c++11", "-Wall", "-Wextra", "-Werror", "-I", str(src),
                    "test.cpp", "epd_link_warning_host.o", "micband_epd_status_patch.o", "micband_pair_qr.o", "-o", "test"],
                   cwd=path, check=True, timeout=30)
    subprocess.run([str(path / "test")], cwd=path, check=True, timeout=10)
    subprocess.run([str(path / "test"), "pair-reset"], cwd=path, check=True, timeout=10)
    for case in ("warning", "pending-clear", "cleared", "pending-show", "charge", "full", "id",
                 "white", "black", "to-white", "to-black", "color", "qr", "failed-clear"):
        subprocess.run([str(path / "test"), "shutdown", case], cwd=path, check=True, timeout=10)
print("EPD_LINK_WARNING_HOST_PASS")
