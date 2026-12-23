"""Host tests for boot ordering and advertising transitions, using the real tick."""
from pathlib import Path
import re
import subprocess
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
app = (src / "micband_sf32_app.cpp").read_text()
boot = app.split('extern "C" bool micband_sf32_app_init(void) {', 1)[1].split("\n}", 1)[0]
steps = ["low_battery_boot_gate();", "micband_sf32_ble_start(",
         "prepare_boot_display_auth_state();", "if (display_prepared) micband_sf32_ble_poll_control();",
         "start_prepared_boot_display();", "rt_thread_create(\"mbinit\""]
assert [boot.index(step) for step in steps] == sorted(boot.index(step) for step in steps)
port = (src / "micband_sf32_platform_port.c").read_text()
tick = re.search(r"^void micband_sf32_ble_adv_tier_tick\(bool keep_fast\) \{.*?^\}",
                 port, re.M | re.S).group()
delay = re.search(r"^#define MICBAND_ADV_SLOW_AFTER_MS .*", port, re.M).group()
fixture = r'''
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#define LOG_I(...) ((void)started)
#define LOG_W(...) ((void)0)
enum { MICBAND_ADV_IDLE, MICBAND_ADV_ACTIVE, MICBAND_ADV_STOPPING };
static struct { bool advertising_initialized, connected; int advertising_state;
                const char *device_name; } g_ble = {true, false, MICBAND_ADV_ACTIVE, "test"};
static bool g_adv_stop_pending, g_pair_repair_adv_restart_pending, g_adv_params_fast = true;
static uint32_t now_ms, g_adv_disc_since_ms, g_adv_op_last_ms;
static unsigned starts, stops;
static uint32_t micband_sf32_millis(void) { return now_ms; }
static bool micband_adv_reconfig_interval(bool fast) { g_adv_params_fast = fast; return true; }
static bool micband_advertising_stop(void) {
  ++stops; g_ble.advertising_state = MICBAND_ADV_STOPPING; return true;
}
static bool micband_advertising_start(const char *name) {
  assert(name && g_ble.advertising_state == MICBAND_ADV_IDLE);
  ++starts; g_ble.advertising_state = MICBAND_ADV_ACTIVE; return true;
}
'''
checks = r'''
int main(void) {
  now_ms = UINT32_MAX - 1000;
  micband_sf32_ble_adv_tier_tick(false);
  now_ms += 29999;
  micband_sf32_ble_adv_tier_tick(false); assert(!stops);
  ++now_ms;
  micband_sf32_ble_adv_tier_tick(false); assert(stops == 1 && g_adv_stop_pending);
  g_ble.advertising_state = MICBAND_ADV_IDLE;
  micband_sf32_ble_adv_tier_tick(true); // pair while stopping
  assert(starts == 1 && g_adv_params_fast && !g_adv_stop_pending);
  now_ms += 30000;
  micband_sf32_ble_adv_tier_tick(false);
  g_ble.advertising_state = MICBAND_ADV_IDLE;
  micband_sf32_ble_adv_tier_tick(false);
  assert(starts == 2 && !g_adv_params_fast);
  now_ms += 60000;
  g_pair_repair_adv_restart_pending = true;
  micband_sf32_ble_adv_tier_tick(true); assert(stops == 2);
  g_pair_repair_adv_restart_pending = false;
  micband_sf32_ble_adv_tier_tick(true); assert(stops == 3);
  g_ble.advertising_state = MICBAND_ADV_IDLE;
  micband_sf32_ble_adv_tier_tick(true); assert(starts == 3 && g_adv_params_fast);
  g_ble.connected = true;
  now_ms += 60000;
  micband_sf32_ble_adv_tier_tick(false);
  assert(stops == 3 && starts == 3);
  return 0;
}
'''
with tempfile.TemporaryDirectory(prefix="dayotag-adv-") as tmp:
    path = Path(tmp)
    (path / "test.c").write_text(fixture + delay + "\n" + tick + checks)
    subprocess.run(["cc", "-std=c99", "-Wall", "-Wextra", "-Werror", str(path / "test.c"),
                    "-o", str(path / "test")], check=True)
    subprocess.run([str(path / "test")], check=True)
print("ADV_TIER_HOST_PASS")
