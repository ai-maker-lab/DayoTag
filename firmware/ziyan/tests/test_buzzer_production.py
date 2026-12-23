"""Run the production V2 buzzer playback code with host PWM/timer substitutes.
Electrical routing only; this cannot validate perceived acoustic loudness.
"""
from pathlib import Path
import os
import re
import subprocess
import sys
import tempfile

src = Path(__file__).resolve().parents[1] / "src"
driver = re.sub(r'^\s*#include[^\n]*', '', (src / "micband_sf32_buzzer.c").read_text(), flags=re.M)
platform = (src / "micband_sf32_platform.h").read_text()
patterns = re.search(r'typedef enum[^{}]*\{[^{}]*MICBAND_BUZZ_BOOT[^{}]*\}\s*MicbandBuzzPattern;', platform).group(0)
fixture = r'''
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <assert.h>
#include "micband_buzzer_config.h"
#ifndef MICBAND_HW_V2
#define MICBAND_HW_V2 1
#endif
#define RT_NULL NULL
#define RT_EOK 0
#define RT_WAITING_FOREVER -1
#define RT_IPC_FLAG_PRIO 0
#define RT_TIMER_FLAG_ONE_SHOT 0
#define RT_TIMER_FLAG_SOFT_TIMER 0
#define RT_TIMER_CTRL_SET_TIME 0
#define LOG_I(...) host_log(__VA_ARGS__)
#define LOG_W(...) host_log(__VA_ARGS__)
#define LOG_E(...) host_log(__VA_ARGS__)
static void host_log(const char *s, ...) { (void)s; }
typedef int rt_err_t;
typedef uint32_t rt_tick_t;
typedef void *rt_timer_t;
typedef void *rt_mutex_t;
struct rt_device_pwm { int unused; };
static struct rt_device_pwm pwm;
static uint32_t pulse;
static bool enabled;
static int rt_pwm_set(struct rt_device_pwm *p,int c,uint32_t period,uint32_t value) {
  (void)p; assert(c==1 && period==250000); pulse=value; return 0;
}
static int rt_pwm_enable(struct rt_device_pwm *p,int c) { (void)p;(void)c;enabled=true;return 0; }
static int rt_pwm_disable(struct rt_device_pwm *p,int c) { (void)p;(void)c;enabled=false;return 0; }
static uint32_t rt_tick_get_millisecond(void) { return 0; }
static rt_tick_t rt_tick_from_millisecond(uint32_t t) { return t; }
static void *rt_device_find(const char *s) { (void)s;return &pwm; }
static void *rt_mutex_create(const char *s,int f) { (void)s;(void)f;return &pwm; }
static int rt_mutex_take(void *m,int t) { (void)m;(void)t;return 0; }
static void rt_mutex_release(void *m) { (void)m; }
static void rt_mutex_delete(void *m) { (void)m; }
static void *rt_timer_create(const char *s,void(*cb)(void*),void*a,uint32_t t,int f) {
  (void)s;(void)cb;(void)a;(void)t;(void)f;return &pwm;
}
static int rt_timer_stop(void *t) { (void)t;return 0; }
static int rt_timer_start(void *t) { (void)t;return 0; }
static int rt_timer_control(void*t,int c,void*v) { (void)t;(void)c;(void)v;return 0; }
static void rt_thread_mdelay(int ms) { (void)ms; }
'''
tests = r'''
static void complete(void) {
  for (int i=0;g_buzz_current_valid && i<100;i++) buzz_timer_cb(NULL);
  assert(!g_buzz_current_valid && !enabled);
}
int main(void) {
  assert(micband_sf32_buzzer_init());
  assert(micband_sf32_buzzer_level()==MICBAND_BUZZER_OFF); // restore precedes boot cue
  for (int p=MICBAND_BUZZ_BOOT;p<=MICBAND_BUZZ_WARNING;p++) {
    assert(micband_sf32_buzzer_set_level(MICBAND_BUZZER_ON));
    micband_sf32_buzzer_play((MicbandBuzzPattern)p);
    bool idea=p==MICBAND_BUZZ_IDEA_ON || p==MICBAND_BUZZ_IDEA_OFF;
    assert(enabled && pulse==micband_buzzer_target_pulse_ns(250000,idea?50:100));
    // Change a currently sounding cue, not only the next event.
    assert(micband_sf32_buzzer_set_level(MICBAND_BUZZER_LOW));
    assert(enabled && pulse==micband_buzzer_target_pulse_ns(250000,idea?25:50));
    complete();
  }
  micband_sf32_buzzer_set_level(MICBAND_BUZZER_ON);
  micband_sf32_buzzer_play(MICBAND_BUZZ_WARNING);
  micband_sf32_buzzer_play(MICBAND_BUZZ_IDEA_OFF);
  assert(g_buzz_queue_count==1);
  micband_sf32_buzzer_set_level(MICBAND_BUZZER_LOW);
  buzz_timer_cb(NULL);
  assert(g_buzz_current.pattern==MICBAND_BUZZ_IDEA_OFF && enabled);
  assert(pulse==micband_buzzer_target_pulse_ns(250000,25));
  micband_sf32_buzzer_play(MICBAND_BUZZ_BOUND);
  micband_sf32_buzzer_set_level(MICBAND_BUZZER_OFF);
  assert(!enabled && !g_buzz_current_valid && g_buzz_queue_count==0);
  micband_sf32_buzzer_play(MICBAND_BUZZ_REPAIR); // urgent path also obeys mute
  assert(!enabled && !g_buzz_current_valid);
  micband_sf32_buzzer_set_level(MICBAND_BUZZER_ON);
  buzz_timer_cb(NULL); // no resurrected queue after unmute
  assert(!enabled && !g_buzz_current_valid && g_buzz_queue_count==0);
  puts("BUZZER_PRODUCTION_HOST_PASS (all cues/current/queue/mute; acoustic calibration pending)");
}
'''

def recording_buzzer(folder, compiler):
    if sys.argv[1:] not in ([], ["--v2"]):
        raise SystemExit(f"usage: {sys.argv[0]} [--v2]")
    stdin = ["-x", "c++", "-"]
    probe = "#ifdef MICBAND_HW_V2\nV2\n#else\nV1\n#endif\n"
    board = subprocess.check_output([*compiler, "-E", "-P", *stdin], input=probe, text=True, timeout=10).strip()
    if board not in ("V1", "V2"):
        raise SystemExit("Cannot determine recording board")
    if board == "V1" and not sys.argv[1:]:
        return "", stdin
    defines = [] if board == "V2" else ["-DMICBAND_HW_V2"]
    decl = platform[platform.index("bool micband_sf32_buzzer_init(void);"):
                    platform.index("void micband_sf32_buzzer_play_blocking(")]
    check = r'''
void expect_note(MicbandBuzzPattern pattern, const char *source) {
  assert(g_buzz_current_valid && g_buzz_current.pattern==pattern && !g_buzz_queue_count);
  assert(!strcmp(g_buzz_current.source,source) && enabled && pulse==micband_buzzer_target_pulse_ns(250000,50));
}
'''
    obj = str(Path(folder) / "buzzer.o")
    subprocess.run([os.getenv("CC", "cc"), "-std=c11", "-Wall", "-Wextra", "-Werror", "-I", str(src),
                    "-x", "c", "-", "-c", "-o", obj], check=True, timeout=20, text=True,
                   input=fixture + decl + driver + check)
    header = '#ifndef MICBAND_HW_V2\n#error Expected V2 recording path\n#endif\n'
    header += '#include "micband_buzzer_config.h"\nextern "C" {\n' + decl + '\nvoid expect_note(MicbandBuzzPattern, const char *);\n}\n'
    return header, [*defines, *stdin, "-x", "none", obj]


if __name__ == "__main__":
    if sys.argv[1:]:
        raise SystemExit(f"usage: {sys.argv[0]}")
    with tempfile.TemporaryDirectory(prefix="dayotag-buzzer-host-") as tmp:
        path = Path(tmp)
        (path / "test.c").write_text(fixture + patterns + driver + tests)
        subprocess.run(["cc", "-std=c11", "-Wall", "-Wextra", "-Werror", "-fsanitize=address,undefined",
                        "-I", str(src), str(path / "test.c"), "-o", str(path / "test")], check=True)
        subprocess.run([str(path / "test")], check=True)
