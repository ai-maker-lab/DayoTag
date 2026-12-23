#include "../src/micband_night_wake.h"
static MicbandPhoneZone test_zone = {480, 0, 0};
const MicbandPhoneZone *micband_sf32_phone_zone(void) { return &test_zone; }
#include <cassert>
#include <cstdio>
#include <initializer_list>

static void phone_zone_policy() {
  const uint32_t day = 1791763200u;
  const uint32_t h = 3600u;
  MicbandPhoneZone z = MICBAND_ZONE_UNKNOWN;
  test_zone = z;
  assert(!micband_night_window_end(day + 15*h, 1380, 420)); // no guess before sync
  for (const char *bad : {"{}", "{\"tz_min\":-721}", "{\"tz_min\":841}",
         "{\"tz_min\":3.5}", "{\"tz_min\":2,\"tz_min\":3}",
         "{\"tz_min\":0,\"tz_at\":1791763201}", "{\"tz_min\":0,\"tz_next\":60}",
         "{\"tz_min\":0,\"tz_at\":1791763200,\"tz_next\":60}",
         "{\"tz_min\":0,\"tz_at\":9999999999999999999,\"tz_next\":60}"}) {
    assert(!micband_parse_phone_zone(bad, day, &z));
  }
  assert(micband_parse_phone_zone("{\"tz_min\":-210}", day, &z));
  assert(z.offset_min == -210);
  for (int offset : {-720, -480, -210, 0, 330, 345, 480, 630, 780, 840}) {
    test_zone = {(int16_t)offset, 0, 0};
    uint32_t start = day + 23*h - offset*60;
    assert(!micband_night_window_end(start-1, 1380, 420));
    assert(micband_night_window_end(start, 1380, 420) == start + 8*h);
    assert(micband_night_window_end(start + 8*h - 1, 1380, 420) == start + 8*h);
    assert(!micband_night_window_end(start + 8*h, 1380, 420));
    assert(micband_night_window_end(start - 9*h, 840, 990) == start - 6*h - 1800);
  }
  // Transition at 01:00 UTC, 02:00 -> 03:00 local. The clock stays in UTC.
  assert(micband_parse_phone_zone("{\"tz_min\":60,\"tz_at\":1791766800,\"tz_next\":120}", day, &test_zone));
  MicbandNightWakeRecord wake = {};
  assert(micband_night_wake_build(&wake, day - 2*h, 1380, 420));
  assert(wake.end_epoch_s == day + 5*h);
  assert(micband_night_wake_matches(&wake, day + h, 1380, 420));
  assert(micband_night_window_end(day - 2*h, 1380, 150) == day + h);
  test_zone = {120, 60, day + h};
  assert(micband_night_window_end(day - 3*h, 1380, 420) == day + 6*h);
  assert(micband_night_window_end(day, 1380, 150) == day + 1800);
  assert(!micband_night_window_end(day + h, 1380, 150)); // no second shutdown
  assert(!micband_night_wake_matches(&wake, day, 1380, 420));
  test_zone = {480, 0, 0};
}

int main() {
  phone_zone_policy();
  const uint32_t utc_midnight = 1791763200u; // UTC
  const uint32_t at_15 = utc_midnight + 7u * 3600u;
  MicbandNightWakeRecord r = {};
  assert(micband_night_wake_build(&r, at_15, 15u * 60u, 16u * 60u + 10u));
  assert(r.end_epoch_s == at_15 + 70u * 60u);
  for (uint32_t offset : {1u, 910u, 1000u, 1090u, 4199u}) {
    assert(micband_night_wake_matches(&r, at_15 + offset, 900u, 970u));
    auto reloaded = r;
    assert(micband_night_wake_matches(&reloaded, at_15 + offset, 900u, 970u));
  }
  assert(!micband_night_wake_matches(&r, r.end_epoch_s, 900u, 970u));
  assert(!micband_night_wake_matches(&r, at_15 + 86400u, 900u, 970u));
  assert(!micband_night_wake_matches(&r, at_15, 899u, 970u));
  assert(!micband_night_wake_matches(&r, at_15, 900u, 971u));
  assert(!micband_night_wake_matches(&r, at_15 - 1u, 900u, 970u));
  auto corrupt = r; ++corrupt.end_epoch_s;
  assert(!micband_night_wake_valid(&corrupt));
  assert(!micband_night_wake_build(&r, 0u, 900u, 970u));
  assert(!micband_night_wake_build(&r, at_15, 900u, 900u));
  assert(!micband_night_wake_build(&r, at_15, 1440u, 970u));
  const uint32_t at_23 = utc_midnight + 15u * 3600u;
  assert(micband_night_wake_build(&r, at_23, 1380u, 420u));
  assert(r.end_epoch_s == at_23 + 8u * 3600u);
  assert(micband_night_wake_matches(&r, at_23 + 6u * 3600u, 1380u, 420u));
  assert(!micband_night_wake_matches(&r, at_23 + 86400u, 1380u, 420u));
  for (uint16_t start = 0; start < 1440; ++start) {
    for (uint16_t end = 0; end < 1440; ++end) {
      if (start == end) continue;
      const uint32_t now = utc_midnight + 86400u - 8u * 3600u + start * 60u;
      assert(micband_night_wake_build(&r, now, start, end));
      assert(r.end_epoch_s > now && r.end_epoch_s - now < 86400u);
      assert(micband_night_wake_valid(&r));
      assert(!micband_night_wake_matches(&r, r.end_epoch_s, start, end));
    }
  }
  puts("NIGHT_WAKE_POLICY_PASS: manual override, reset, expiry, CRC, all minute pairs");
}
