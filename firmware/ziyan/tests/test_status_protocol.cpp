#include "../src/micband_status_protocol.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

namespace {

void expect_frame(const char *actual, const char *expected) {
  assert(actual != 0);
  assert(expected != 0);
  assert(strcmp(actual, expected) == 0);
  assert(strlen(actual) <= micband_status::kPayloadMax);
  assert(actual[0] == '{');
  assert(actual[strlen(actual) - 1] == '}');
  printf("STATUS_FRAME len=%lu %s\n", (unsigned long)strlen(actual), actual);
}

}  // namespace

int main(void) {
  char frame[micband_status::kBufferSize];

  assert(micband_status::format_status_identity(frame, sizeof(frame),
                                                "2.99.24", 2));
  expect_frame(frame,
      "{\"type\":\"device_status\",\"fw_version\":\"2.99.24\",\"hw\":2,"
      "\"battery_available\":false}");

  /* Full numeric/boolean extremes exercise the actual firmware formatter, not
   * a hand-counted estimate. This is the longest legacy-compatible status. */
  assert(micband_status::format_status_battery(
      frame, sizeof(frame), "2.99.24", 2, UINT8_MAX, UINT16_MAX, 25u,
      false, UINT32_MAX));
  expect_frame(frame,
      "{\"type\":\"device_status\",\"fw_version\":\"2.99.24\",\"hw\":2,"
      "\"battery_available\":true,\"battery_percent\":255,\"battery_mv\":65535,"
      "\"runtime_hours\":25,\"charging\":false,\"rec_gap_ms\":4294967295}");
  assert(strlen(frame) == 180u);

  assert(micband_status::format_status_unavailable(
      frame, sizeof(frame), "1.99.24", 1, UINT32_MAX));
  expect_frame(frame,
      "{\"type\":\"device_status\",\"fw_version\":\"1.99.24\",\"hw\":1,"
      "\"battery_available\":false,\"rec_gap_ms\":4294967295}");

  assert(micband_status::format_features(
      frame, sizeof(frame),
      "[\"button_pair\",\"night_schedule\",\"storage_clear\",\"transfer_skip\",\"wallpaper_persist\"]"));
  expect_frame(frame,
      "{\"type\":\"device_features\",\"protocol_version\":2,"
      "\"caps\":[\"button_pair\",\"night_schedule\",\"storage_clear\",\"transfer_skip\",\"wallpaper_persist\"]}");
  assert(strlen(frame) == 139u);

  assert(micband_status::format_settings(
      frame, sizeof(frame), false, 1439u, 1439u, true, UINT32_MAX));
  expect_frame(frame,
      "{\"type\":\"device_settings\",\"night_enabled\":false,"
      "\"start_minute\":1439,\"end_minute\":1439,\"vad_gate\":1,"
      "\"idea_s\":4294967295,\"buzzer_level\":-1}");
  assert(strlen(frame) == 137u);
  assert(micband_status::format_settings(frame, sizeof(frame), true, 1380, 420, false, 90, 1));
  assert(strstr(frame, "\"buzzer_level\":1}"));
  assert(micband_status::format_features(frame, sizeof(frame),
      "[\"button_pair\",\"night_schedule\",\"storage_clear\",\"transfer_skip\",\"wallpaper_persist\",\"buzzer_level\",\"ota_session\",\"sync_now\"]"));
  assert(strlen(frame) <= micband_status::kPayloadMax);
  assert(micband_status::format_settings(frame, sizeof(frame), true, 1380, 420, true, 60, 1, true));
  assert(strstr(frame, "\"record_mark\":true}"));
  assert(strlen(frame) <= micband_status::kPayloadMax);

  assert(micband_status::format_diag(
      frame, sizeof(frame), "charging", UINT32_MAX, true, UINT32_MAX,
      UINT32_MAX, false, false, UINT32_MAX));
  expect_frame(frame,
      "{\"type\":\"device_diag\",\"chg_hw\":\"charging\","
      "\"chg_cc\":4294967295,\"chg_ovp\":1,\"hold_s\":4294967295,"
      "\"up_s\":4294967295,\"ble_ready\":false,\"auth\":false,"
      "\"conn_gen\":4294967295}");
  assert(strlen(frame) == 165u);

  /* Any future schema/version growth beyond MTU-3 must fail closed instead of
   * returning a truncated string that merely happens to end in NUL. */
  assert(!micband_status::format_status_identity(
      frame, sizeof(frame),
      "2.99.24-this-version-is-deliberately-too-long-for-one-att-notification-"
      "and-must-never-be-transmitted-as-truncated-json-xxxxxxxxxxxxxxxxxxxxxxxx"
      "xxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxxx",
      2));

  puts("STATUS_PROTOCOL_HOST_PASS");
  return 0;
}
