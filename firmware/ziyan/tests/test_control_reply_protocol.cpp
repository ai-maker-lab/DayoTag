#include "../src/micband_control_reply_protocol.h"

#include <assert.h>
#include <stdio.h>
#include <string.h>

namespace {

const char kRequestId[] = "ffffffff-ffff-4fff-bfff-ffffffffffff";
const char kToken[] = "ffffffffffffffffffffffffffffffff";

void expect_frame(const char *schema, const char *actual) {
  assert(schema != 0);
  assert(actual != 0);
  const size_t length = strlen(actual);
  assert(length <= micband_reply::kPayloadMax);
  assert(actual[0] == '{');
  assert(actual[length - 1] == '}');
  printf("CONTROL_FRAME %s len=%lu %s\n", schema,
         static_cast<unsigned long>(length), actual);
}

}  // namespace

int main(void) {
  char frame[micband_reply::kBufferSize];

  micband_reply::PendingDelivery preauth =
      micband_reply::delivery_begin(7u, 1000u, false);
  assert(micband_reply::delivery_action(preauth, 1000u, true, 7u, false) ==
         micband_reply::DeliveryAction::kTry);
  for (uint8_t i = 0; i < micband_reply::kDeliveryRetryMax; ++i) {
    micband_reply::delivery_note_busy(&preauth, 1000u);
  }
  assert(micband_reply::delivery_action(preauth, 1001u, true, 7u, false) ==
         micband_reply::DeliveryAction::kDrop);

  micband_reply::PendingDelivery protected_reply =
      micband_reply::delivery_begin(9u, 5000u, true);
  assert(micband_reply::delivery_action(
             protected_reply, 5000u, true, 9u, false) ==
         micband_reply::DeliveryAction::kWait);
  assert(micband_reply::delivery_action(
             protected_reply, 5000u, true, 9u, true) ==
         micband_reply::DeliveryAction::kTry);
  assert(micband_reply::delivery_action(
             protected_reply, 5000u, true, 10u, true) ==
         micband_reply::DeliveryAction::kDrop);
  assert(micband_reply::delivery_action(
             protected_reply, 8001u, true, 9u, true) ==
         micband_reply::DeliveryAction::kDrop);

  assert(micband_reply::format_request_result(
      frame, sizeof(frame), "night_shutdown_result", kRequestId,
      "pause_failed"));
  expect_frame("request_result", frame);

  assert(micband_reply::format_sync_now_result(
      frame, sizeof(frame), kRequestId, "", 0, 0));
  assert(strstr(frame, "\"name\":\"\",\"size\":0,\"crc32\":0}"));
  expect_frame("sync_now_empty", frame);
  assert(micband_reply::format_sync_now_result(
      frame, sizeof(frame), kRequestId, "12.31.23_999.opus", UINT32_MAX, UINT32_MAX));
  assert(strstr(frame, "\"name\":\"12.31.23_999.opus\",\"size\":4294967295,\"crc32\":4294967295}"));
  expect_frame("sync_now_queued", frame);

  char file_id[64];
  memset(file_id, 'f', sizeof(file_id) - 1u);
  file_id[sizeof(file_id) - 1u] = 0;
  assert(micband_reply::format_ack_persist_failed(
      frame, sizeof(frame), file_id, UINT32_MAX, UINT32_MAX, false));
  expect_frame("ack_persist_failed", frame);

  assert(micband_reply::format_storage_info(
      frame, sizeof(frame), kRequestId, UINT32_MAX, UINT32_MAX, UINT64_MAX));
  expect_frame("storage_info_result", frame);

  /* This 181-byte boundary case is intentionally closest to MTU-3. */
  assert(micband_reply::format_storage_confirm_required(
      frame, sizeof(frame), kRequestId, UINT32_MAX, UINT32_MAX, UINT64_MAX));
  assert(strlen(frame) == 181u);
  expect_frame("storage_clear_confirm_required", frame);

  assert(micband_reply::format_storage_clear_final(
      frame, sizeof(frame), kRequestId, "partial", UINT32_MAX, UINT32_MAX,
      false));
  expect_frame("storage_clear_result", frame);
  assert(strstr(frame, "bytes_deleted") == 0);

  assert(micband_reply::format_pair_ready(
      frame, sizeof(frame), kRequestId, UINT32_MAX));
  expect_frame("pair_ready", frame);

  assert(micband_reply::format_pair_success(
      frame, sizeof(frame), "button_confirm", kRequestId, kToken));
  expect_frame("pair_result_button", frame);

  assert(micband_reply::format_pair_success(
      frame, sizeof(frame), 0, 0, kToken));
  expect_frame("pair_result_legacy", frame);

  assert(micband_reply::format_pair_cancelled(
      frame, sizeof(frame), kRequestId));
  expect_frame("pair_result_cancelled", frame);

  assert(micband_reply::format_night_result(
      frame, sizeof(frame), kRequestId, "store_error", false, 1439u, 1439u));
  expect_frame("night_shutdown_result", frame);

  /* Schema growth or an unconstrained field must fail closed, never send the
   * truncated buffer as if it were valid JSON. */
  char oversized_request_id[200];
  memset(oversized_request_id, 'x', sizeof(oversized_request_id) - 1u);
  oversized_request_id[sizeof(oversized_request_id) - 1u] = 0;
  assert(!micband_reply::format_pair_ready(
      frame, sizeof(frame), oversized_request_id, UINT32_MAX));

  puts("CONTROL_REPLY_PROTOCOL_HOST_PASS");
  return 0;
}
