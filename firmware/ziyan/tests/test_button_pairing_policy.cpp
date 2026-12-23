#include "../src/micband_button_pairing_policy.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>

using namespace micband_policy;

int main() {
  const char *id1 = "123e4567-e89b-12d3-a456-426614174000";
  const char *id2 = "123e4567-e89b-12d3-a456-426614174001";
  ButtonPairingState pair = {};
  assert(pair_begin(&pair, id1, 7, 100) == PairBeginResult::kStarted);
  assert(pair_remaining_ms(pair, 1100) == 29000);
  assert(pair_begin(&pair, id1, 7, 2000) == PairBeginResult::kIdempotent);
  assert(pair.deadline_ms == 30100);  // idempotence must not extend the window
  assert(pair_begin(&pair, id2, 7, 2000) == PairBeginResult::kBusy);
  assert(!pair_accept_click(pair, 7, 99));
  assert(pair_accept_click(pair, 7, 100));
  assert(pair_accept_click(pair, 7, 30100));
  assert(!pair_accept_click(pair, 7, 30101));
  assert(!pair_accept_click(pair, 8, 2000));
  assert(pair_begin(&pair, id2, 8, 30101) == PairBeginResult::kStarted);
  assert(!canonical_uuid("short"));

  ButtonPairingState wrapped_pair = {};
  const uint32_t wrapped_opened = UINT32_MAX - 15u;
  assert(pair_begin(&wrapped_pair, id1, 12, wrapped_opened) ==
         PairBeginResult::kStarted);
  assert(wrapped_pair.deadline_ms == 29984u);
  assert(!pair_accept_click(wrapped_pair, 12, wrapped_opened - 1u));
  assert(pair_accept_click(wrapped_pair, 12, wrapped_opened));
  assert(pair_accept_click(wrapped_pair, 12, 0u));
  assert(pair_accept_click(wrapped_pair, 12, wrapped_pair.deadline_ms));
  assert(!pair_accept_click(wrapped_pair, 12,
                            wrapped_pair.deadline_ms + 1u));

  assert(ack_persist_should_retry(0));
  assert(ack_persist_should_retry(2));
  assert(!ack_persist_should_retry(3));
  assert(file_identity_matches("10.8.12.opus", 123, 0x11223344,
                               "10.8.12.opus", 123, 0x11223344));
  assert(!file_identity_matches("10.8.12.opus", 123, 0x11223344,
                                "10.8.12.opus", 124, 0x11223344));
  assert(!file_identity_matches("10.8.12.opus", 123, 0x11223344,
                                "10.8.13.opus", 123, 0x11223344));

  const StorageCounts zero_counts = {0, 0, 0};
  StorageSnapshot zero_snapshot = {};
  assert(storage_clear_confirmed(true, 9, 9, id1, id1, zero_snapshot,
                                 zero_counts, zero_snapshot));
  const StorageCounts one_file = {1, 1, 4096};
  StorageSnapshot sealed = {};
  sealed.counts = one_file;
  sealed.identity_xor = 0x1234;
  sealed.identity_sum = 0x5678;
  assert(!storage_clear_confirmed(false, 9, 9, id1, id1, sealed,
                                  one_file, sealed));
  assert(!storage_clear_confirmed(true, 8, 9, id1, id1, sealed,
                                  one_file, sealed));
  assert(!storage_clear_confirmed(true, 9, 9, id1, id2, sealed,
                                  one_file, sealed));
  StorageSnapshot changed = sealed;
  changed.counts.files = 2;
  changed.counts.unsynced = 2;
  changed.counts.bytes = 8192;
  assert(!storage_clear_confirmed(true, 9, 9, id1, id1, sealed,
                                  one_file, changed));
  changed = sealed;
  changed.identity_sum += 1;  // same counts, replaced file/ACK/CRC identity
  assert(!storage_clear_confirmed(true, 9, 9, id1, id1, sealed,
                                  one_file, changed));

  StorageSnapshot growing = sealed;
  growing.growing_present = true;
  growing.growing_bytes = 1024;
  snprintf(growing.growing_name, sizeof(growing.growing_name), "%s",
           "10.8.12.opus");
  StorageSnapshot grown = growing;
  grown.growing_bytes = 1536;
  grown.counts.bytes += 512;
  assert(storage_clear_confirmed(true, 9, 9, id1, id1, growing,
                                 one_file, grown));
  StorageSnapshot reopened = growing;
  reopened.growing_sequence += 2;
  assert(!storage_clear_confirmed(true, 9, 9, id1, id1, growing,
                                  one_file, reopened));
  grown.growing_bytes = 1023;
  grown.counts.bytes = growing.counts.bytes;
  assert(!storage_clear_confirmed(true, 9, 9, id1, id1, growing,
                                  one_file, grown));

  BusinessUsabilityState business = {};
  const uint32_t recovered = kBusinessClearWarning | kBusinessRearmed;
  business_usability_reset(&business);
  assert(business_usability_tick(&business, false, 1) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 120000) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 120001) == kBusinessShowWarning);
  assert(business_usability_tick(&business, false, 240001) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 240002) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 300001) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 300002) == recovered);
  assert(business.armed && !business.warning_visible);
  // Regression: a new outage after only 60s recovery must alert, not wait 10min.
  assert(business_usability_tick(&business, false, 300003) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 420002) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 420003) == kBusinessShowWarning);
  // Short recovery belongs to the same warning episode; keep W without repeats.
  assert(business_usability_tick(&business, true, 420004) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 480003) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 480004) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 2000000) == kBusinessNoAction);
  assert(business.warning_visible && !business.armed);
  assert(business_usability_tick(&business, true, 2000001) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 2060001) == recovered);
  assert(business_usability_tick(&business, true, 2600001) == kBusinessNoAction);

  // Before an alert, even a short usable interval resets the continuous outage.
  business_usability_reset(&business);
  assert(business_usability_tick(&business, false, 0) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 119999) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 120000) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 120001) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 240000) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 240001) == kBusinessShowWarning);

  // Tick zero is a real timestamp, not an unset timer (including after wrap).
  business_usability_reset(&business);
  assert(business_usability_tick(&business, false, 0) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 119999) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 120000) == kBusinessShowWarning);
  business_usability_reset(&business);
  const uint32_t near_wrap = UINT32_MAX - 59999u;
  assert(business_usability_tick(&business, false, near_wrap) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 0) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 59999) == kBusinessNoAction);
  assert(business_usability_tick(&business, false, 60000) == kBusinessShowWarning);
  // Seed an active warning and recover exactly at a tick wrap to zero.
  business_usability_reset(&business);
  business.warning_visible = true;
  business.armed = false;
  assert(business_usability_tick(&business, true, 0) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 59999) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 60000) == recovered);
  business.warning_visible = true;
  business.armed = false;
  assert(business_usability_tick(&business, false, near_wrap - 1u) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, near_wrap) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, UINT32_MAX) == kBusinessNoAction);
  assert(business_usability_tick(&business, true, 0) == recovered);
  assert(business_usability_tick(nullptr, false, 0) == kBusinessNoAction);

  assert(minute_in_window(1380, 1380, 420));
  assert(minute_in_window(419, 1380, 420));
  assert(!minute_in_window(420, 1380, 420));
  assert(!minute_in_window(800, 1380, 420));
  assert(minute_in_window(600, 540, 1020));
  assert(seconds_until_window_end(23u * 3600u, 420) == 8u * 3600u);
  puts("button-pairing policy tests passed");
  return 0;
}
