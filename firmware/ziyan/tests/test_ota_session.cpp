#include "../src/micband_ota_session.h"
#include "../src/micband_button_pairing_policy.h"
#include <cassert>
#include <cstdio>
#include <initializer_list>
using namespace micband_ota;
int main() {
  const Peer peer = {{1, 2, 3, 4, 5, 6}, 1, true};
  Peer other = peer; other.address[0] ^= 1;
  Peer rotated = peer; rotated.type ^= 1;
  const Package package = {20480, 10, 0x12345678};
  Package wrong = package; wrong.crc++;
  Session s = {};
  assert(!arm(&s, peer, package, false, false, 100));
  assert(!start(&s, peer, package, 0, 100));
  assert(arm(&s, peer, package, true, false, 100));
  assert(!arm(&s, other, package, true, false, 101));
  assert(!start(&s, other, package, 0, 101));
  assert(!start(&s, rotated, package, 0, 101));
  assert(!start(&s, peer, wrong, 0, 101));
  assert(!start(&s, peer, package, 11, 101));
  assert(arm(&s, peer, package, true, false, 119000));
  assert(!active(&s, 120100)); // Repeated arms never renew.
  assert(arm(&s, peer, package, true, false, 0));
  assert(start(&s, peer, package, 3, 5000)); // Durable same-package resume.
  assert(arm(&s, peer, package, true, false, 6000)); // App re-authenticates before retry.
  assert(s.phase == receiving && s.completed == 3 && s.started_ms == 0 && s.progress_ms == 5000);
  assert(!arm(&s, other, package, true, false, 6000));
  assert(!arm(&s, peer, wrong, true, false, 6000));
  assert(!progress(&s, peer, package, 5, 6000));
  assert(!progress(&s, other, package, 4, 6000));
  assert(!progress(&s, peer, wrong, 4, 6000));
  assert(!progress(&s, peer, package, 3, 120000));
  assert(start(&s, peer, package, 3, 120000));
  assert(!active(&s, 125000)); // Replayed START/data do not renew idle deadline.
  assert(arm(&s, peer, package, true, false, 0));
  assert(start(&s, peer, package, 0, 1));
  for (uint32_t n = 1; n <= 10; ++n) {
    assert(!install_allowed(&s, peer, n * 100000 - 1));
    assert(progress(&s, peer, package, n, n * 100000));
  }
  assert(install_allowed(&s, peer, 1000001)); // More than five minutes, real progress.
  assert(!install_allowed(&s, other, 1000001));
  finish(&s, true, 1000001); assert(active(&s, 1000002));
  assert(!allowed(&s, peer, package, 1000002));
  assert(!active(&s, 1120001));

  const Package large = {409600, 200, 7};
  assert(arm(&s, peer, large, true, false, 0));
  assert(start(&s, peer, large, 0, 1));
  for (uint32_t n = 1; n < 180; ++n) assert(progress(&s, peer, large, n, n * 10000));
  assert(!progress(&s, peer, large, 180, kAbsoluteMs));
  assert(s.phase == idle);
  assert(arm(&s, peer, {}, true, true, 0));
  assert(start(&s, peer, large, 0, 1));
  for (uint32_t n = 1; n < 30; ++n) assert(progress(&s, peer, large, n, n * 10000));
  assert(!progress(&s, peer, large, 30, kLegacyMs));
  assert(s.phase == idle);
  assert(arm(&s, peer, package, true, false, UINT32_MAX - 1000));
  assert(active(&s, 500)); assert(!active(&s, 120000));
  assert(arm(&s, peer, package, true, false, 0));
  finish(&s, false, 1000); assert(!active(&s, 1001));

  uint32_t value = 0;
  assert(parse_u32("{\"crc32\":4294967295}", "crc32", &value) && value == UINT32_MAX);
  for (const char *input : {"{\"crc32\":-1}", "{\"crc32\":4294967296}", "{\"crc32\":1.2}",
       "{\"crc32\":1,\"crc32\":2}", "{\"crc32\":\"1\"}"}) assert(!parse_u32(input, "crc32", &value));
  assert(!valid_package({0, 0, 0})); assert(!valid_package({4096, 1, 0}));

  micband_policy::BusinessUsabilityState business = {};
  micband_policy::business_usability_reset(&business);
  micband_policy::business_usability_tick(&business, false, 1);
  // OTA caller pauses both timers, leaving the actual displayed warning intact.
  business.unusable_timer_active = false; business.usable_timer_active = false;
  assert(!micband_policy::business_usability_tick(&business, false, 1000000));
  assert(micband_policy::business_usability_tick(&business, false, 1120000) & micband_policy::kBusinessShowWarning);
  puts("OTA_SESSION_HOST_PASS (peer/package/deadlines/resume policy; device transport pending)");
}
