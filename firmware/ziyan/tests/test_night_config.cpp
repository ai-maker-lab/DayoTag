#include "../src/micband_night_config.h"

#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

static MicbandNightConfigRecord make_record(uint32_t generation,
                                             bool enabled,
                                             uint16_t start_minute,
                                             uint16_t end_minute) {
  MicbandNightConfigRecord record = {};
  micband_night_config_build(&record, generation, enabled, start_minute,
                             end_minute);
  return record;
}

int main() {
  MicbandNightConfigRecord disabled = make_record(7u, false, 1380u, 420u);
  MicbandNightConfigRecord enabled = make_record(8u, true, 60u, 120u);
  assert(micband_night_config_valid(&disabled));
  assert(micband_night_config_valid(&enabled));
  assert(disabled.enabled == 0u);
  assert(enabled.enabled == 1u);

  assert(micband_night_config_values_valid(false, 1380u, 420u));
  assert(micband_night_config_values_valid(true, 0u, 1439u));
  assert(!micband_night_config_values_valid(true, 420u, 420u));
  assert(!micband_night_config_values_valid(true, 1440u, 420u));
  assert(!micband_night_config_values_valid(true, 420u, 1440u));

  MicbandNightConfigRecord selected = {};
  uint8_t selected_slot = 0xffu;
  assert(micband_night_config_select(&disabled, &enabled, &selected,
                                     &selected_slot));
  assert(selected_slot == 1u);
  assert(selected.generation == 8u);
  assert(selected.enabled == 1u);

  MicbandNightConfigRecord corrupt_new = enabled;
  corrupt_new.start_minute ^= 1u;
  assert(!micband_night_config_valid(&corrupt_new));
  assert(micband_night_config_select(&disabled, &corrupt_new, &selected,
                                     &selected_slot));
  assert(selected_slot == 0u);
  assert(memcmp(&selected, &disabled, sizeof(selected)) == 0);

  MicbandNightConfigRecord corrupt_old = disabled;
  corrupt_old.crc32 ^= 0x80000000u;
  assert(!micband_night_config_valid(&corrupt_old));
  assert(micband_night_config_select(&corrupt_old, &enabled, &selected,
                                     &selected_slot));
  assert(selected_slot == 1u);
  assert(memcmp(&selected, &enabled, sizeof(selected)) == 0);
  assert(!micband_night_config_select(&corrupt_old, &corrupt_new, &selected,
                                      &selected_slot));

  MicbandNightConfigRecord before_wrap =
      make_record(UINT32_MAX - 1u, true, 1380u, 420u);
  MicbandNightConfigRecord after_wrap = make_record(1u, false, 300u, 360u);
  assert(micband_night_generation_after(after_wrap.generation,
                                        before_wrap.generation));
  assert(!micband_night_generation_after(before_wrap.generation,
                                         after_wrap.generation));
  assert(micband_night_config_select(&before_wrap, &after_wrap, &selected,
                                     &selected_slot));
  assert(selected_slot == 1u);
  assert(selected.generation == 1u);

  MicbandNightConfigRecord zero_generation = {};
  micband_night_config_build(&zero_generation, 0u, true, 1380u, 420u);
  assert(zero_generation.generation == 1u);
  assert(micband_night_config_valid(&zero_generation));

  MicbandNightConfigRecord equal_a = make_record(42u, false, 10u, 20u);
  MicbandNightConfigRecord equal_b = make_record(42u, true, 30u, 40u);
  assert(micband_night_config_select(&equal_a, &equal_b, &selected,
                                     &selected_slot));
  assert(selected_slot == 0u);
  assert(memcmp(&selected, &equal_a, sizeof(selected)) == 0);

  puts("NIGHT_CONFIG_HOST_PASS");
  return 0;
}
