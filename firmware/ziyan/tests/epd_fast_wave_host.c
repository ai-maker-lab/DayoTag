/* Host harness for micband_epd_fast_wave.h. Prints the table as hex, or REJECT.
 *   epd_fast_wave_host normal | white_erase
 *   epd_fast_wave_host <12 numbers: level frames, three steps of white, then three of black> */
#include <stdio.h>
#include <stdlib.h>
#include "micband_epd_fast_wave.h"

int main(int argc, char **argv) {
  MicbandEpdWaveProfile custom;
  const MicbandEpdWaveProfile *profile = &custom;
  if (argc == 2 && !strcmp(argv[1], "normal")) {
    profile = &k_epd_wave_normal;
  } else if (argc == 2 && !strcmp(argv[1], "white_erase")) {
    profile = &k_epd_wave_white_erase;
  } else if (argc == 13) {
    for (unsigned i = 0; i < 6u; ++i) {
      MicbandEpdWaveStep *step = i < 3u ? &custom.white[i] : &custom.black[i - 3u];
      step->level = (uint8_t)atoi(argv[1u + 2u * i]);
      step->frames = (uint8_t)atoi(argv[2u + 2u * i]);
    }
  } else {
    return 2;
  }
  /* Guard bytes on both sides catch a write outside the table. */
  uint8_t buffer[8u + MICBAND_EPD_WAVE_BYTES + 8u];
  memset(buffer, 0xa5, sizeof(buffer));
  const bool built = micband_epd_wave_build(buffer + 8u, profile);
  for (unsigned i = 0; i < 8u; ++i) {
    if (buffer[i] != 0xa5u || buffer[8u + MICBAND_EPD_WAVE_BYTES + i] != 0xa5u) return 3;
  }
  if (!built) {
    /* A rejected profile must leave the buffer alone. */
    for (unsigned i = 0; i < MICBAND_EPD_WAVE_BYTES; ++i) {
      if (buffer[8u + i] != 0xa5u) return 4;
    }
    puts("REJECT");
    return 0;
  }
  for (unsigned i = 0; i < MICBAND_EPD_WAVE_BYTES; ++i) printf("%02x", buffer[8u + i]);
  putchar('\n');
  return 0;
}
