/* Written by scripts/epd_fast_wave.py --write-header. Change the parameters there. */
#ifndef MICBAND_EPD_FAST_WAVE_PARAMS_H
#define MICBAND_EPD_FAST_WAVE_PARAMS_H

/* 18 frames. */
static const MicbandEpdWaveProfile k_epd_wave_normal = {
  /* white */ {{MICBAND_EPD_WAVE_POS, 8u}, {MICBAND_EPD_WAVE_ZERO, 2u}, {MICBAND_EPD_WAVE_NEG, 8u}},
  /* black */ {{MICBAND_EPD_WAVE_NEG, 8u}, {MICBAND_EPD_WAVE_POS, 8u}, {MICBAND_EPD_WAVE_ZERO, 0u}},
};

/* 28 frames. */
static const MicbandEpdWaveProfile k_epd_wave_white_erase = {
  /* white */ {{MICBAND_EPD_WAVE_POS, 12u}, {MICBAND_EPD_WAVE_ZERO, 4u}, {MICBAND_EPD_WAVE_NEG, 12u}},
  /* black */ {{MICBAND_EPD_WAVE_NEG, 8u}, {MICBAND_EPD_WAVE_POS, 8u}, {MICBAND_EPD_WAVE_ZERO, 0u}},
};

#endif /* MICBAND_EPD_FAST_WAVE_PARAMS_H */
