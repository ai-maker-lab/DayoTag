/*
 * V2 status-update waveform for the GDEH0154E01 panel, computed from a few parameters.
 *
 * micband_epd_wave_build() fills the 799-byte table for controller register 0x20.
 * The parameters and the design notes are in scripts/epd_fast_wave.py, which builds
 * the same table; tests/test_epd_fast_wave.py compares the two byte for byte.
 *
 * Table layout: 7 header bytes, then 9 blocks of 8 rows of 11 bytes. Block 0 is the
 * shared timeline, block 1 + k drives the pixels whose frame code is k. The layout
 * follows "E-paper LUT research" by Jonas Niesner, docs/format-s6.md (CC BY 4.0),
 * https://github.com/jonasniesner/epaper-lut-research. The panel specification does
 * not describe this register. Not verified on a real panel.
 */
#ifndef MICBAND_EPD_FAST_WAVE_H
#define MICBAND_EPD_FAST_WAVE_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#define MICBAND_EPD_WAVE_BYTES 799u
#define MICBAND_EPD_WAVE_STEPS 3u
#define MICBAND_EPD_WAVE_MAX_STEP_FRAMES 127u
#define MICBAND_EPD_WAVE_MAX_FRAMES 120u

enum {
  MICBAND_EPD_WAVE_ZERO = 0, /* 0 V */
  MICBAND_EPD_WAVE_NEG = 1,  /* negative rail, towards white */
  MICBAND_EPD_WAVE_POS = 2,  /* positive rail, towards black */
};

typedef struct {
  uint8_t level;
  uint8_t frames;
} MicbandEpdWaveStep;

/* Steps in time order. Frame code 1 runs `white`, frame code 2 runs `black`. */
typedef struct {
  MicbandEpdWaveStep white[MICBAND_EPD_WAVE_STEPS];
  MicbandEpdWaveStep black[MICBAND_EPD_WAVE_STEPS];
} MicbandEpdWaveProfile;

#include "micband_epd_fast_wave_params.h"

/* Counts are stored with active-low bits in this order, least significant first. */
static uint8_t micband_epd_wave_count(unsigned value) {
  static const uint8_t bit[8] = {4u, 7u, 6u, 1u, 0u, 3u, 2u, 5u};
  uint8_t out = 0xffu;
  for (unsigned i = 0; i < 8u; ++i) {
    if (value & (1u << i)) out = (uint8_t)(out & ~(1u << bit[i]));
  }
  return out;
}

/* Returns the frames of a track, or -1 when it is not usable. A usable track
 * spends the same number of frames on each rail. */
static int micband_epd_wave_track_frames(const MicbandEpdWaveStep *steps) {
  int frames = 0, charge = 0;
  for (unsigned i = 0; i < MICBAND_EPD_WAVE_STEPS; ++i) {
    if (steps[i].level > MICBAND_EPD_WAVE_POS ||
        steps[i].frames > MICBAND_EPD_WAVE_MAX_STEP_FRAMES) return -1;
    frames += steps[i].frames;
    if (steps[i].level == MICBAND_EPD_WAVE_NEG) charge -= steps[i].frames;
    if (steps[i].level == MICBAND_EPD_WAVE_POS) charge += steps[i].frames;
  }
  return charge == 0 ? frames : -1;
}

/* One row: repeat, levels A, levels B, three times A, repeat A, three times B, repeat B.
 * Only group A is used. `row` already holds 0xff, which means "nothing" in every field. */
static void micband_epd_wave_row(uint8_t *row, const MicbandEpdWaveStep *steps, unsigned count) {
  static const uint8_t neg_bit[MICBAND_EPD_WAVE_STEPS] = {2u, 1u, 4u};
  static const uint8_t pos_bit[2] = {3u, 6u};
  row[0] = micband_epd_wave_count(1u);
  row[6] = micband_epd_wave_count(1u);
  for (unsigned i = 0; i < count; ++i) {
    row[3u + i] = micband_epd_wave_count(steps[i].frames);
    if (steps[i].level == MICBAND_EPD_WAVE_NEG) {
      row[1] = (uint8_t)(row[1] & ~(1u << neg_bit[i]));
    } else if (steps[i].level == MICBAND_EPD_WAVE_POS) {
      /* The third step keeps its positive-rail bit in bit 5 of its time byte. */
      if (i < 2u) row[1] = (uint8_t)(row[1] & ~(1u << pos_bit[i]));
      else row[5] = (uint8_t)(row[5] & ~(1u << 5u));
    }
  }
}

/* A block: 0 V in front until the track starts, then the track. `steps` may be NULL. */
static void micband_epd_wave_block(uint8_t *block, const MicbandEpdWaveStep *steps,
                                   unsigned frames, unsigned total) {
  const MicbandEpdWaveStep pad = {MICBAND_EPD_WAVE_ZERO, (uint8_t)(total - frames)};
  if (pad.frames) {
    micband_epd_wave_row(block, &pad, 1u);
    block += 11u;
  }
  if (frames) micband_epd_wave_row(block, steps, MICBAND_EPD_WAVE_STEPS);
}

static bool micband_epd_wave_build(uint8_t out[MICBAND_EPD_WAVE_BYTES],
                                   const MicbandEpdWaveProfile *profile) {
  const int white = micband_epd_wave_track_frames(profile->white);
  const int black = micband_epd_wave_track_frames(profile->black);
  if (white < 0 || black < 0) return false;
  const unsigned total = (unsigned)(white > black ? white : black);
  if (total == 0u || total > MICBAND_EPD_WAVE_MAX_FRAMES) return false;
  memset(out, 0xff, MICBAND_EPD_WAVE_BYTES);
  /* Header: marker, then six bytes the controller is reported to ignore here. */
  memset(out + 1, 0, 6u);
  for (unsigned block = 0; block < 9u; ++block) {
    uint8_t *at = out + 7u + 88u * block;
    if (block == 2u) micband_epd_wave_block(at, profile->white, (unsigned)white, total);
    else if (block == 3u) micband_epd_wave_block(at, profile->black, (unsigned)black, total);
    else micband_epd_wave_block(at, NULL, 0u, total);
  }
  return true;
}

#endif /* MICBAND_EPD_FAST_WAVE_H */
