#ifndef MICBAND_PAIR_QR_H
#define MICBAND_PAIR_QR_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

enum {
  MICBAND_QR_SIDE = 21,
  MICBAND_QR_SCALE = 5,
  MICBAND_QR_MARGIN = 4,
  MICBAND_QR_SIZE = (MICBAND_QR_SIDE + 2 * MICBAND_QR_MARGIN) * MICBAND_QR_SCALE,
  MICBAND_QR_ORIGIN = (240 - MICBAND_QR_SIZE) / 2
};

typedef struct {
  uint32_t rows[MICBAND_QR_SIDE];
} MicbandPairQr;

/* Encodes only DT1:<board>:<four uppercase hex digits>. No general payload. */
bool micband_pair_qr_encode(MicbandPairQr *qr, unsigned board, const char *id);

static inline bool micband_pair_qr_dark(const MicbandPairQr *qr, unsigned x, unsigned y) {
  return (qr->rows[y] & (1u << x)) != 0;
}

#ifdef __cplusplus
}
#endif
#endif
