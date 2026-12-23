#include <assert.h>
#include <stdint.h>
#include <string.h>

#include "micband_pair_qr.h"

/* Independent 21x21 reference symbols from qrencode 4.1.1 -v 1 -l Q -m 0.
 * Bit zero is the leftmost module. These samples agree on the mask too. */
static const uint32_t v1_a1b2[] = {
    0x1fd97f, 0x105f41, 0x174d5d, 0x174f5d, 0x175b5d, 0x104c41, 0x1fd57f,
    0x000100, 0x1f50d6, 0x1ad728, 0x1d1848, 0x1e4d2b, 0x1b4cf9, 0x1b2d00,
    0x10e57f, 0x022241, 0x1e6d5d, 0x08465d, 0x11155d, 0x19c741, 0x14d07f
};
static const uint32_t v2_f000[] = {
    0x1fc27f, 0x105641, 0x175b5d, 0x17565d, 0x174f5d, 0x104541, 0x1fd57f,
    0x000800, 0x05bb52, 0x0c1bb1, 0x0bca75, 0x17f43f, 0x127fee, 0x0c6500,
    0x07bc7f, 0x0b8641, 0x114d5d, 0x1c9a5d, 0x01cc5d, 0x176541, 0x1ef27f
};

int main(void) {
  MicbandPairQr qr;
  assert(micband_pair_qr_encode(&qr, 1, "A1B2"));
  assert(!memcmp(qr.rows, v1_a1b2, sizeof(v1_a1b2)));
  assert(micband_pair_qr_encode(&qr, 2, "F000"));
  assert(!memcmp(qr.rows, v2_f000, sizeof(v2_f000)));
  assert(micband_pair_qr_encode(&qr, 1, "0000"));
  assert(micband_pair_qr_encode(&qr, 2, "FFFF"));
  assert(!micband_pair_qr_encode(&qr, 0, "AAAA"));
  assert(!micband_pair_qr_encode(&qr, 3, "AAAA"));
  const char *invalid[] = {NULL, "", "----", "A12", "a123", "A12G", "A123 ", "123456", "DT1:1:A123"};
  for (unsigned i = 0; i < sizeof(invalid) / sizeof(invalid[0]); ++i) {
    memset(&qr, 0xff, sizeof(qr));
    assert(!micband_pair_qr_encode(&qr, 1, invalid[i]));
    for (unsigned y = 0; y < MICBAND_QR_SIDE; ++y) assert(!qr.rows[y]);
  }
  return 0;
}
