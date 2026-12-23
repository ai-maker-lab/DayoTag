#include "micband_pair_qr.h"

#include <string.h>

/* QR Model 2, version 1-Q, alphanumeric. One block: 13 data + 13 parity.
 * Only the four visible ID digits and the board number can vary. */
static void append_bits(uint8_t *bytes, unsigned *pos, unsigned value, unsigned width) {
  while (width) {
    bytes[*pos / 8] |= ((value >> --width) & 1u) << (7 - *pos % 8);
    ++*pos;
  }
}

static uint8_t multiply(uint8_t a, uint8_t b) {
  uint8_t product = 0;
  while (b) {
    if (b & 1) product ^= a;
    a = (uint8_t)((a << 1) ^ ((a & 0x80) ? 0x11d : 0));
    b >>= 1;
  }
  return product;
}

static bool make_block(uint8_t block[26], unsigned board, const char *id) {
  if ((board != 1 && board != 2) || !id) return false;
  unsigned symbols[10] = {13, 29, 1, 44, board, 44};  /* DT1:<board>: */
  for (unsigned i = 0; i < 4; ++i) {
    const char c = id[i];
    if (c >= '0' && c <= '9') symbols[6 + i] = c - '0';
    else if (c >= 'A' && c <= 'F') symbols[6 + i] = c - 'A' + 10;
    else return false;
  }
  if (id[4]) return false;
  unsigned pos = 0;
  append_bits(block, &pos, 2, 4);
  append_bits(block, &pos, 10, 9);
  for (unsigned i = 0; i < 10; i += 2)
    append_bits(block, &pos, 45 * symbols[i] + symbols[i + 1], 11);
  /* Four zero terminator bits end byte 9. */
  for (unsigned i = 9; i < 13; ++i) block[i] = i & 1 ? 0xec : 0x11;

  /* Leading monic coefficient omitted, roots 2^0 through 2^12 in GF(256). */
  static const uint8_t generator[13] = {137,73,227,17,177,17,52,13,46,43,83,132,120};
  uint8_t *parity = block + 13;
  for (unsigned i = 0; i < 13; ++i) {
    uint8_t factor = block[i] ^ parity[0];
    for (unsigned k = 0; k < 13; ++k)
      parity[k] = (k == 12 ? 0 : parity[k + 1]) ^ multiply(factor, generator[k]);
  }
  return true;
}

static void finder(MicbandPairQr *qr, unsigned x, unsigned y) {
  static const uint8_t pattern[] = {127,65,93,93,93,65,127};
  for (unsigned i = 0; i < 7; ++i) qr->rows[y + i] |= (uint32_t)pattern[i] << x;
}

static void format(MicbandPairQr *qr, unsigned mask) {
  unsigned value = (3u << 3) | mask; /* Q */
  unsigned rem = value << 10;
  for (int i = 14; i >= 10; --i)
    if (rem & (1u << i)) rem ^= 0x537u << (i - 10);
  unsigned bits = ((value << 10) | rem) ^ 0x5412u;
  for (unsigned i = 0; i < 15; ++i) {
    if (!(bits & (1u << i))) continue;
    if (i < 8) {
      qr->rows[i < 6 ? i : i + 1] |= 1u << 8;
      qr->rows[8] |= 1u << (20 - i);
    } else {
      qr->rows[8] |= 1u << (i == 8 ? 7 : 14 - i);
      qr->rows[i + 6] |= 1u << 8;
    }
  }
}

static bool masked(unsigned mask, unsigned x, unsigned y) {
  switch (mask) {
    case 0: return (x + y) % 2 == 0;
    case 1: return y % 2 == 0;
    case 2: return x % 3 == 0;
    case 3: return (x + y) % 3 == 0;
    case 4: return (y / 2 + x / 3) % 2 == 0;
    case 5: return (x * y) % 6 == 0;
    case 6: return ((x * y) % 2 + (x * y) % 3) % 2 == 0;
    default: return ((x + y) % 2 + (x * y) % 3) % 2 == 0;
  }
}

static void layout(MicbandPairQr *qr, const uint8_t *block, unsigned mask) {
  finder(qr, 0, 0);
  finder(qr, 14, 0);
  finder(qr, 0, 14);
  for (int i = 8; i <= 12; i += 2) {
    qr->rows[i] |= 1u << 6;
    qr->rows[6] |= 1u << i;
  }
  qr->rows[13] |= 1u << 8;
  format(qr, mask);
  unsigned bit = 0;
  bool up = true;
  for (int right = 20; right > 0; right -= 2, up = !up) {
    if (right == 6) --right;
    for (int i = 0; i < 21; ++i) {
      int y = up ? 20 - i : i;
      for (int x = right; x >= right - 1; --x) {
        /* The three corners include separators and both copies of format bits. */
        if (y == 6 || (y < 9 && (x < 9 || x >= 13)) || (y >= 13 && x < 9)) continue;
        bool dark = (block[bit / 8] >> (7 - bit % 8)) & 1;
        if (dark != masked(mask, x, y)) qr->rows[y] |= 1u << x;
        ++bit;
      }
    }
  }
}

/* Score runs, finder-like sequences, equal 2x2 blocks and dark balance. */
static int penalty(const MicbandPairQr *qr) {
  int score = 0, dark = 0;
  for (unsigned i = 0; i < 21; ++i) {
    for (unsigned axis = 0; axis < 2; ++axis) {
      unsigned window = 0, run = 0;
      for (unsigned j = 0; j < 21; ++j) {
        bool cell = axis ? micband_pair_qr_dark(qr, i, j) : micband_pair_qr_dark(qr, j, i);
        run = (window & 1) == cell ? run + 1 : 1;
        if (run >= 5) score += run == 5 ? 3 : 1;
        window = ((window << 1) | cell) & 0x7ffu;
        if (j >= 10 && (window == 0x5d0 || window == 0x05d)) score += 40;
        if (axis) continue;
        dark += cell;
        if (i && j && cell == micband_pair_qr_dark(qr, j - 1, i) &&
            cell == micband_pair_qr_dark(qr, j, i - 1) &&
            cell == micband_pair_qr_dark(qr, j - 1, i - 1)) score += 3;
      }
    }
  }
  int imbalance = 2 * dark - 441;
  return score + 10 * ((imbalance < 0 ? -imbalance : imbalance) * 10 / 441);
}

bool micband_pair_qr_encode(MicbandPairQr *qr, unsigned board, const char *id) {
  if (!qr) return false;
  memset(qr, 0, sizeof(*qr));
  uint8_t block[26] = {0};
  if (!make_block(block, board, id)) return false;
  int best = 0;
  for (unsigned mask = 0; mask < 8; ++mask) {
    MicbandPairQr candidate = {0};
    layout(&candidate, block, mask);
    int score = penalty(&candidate);
    if (!mask || score < best) {
      best = score;
      *qr = candidate;
    }
  }
  return true;
}
