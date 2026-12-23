/*
 * BLE 认证 v1 底层原语。
 *
 * 采用"配对码绑定 + 每连接挑战-响应"的应用层认证:
 * 无绑定令牌 = 开放模式(兼容旧 App,配对由新 App 主动发起);
 * 有令牌 = 强制模式,未认证连接的所有命令被拒。
 * 本文件只提供密码学原语与调试注入;协议状态机在 micband_sf32_app.cpp。
 *
 * SHA-256 为标准公开算法的紧凑实现,避免把 SDK mbedtls 拖进 Kconfig。
 */

#include "micband_sf32_auth.h"

#include <rtthread.h>
#include <string.h>

#include "bf0_hal.h"

/* ============ TRNG ============ */

static RNG_HandleTypeDef g_auth_rng;
static bool g_auth_rng_ready = false;

bool micband_auth_random_bytes(uint8_t *out, size_t len) {
  if (!out || len == 0) return false;
  if (!g_auth_rng_ready) {
    memset(&g_auth_rng, 0, sizeof(g_auth_rng));
    g_auth_rng.Instance = hwp_trng;
    if (HAL_RNG_Init(&g_auth_rng) != HAL_OK) {
      rt_kprintf("[micband] auth rng init failed\n");
      return false;
    }
    uint32_t seed = 0;
    if (HAL_RNG_Generate(&g_auth_rng, &seed, 1) != HAL_OK) {
      rt_kprintf("[micband] auth rng seed failed\n");
      return false;
    }
    g_auth_rng_ready = true;
  }
  for (size_t i = 0; i < len; i += 4) {
    uint32_t v = 0;
    if (HAL_RNG_Generate(&g_auth_rng, &v, 0) != HAL_OK) return false;
    for (size_t j = 0; j < 4 && i + j < len; ++j) {
      out[i + j] = (uint8_t)(v >> (8 * j));
    }
  }
  return true;
}

/* ============ SHA-256(FIPS 180-4)============ */

typedef struct {
  uint32_t state[8];
  uint64_t bitlen;
  uint8_t data[64];
  uint32_t datalen;
} MicbandSha256Ctx;

static const uint32_t k_sha256_k[64] = {
    0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1,
    0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be, 0x550c7dc3,
    0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786,
    0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa, 0x5cb0a9dc, 0x76f988da,
    0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147,
    0x06ca6351, 0x14292967, 0x27b70a85, 0x2e1b2138, 0x4d2c6dfc, 0x53380d13,
    0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b,
    0xc24b8b70, 0xc76c51a3, 0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070,
    0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a,
    0x5b9cca4f, 0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208,
    0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

#define MB_ROTR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void micband_sha256_transform(MicbandSha256Ctx *ctx, const uint8_t *data) {
  uint32_t m[64];
  uint32_t a, b, c, d, e, f, g, h;
  for (int i = 0; i < 16; ++i) {
    m[i] = ((uint32_t)data[i * 4] << 24) | ((uint32_t)data[i * 4 + 1] << 16) |
           ((uint32_t)data[i * 4 + 2] << 8) | (uint32_t)data[i * 4 + 3];
  }
  for (int i = 16; i < 64; ++i) {
    const uint32_t s0 = MB_ROTR(m[i - 15], 7) ^ MB_ROTR(m[i - 15], 18) ^ (m[i - 15] >> 3);
    const uint32_t s1 = MB_ROTR(m[i - 2], 17) ^ MB_ROTR(m[i - 2], 19) ^ (m[i - 2] >> 10);
    m[i] = m[i - 16] + s0 + m[i - 7] + s1;
  }
  a = ctx->state[0];
  b = ctx->state[1];
  c = ctx->state[2];
  d = ctx->state[3];
  e = ctx->state[4];
  f = ctx->state[5];
  g = ctx->state[6];
  h = ctx->state[7];
  for (int i = 0; i < 64; ++i) {
    const uint32_t s1 = MB_ROTR(e, 6) ^ MB_ROTR(e, 11) ^ MB_ROTR(e, 25);
    const uint32_t ch = (e & f) ^ ((~e) & g);
    const uint32_t t1 = h + s1 + ch + k_sha256_k[i] + m[i];
    const uint32_t s0 = MB_ROTR(a, 2) ^ MB_ROTR(a, 13) ^ MB_ROTR(a, 22);
    const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
    const uint32_t t2 = s0 + maj;
    h = g;
    g = f;
    f = e;
    e = d + t1;
    d = c;
    c = b;
    b = a;
    a = t1 + t2;
  }
  ctx->state[0] += a;
  ctx->state[1] += b;
  ctx->state[2] += c;
  ctx->state[3] += d;
  ctx->state[4] += e;
  ctx->state[5] += f;
  ctx->state[6] += g;
  ctx->state[7] += h;
}

static void micband_sha256_init(MicbandSha256Ctx *ctx) {
  ctx->datalen = 0;
  ctx->bitlen = 0;
  ctx->state[0] = 0x6a09e667;
  ctx->state[1] = 0xbb67ae85;
  ctx->state[2] = 0x3c6ef372;
  ctx->state[3] = 0xa54ff53a;
  ctx->state[4] = 0x510e527f;
  ctx->state[5] = 0x9b05688c;
  ctx->state[6] = 0x1f83d9ab;
  ctx->state[7] = 0x5be0cd19;
}

static void micband_sha256_update(MicbandSha256Ctx *ctx, const uint8_t *data, size_t len) {
  for (size_t i = 0; i < len; ++i) {
    ctx->data[ctx->datalen] = data[i];
    ctx->datalen += 1;
    if (ctx->datalen == 64) {
      micband_sha256_transform(ctx, ctx->data);
      ctx->bitlen += 512;
      ctx->datalen = 0;
    }
  }
}

static void micband_sha256_final(MicbandSha256Ctx *ctx, uint8_t out[32]) {
  uint32_t i = ctx->datalen;
  ctx->bitlen += (uint64_t)ctx->datalen * 8;
  ctx->data[i++] = 0x80;
  if (i > 56) {
    while (i < 64) ctx->data[i++] = 0x00;
    micband_sha256_transform(ctx, ctx->data);
    i = 0;
  }
  while (i < 56) ctx->data[i++] = 0x00;
  for (int j = 7; j >= 0; --j) ctx->data[i++] = (uint8_t)(ctx->bitlen >> (j * 8));
  micband_sha256_transform(ctx, ctx->data);
  for (int j = 0; j < 8; ++j) {
    out[j * 4] = (uint8_t)(ctx->state[j] >> 24);
    out[j * 4 + 1] = (uint8_t)(ctx->state[j] >> 16);
    out[j * 4 + 2] = (uint8_t)(ctx->state[j] >> 8);
    out[j * 4 + 3] = (uint8_t)(ctx->state[j]);
  }
}

void micband_auth_sha256(const uint8_t *msg, size_t msg_len, uint8_t out[32]) {
  MicbandSha256Ctx ctx;
  micband_sha256_init(&ctx);
  micband_sha256_update(&ctx, msg, msg_len);
  micband_sha256_final(&ctx, out);
}

void micband_auth_hmac_sha256(const uint8_t *key, size_t key_len,
                              const uint8_t *msg, size_t msg_len,
                              uint8_t out[32]) {
  uint8_t key_block[64];
  uint8_t pad[64];
  uint8_t inner[32];
  MicbandSha256Ctx ctx;

  memset(key_block, 0, sizeof(key_block));
  if (key_len > 64) {
    micband_auth_sha256(key, key_len, key_block);
  } else {
    memcpy(key_block, key, key_len);
  }

  for (int i = 0; i < 64; ++i) pad[i] = key_block[i] ^ 0x36;
  micband_sha256_init(&ctx);
  micband_sha256_update(&ctx, pad, 64);
  micband_sha256_update(&ctx, msg, msg_len);
  micband_sha256_final(&ctx, inner);

  for (int i = 0; i < 64; ++i) pad[i] = key_block[i] ^ 0x5c;
  micband_sha256_init(&ctx);
  micband_sha256_update(&ctx, pad, 64);
  micband_sha256_update(&ctx, inner, 32);
  micband_sha256_final(&ctx, out);
}

/* ============ hex 工具 ============ */

void micband_auth_to_hex(const uint8_t *in, size_t len, char *out) {
  static const char digits[] = "0123456789abcdef";
  for (size_t i = 0; i < len; ++i) {
    out[i * 2] = digits[in[i] >> 4];
    out[i * 2 + 1] = digits[in[i] & 0x0f];
  }
  out[len * 2] = 0;
}

static int micband_hex_nibble(char c) {
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'f') return c - 'a' + 10;
  if (c >= 'A' && c <= 'F') return c - 'A' + 10;
  return -1;
}

bool micband_auth_from_hex(const char *hex, uint8_t *out, size_t out_len) {
  if (!hex || !out) return false;
  for (size_t i = 0; i < out_len; ++i) {
    const int hi = micband_hex_nibble(hex[i * 2]);
    const int lo = micband_hex_nibble(hex[i * 2 + 1]);
    if (hi < 0 || lo < 0) return false;
    out[i] = (uint8_t)((hi << 4) | lo);
  }
  return true;
}

bool micband_auth_hex_equal(const char *a, const char *b) {
  if (!a || !b) return false;
  while (*a && *b) {
    char ca = *a++;
    char cb = *b++;
    if (ca >= 'A' && ca <= 'F') ca = (char)(ca - 'A' + 'a');
    if (cb >= 'A' && cb <= 'F') cb = (char)(cb - 'A' + 'a');
    if (ca != cb) return false;
  }
  return *a == 0 && *b == 0;
}

/* ============ mbctl 串口注入(调试/测试)============ */

static bool g_serial_trusted = false;

bool micband_auth_serial_trusted(void) {
  return g_serial_trusted;
}

#ifdef RT_USING_FINSH
#include <finsh.h>

extern void micband_sf32_app_on_control(const uint8_t *data, size_t len);

/* mbctl [-u] [-x] <json|hex>:把 JSON 注入 control 通道(与 BLE 完全同路)。
 * 物理串口默认视为可信(绕过门禁);-u 模拟未认证的外来客户端;
 * x 载荷为 hex 编码(msh 会剥参数里的双引号,含引号 JSON 必须走 hex)。 */
static int mbctl(int argc, char **argv) {
  char buf[240];
  size_t off = 0;
  int first = 1;
  bool trusted = true;
  bool hex_mode = false;

  while (first < argc && argv[first][0] == '-') {
    if (strcmp(argv[first], "-u") == 0) {
      trusted = false;
    } else if (strcmp(argv[first], "-x") == 0) {
      hex_mode = true;
    } else {
      rt_kprintf("usage: mbctl [-u] [-x] <json|hex>\n");
      return -1;
    }
    first += 1;
  }
  if (argc <= first) {
    rt_kprintf("usage: mbctl [-u] [-x] <json|hex>\n");
    return -1;
  }
  buf[0] = 0;
  for (int i = first; i < argc; ++i) {
    const size_t n = strlen(argv[i]);
    if (off + n + 2 >= sizeof(buf)) {
      rt_kprintf("mbctl: payload too long\n");
      return -1;
    }
    if (i > first) buf[off++] = ' ';
    memcpy(buf + off, argv[i], n);
    off += n;
    buf[off] = 0;
  }
  if (hex_mode) {
    if (off % 2 != 0 || off / 2 == 0) {
      rt_kprintf("mbctl: bad hex length\n");
      return -1;
    }
    uint8_t decoded[120];
    const size_t decoded_len = off / 2;
    if (decoded_len > sizeof(decoded) || !micband_auth_from_hex(buf, decoded, decoded_len)) {
      rt_kprintf("mbctl: bad hex payload\n");
      return -1;
    }
    g_serial_trusted = trusted;
    micband_sf32_app_on_control(decoded, decoded_len);
    g_serial_trusted = false;
    return 0;
  }
  g_serial_trusted = trusted;
  micband_sf32_app_on_control((const uint8_t *)buf, off);
  g_serial_trusted = false;
  return 0;
}
MSH_CMD_EXPORT(mbctl, inject micband control json);

/* ============ OTA:离线安装触发 ============
 * 串口手动触发 OTA:先把 flash-package 写进 DFU_DOWNLOAD_REGION(0x12780000),
 * 再执行本命令 -> dfu_package_install_set 校验(magic+crc)+置重启标记 ->
 * 重启进 dfu.bin 装 hcpu -> 再重启进新固件。参考 SiFli peripheral_with_ota 的 ota_set。 */
#ifdef BSP_USING_DFU
#include "dfu_service.h"
static int otainstall(int argc, char **argv) {
  (void)argc;
  (void)argv;
  rt_kprintf("[micband] otainstall: dfu_package_install_set()...\n");
  uint8_t r = dfu_package_install_set();
  rt_kprintf("[micband] dfu_package_install_set ret=%d\n", (int)r);
  if (r == 0) {
    rt_kprintf("[micband] OTA staged, reboot into installer...\n");
    rt_thread_mdelay(300);
    HAL_PMU_Reboot();
  } else {
    rt_kprintf("[micband] OTA rejected (check package magic/crc)\n");
  }
  return r;
}
MSH_CMD_EXPORT(otainstall, trigger offline OTA install from download region);
#endif /* BSP_USING_DFU */
#endif /* RT_USING_FINSH */
