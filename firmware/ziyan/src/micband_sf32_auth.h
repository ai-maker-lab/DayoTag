#pragma once

#include <stddef.h>
#include <stdint.h>

#ifndef __cplusplus
#include <stdbool.h>
#endif

#ifdef __cplusplus
extern "C" {
#endif

/*
 * BLE 认证 v1 的底层原语(micband_sf32_auth.c):
 * TRNG 随机数、自带 SHA-256/HMAC(不依赖 SDK mbedtls 配置)、hex 工具、
 * 串口注入信任标记(mbctl 调试命令)。协议状态机在 micband_sf32_app.cpp。
 */

/* TRNG 随机字节(懒初始化;失败返回 false,调用方必须拒绝而非降级) */
bool micband_auth_random_bytes(uint8_t *out, size_t len);

void micband_auth_sha256(const uint8_t *msg, size_t msg_len, uint8_t out[32]);
void micband_auth_hmac_sha256(const uint8_t *key, size_t key_len,
                              const uint8_t *msg, size_t msg_len,
                              uint8_t out[32]);

/* out 需要 2*len+1 字节,输出小写 hex */
void micband_auth_to_hex(const uint8_t *in, size_t len, char *out);
bool micband_auth_from_hex(const char *hex, uint8_t *out, size_t out_len);
/* 不区分大小写的 hex 串比较(长度须相同) */
bool micband_auth_hex_equal(const char *a, const char *b);

/* mbctl 串口注入期间为 true(物理串口=本地调试通道,门禁放行) */
bool micband_auth_serial_trusted(void);

#ifdef __cplusplus
}
#endif
