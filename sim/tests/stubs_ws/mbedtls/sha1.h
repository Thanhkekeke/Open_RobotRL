#pragma once
// Real SHA1 (host test) — API giong mbedtls_sha1 context de test dung accept key RFC6455
#include <cstdint>
#include <cstddef>
#include <cstring>

struct mbedtls_sha1_context {
  uint32_t h[5];
  uint64_t len;
  uint8_t buf[64];
  size_t n;
};

static inline void mbedtls_sha1_init(mbedtls_sha1_context *c) {
  c->h[0] = 0x67452301; c->h[1] = 0xEFCDAB89; c->h[2] = 0x98BADCFE;
  c->h[3] = 0x10325476; c->h[4] = 0xC3D2E1F0;
  c->len = 0; c->n = 0;
}
static inline void mbedtls_sha1_free(mbedtls_sha1_context *) {}
static inline uint32_t sha1_rol(uint32_t v, int s) { return (v << s) | (v >> (32 - s)); }
static void sha1_block(mbedtls_sha1_context *c, const uint8_t *p) {
  uint32_t w[80];
  for (int i = 0; i < 16; i++)
    w[i] = ((uint32_t)p[4 * i] << 24) | ((uint32_t)p[4 * i + 1] << 16) |
           ((uint32_t)p[4 * i + 2] << 8) | (uint32_t)p[4 * i + 3];
  for (int i = 16; i < 80; i++) w[i] = sha1_rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
  uint32_t a = c->h[0], b = c->h[1], cc = c->h[2], d = c->h[3], e = c->h[4];
  for (int i = 0; i < 80; i++) {
    uint32_t f, k;
    if (i < 20) { f = (b & cc) | ((~b) & d); k = 0x5A827999; }
    else if (i < 40) { f = b ^ cc ^ d; k = 0x6ED9EBA1; }
    else if (i < 60) { f = (b & cc) | (b & d) | (cc & d); k = 0x8F1BBCDC; }
    else { f = b ^ cc ^ d; k = 0xCA62C1D6; }
    uint32_t t = sha1_rol(a, 5) + f + e + k + w[i];
    e = d; d = cc; cc = sha1_rol(b, 30); b = a; a = t;
  }
  c->h[0] += a; c->h[1] += b; c->h[2] += cc; c->h[3] += d; c->h[4] += e;
}
static inline int mbedtls_sha1_starts(mbedtls_sha1_context *c) { mbedtls_sha1_init(c); return 0; }
static inline int mbedtls_sha1_update(mbedtls_sha1_context *c, const unsigned char *data, size_t len) {
  c->len += len;
  while (len) {
    size_t take = (len < 64 - c->n) ? len : (64 - c->n);
    memcpy(c->buf + c->n, data, take);
    c->n += take; data += take; len -= take;
    if (c->n == 64) { sha1_block(c, c->buf); c->n = 0; }
  }
  return 0;
}
static inline int mbedtls_sha1_finish(mbedtls_sha1_context *c, unsigned char out[20]) {
  uint64_t bits = c->len * 8;
  uint8_t pad = 0x80;
  mbedtls_sha1_update(c, &pad, 1);
  uint8_t z = 0;
  while (c->n != 56) mbedtls_sha1_update(c, &z, 1);
  uint8_t lb[8];
  for (int i = 0; i < 8; i++) lb[i] = (uint8_t)(bits >> (56 - 8 * i));
  mbedtls_sha1_update(c, lb, 8);
  for (int i = 0; i < 5; i++) {
    out[4 * i] = (uint8_t)(c->h[i] >> 24);
    out[4 * i + 1] = (uint8_t)(c->h[i] >> 16);
    out[4 * i + 2] = (uint8_t)(c->h[i] >> 8);
    out[4 * i + 3] = (uint8_t)c->h[i];
  }
  return 0;
}
