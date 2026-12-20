#pragma once
// Real base64 encode (host test) — API giong mbedtls_base64_encode
#include <cstddef>

static inline int mbedtls_base64_encode(unsigned char *dst, size_t dlen, size_t *olen,
                                        const unsigned char *src, size_t slen) {
  static const char T[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  size_t need = ((slen + 2) / 3) * 4;
  if (dlen < need + 1) return -1;
  size_t o = 0, i = 0;
  while (i + 2 < slen) {
    uint32_t v = ((uint32_t)src[i] << 16) | ((uint32_t)src[i + 1] << 8) | src[i + 2];
    dst[o++] = (unsigned char)T[(v >> 18) & 63];
    dst[o++] = (unsigned char)T[(v >> 12) & 63];
    dst[o++] = (unsigned char)T[(v >> 6) & 63];
    dst[o++] = (unsigned char)T[v & 63];
    i += 3;
  }
  if (i + 1 == slen) {
    uint32_t v = (uint32_t)src[i] << 16;
    dst[o++] = (unsigned char)T[(v >> 18) & 63];
    dst[o++] = (unsigned char)T[(v >> 12) & 63];
    dst[o++] = '=';
    dst[o++] = '=';
  } else if (i + 2 == slen) {
    uint32_t v = ((uint32_t)src[i] << 16) | ((uint32_t)src[i + 1] << 8);
    dst[o++] = (unsigned char)T[(v >> 18) & 63];
    dst[o++] = (unsigned char)T[(v >> 12) & 63];
    dst[o++] = (unsigned char)T[(v >> 6) & 63];
    dst[o++] = '=';
  }
  dst[o] = 0;
  *olen = o;
  return 0;
}
