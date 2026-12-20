#pragma once
#include <cstddef>
static inline int mbedtls_base64_encode(unsigned char* dst, size_t dlen, size_t* olen, const unsigned char* src, size_t slen) {
  if (dlen < 4) return -1; *olen = 4; dst[0]='A'; dst[1]='A'; dst[2]='A'; dst[3]='A'; return 0;
}
