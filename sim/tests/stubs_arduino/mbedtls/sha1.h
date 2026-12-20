#pragma once
#include <cstddef>
struct mbedtls_sha1_context { unsigned char x[128]; };
static inline void mbedtls_sha1_init(mbedtls_sha1_context*) {}
static inline void mbedtls_sha1_free(mbedtls_sha1_context*) {}
static inline int mbedtls_sha1_starts(mbedtls_sha1_context*) { return 0; }
static inline int mbedtls_sha1_update(mbedtls_sha1_context*, const unsigned char*, size_t) { return 0; }
static inline int mbedtls_sha1_finish(mbedtls_sha1_context*, unsigned char out[20]) { for (int i=0;i<20;i++) out[i]=0; return 0; }
