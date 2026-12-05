/*
 * SHA-256 et HMAC-SHA256 (C99, sans dépendance). Utilisés pour authentifier les ordres de largage.
 * Vérifiés sur PC contre hashlib/hmac de Python (test/test_crypto.c).
 */
#ifndef HMAC_SHA256_H
#define HMAC_SHA256_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t h[8];
    uint8_t  buf[64];
    uint64_t total;   /* octets traités */
    size_t   blen;    /* octets en attente dans buf */
} sha256_ctx;

void sha256_init(sha256_ctx *c);
void sha256_update(sha256_ctx *c, const uint8_t *data, size_t len);
void sha256_final(sha256_ctx *c, uint8_t out[32]);
void sha256(const uint8_t *data, size_t len, uint8_t out[32]);

void hmac_sha256(const uint8_t *key, size_t klen, const uint8_t *msg, size_t mlen, uint8_t out[32]);

/* Comparaison en temps constant : 1 si égaux, 0 sinon. */
int ct_equal(const uint8_t *a, const uint8_t *b, size_t len);

#ifdef __cplusplus
}
#endif

#endif
