/* SHA-256, HMAC-SHA256 et PBKDF2-HMAC-SHA256 portables (aucune dependance). Teste contre hashlib. */
#ifndef PBKDF2_H
#define PBKDF2_H
#include <stddef.h>
#include <stdint.h>
void bal_sha256(const uint8_t *data, size_t len, uint8_t out[32]);
void bal_hmac_sha256(const uint8_t *key, size_t klen, const uint8_t *msg, size_t mlen, uint8_t out[32]);
void bal_pbkdf2_sha256(const uint8_t *pw, size_t pwlen, const uint8_t *salt, size_t slen, uint32_t iter, uint8_t *out, size_t outlen);
/* Comparaison en temps constant. */
int bal_ct_equal(const uint8_t *a, const uint8_t *b, size_t n);
#endif
