#include <stdio.h>
#include <string.h>
#include "hmac_sha256.h"
#include "crypto_vectors.h"

static int failures = 0;
#define CHECK(c, m) do { if (!(c)) { printf("ECHEC : %s (ligne %d)\n", m, __LINE__); failures++; } } while (0)

int main(void)
{
    uint8_t out[32];
    for (size_t i = 0; i < sizeof(SHA_VECS) / sizeof(SHA_VECS[0]); i++) {
        sha256(SHA_VECS[i].data, SHA_VECS[i].len, out);
        CHECK(memcmp(out, SHA_VECS[i].digest, 32) == 0, "SHA-256 identique a hashlib");
    }
    for (size_t i = 0; i < sizeof(HMAC_VECS) / sizeof(HMAC_VECS[0]); i++) {
        hmac_sha256(HMAC_VECS[i].key, HMAC_VECS[i].klen, HMAC_VECS[i].msg, HMAC_VECS[i].mlen, out);
        CHECK(memcmp(out, HMAC_VECS[i].mac, 32) == 0, "HMAC-SHA256 identique a Python");
    }
    /* Mise à jour en plusieurs morceaux = un seul bloc */
    sha256_ctx c; uint8_t a[32], b[32];
    sha256_init(&c); sha256_update(&c, (const uint8_t *)"ab", 2); sha256_update(&c, (const uint8_t *)"c", 1); sha256_final(&c, a);
    sha256((const uint8_t *)"abc", 3, b);
    CHECK(memcmp(a, b, 32) == 0, "update fragmente");
    CHECK(ct_equal(a, b, 32) == 1 && ct_equal(a, SHA_VECS[1].digest, 32) == 0, "ct_equal");

    if (failures == 0) printf("Tests crypto : OK (%zu SHA-256, %zu HMAC).\n",
        sizeof(SHA_VECS) / sizeof(SHA_VECS[0]), sizeof(HMAC_VECS) / sizeof(HMAC_VECS[0]));
    return failures ? 1 : 0;
}
