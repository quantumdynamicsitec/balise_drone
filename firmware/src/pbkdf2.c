#include "pbkdf2.h"
#include <string.h>

typedef struct { uint32_t h[8]; uint8_t buf[64]; size_t n; uint64_t total; } sha_t;
static const uint32_t K[64] = {
0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
#define ROR(x, n) (((x) >> (n)) | ((x) << (32 - (n))))

static void block(sha_t *s, const uint8_t *p) {
    uint32_t w[64], a, b, c, d, e, f, g, h;
    for (int i = 0; i < 16; i++) w[i] = (uint32_t)p[4*i] << 24 | (uint32_t)p[4*i+1] << 16 | (uint32_t)p[4*i+2] << 8 | p[4*i+3];
    for (int i = 16; i < 64; i++) {
        uint32_t s0 = ROR(w[i-15], 7) ^ ROR(w[i-15], 18) ^ (w[i-15] >> 3), s1 = ROR(w[i-2], 17) ^ ROR(w[i-2], 19) ^ (w[i-2] >> 10);
        w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    a = s->h[0]; b = s->h[1]; c = s->h[2]; d = s->h[3]; e = s->h[4]; f = s->h[5]; g = s->h[6]; h = s->h[7];
    for (int i = 0; i < 64; i++) {
        uint32_t t1 = h + (ROR(e, 6) ^ ROR(e, 11) ^ ROR(e, 25)) + ((e & f) ^ (~e & g)) + K[i] + w[i];
        uint32_t t2 = (ROR(a, 2) ^ ROR(a, 13) ^ ROR(a, 22)) + ((a & b) ^ (a & c) ^ (b & c));
        h = g; g = f; f = e; e = d + t1; d = c; c = b; b = a; a = t1 + t2;
    }
    s->h[0] += a; s->h[1] += b; s->h[2] += c; s->h[3] += d; s->h[4] += e; s->h[5] += f; s->h[6] += g; s->h[7] += h;
}
static void init(sha_t *s) {
    static const uint32_t iv[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    memcpy(s->h, iv, sizeof iv); s->n = 0; s->total = 0;
}
static void update(sha_t *s, const uint8_t *d, size_t len) {
    s->total += len;
    while (len) {
        size_t k = 64 - s->n; if (k > len) k = len;
        memcpy(s->buf + s->n, d, k); s->n += k; d += k; len -= k;
        if (s->n == 64) { block(s, s->buf); s->n = 0; }
    }
}
static void final(sha_t *s, uint8_t out[32]) {
    uint64_t bits = s->total * 8; uint8_t pad = 0x80;
    update(s, &pad, 1); pad = 0;
    while (s->n != 56) update(s, &pad, 1);
    uint8_t l[8]; for (int i = 0; i < 8; i++) l[i] = (uint8_t)(bits >> (56 - 8 * i));
    update(s, l, 8);
    for (int i = 0; i < 8; i++) { out[4*i] = s->h[i] >> 24; out[4*i+1] = s->h[i] >> 16; out[4*i+2] = s->h[i] >> 8; out[4*i+3] = s->h[i]; }
}
void bal_sha256(const uint8_t *d, size_t len, uint8_t out[32]) { sha_t s; init(&s); update(&s, d, len); final(&s, out); }

void bal_hmac_sha256(const uint8_t *key, size_t klen, const uint8_t *msg, size_t mlen, uint8_t out[32]) {
    uint8_t k[64] = {0}, ip[64], op[64], inner[32];
    if (klen > 64) bal_sha256(key, klen, k); else memcpy(k, key, klen);
    for (int i = 0; i < 64; i++) { ip[i] = k[i] ^ 0x36; op[i] = k[i] ^ 0x5c; }
    sha_t s; init(&s); update(&s, ip, 64); update(&s, msg, mlen); final(&s, inner);
    init(&s); update(&s, op, 64); update(&s, inner, 32); final(&s, out);
}

void bal_pbkdf2_sha256(const uint8_t *pw, size_t pwlen, const uint8_t *salt, size_t slen, uint32_t iter, uint8_t *out, size_t outlen) {
    uint32_t blk = 1;
    while (outlen) {
        uint8_t u[32], t[32], sb[64 + 4];
        if (slen > 64) return;                        /* sel de 64 octets au plus */
        memcpy(sb, salt, slen);
        sb[slen] = blk >> 24; sb[slen+1] = blk >> 16; sb[slen+2] = blk >> 8; sb[slen+3] = blk;
        bal_hmac_sha256(pw, pwlen, sb, slen + 4, u); memcpy(t, u, 32);
        for (uint32_t i = 1; i < iter; i++) { bal_hmac_sha256(pw, pwlen, u, 32, u); for (int j = 0; j < 32; j++) t[j] ^= u[j]; }
        size_t k = outlen < 32 ? outlen : 32; memcpy(out, t, k); out += k; outlen -= k; blk++;
    }
}
int bal_ct_equal(const uint8_t *a, const uint8_t *b, size_t n) { uint8_t d = 0; for (size_t i = 0; i < n; i++) d |= a[i] ^ b[i]; return d == 0; }
