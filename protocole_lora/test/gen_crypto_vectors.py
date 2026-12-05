#!/usr/bin/env python3
"""Génère crypto_vectors.h à partir de hashlib/hmac de Python (référence indépendante)."""
import hashlib, hmac, random

random.seed(12345)
def arr(b): return "{" + ",".join(f"0x{x:02x}" for x in b) + "}" if b else "{0}"

lines = ["/* Généré par gen_crypto_vectors.py : ne pas modifier à la main. */",
         "typedef struct { size_t len; const uint8_t *data; uint8_t digest[32]; } sha_vec_t;",
         "typedef struct { size_t klen, mlen; const uint8_t *key; const uint8_t *msg; uint8_t mac[32]; } hmac_vec_t;"]
sha, hm = [], []
for i, n in enumerate([0, 1, 3, 55, 56, 57, 63, 64, 65, 119, 120, 128, 200]):
    d = bytes(random.randrange(256) for _ in range(n))
    lines.append(f"static const uint8_t sd{i}[] = {arr(d)};")
    sha.append(f"  {{ {n}, sd{i}, {arr(hashlib.sha256(d).digest())} }}")
for i, (kl, ml) in enumerate([(20, 8), (4, 28), (32, 50), (64, 10), (100, 77), (1, 0), (32, 15)]):
    k = bytes(random.randrange(256) for _ in range(kl)); m = bytes(random.randrange(256) for _ in range(ml))
    lines.append(f"static const uint8_t hk{i}[] = {arr(k)};")
    lines.append(f"static const uint8_t hm{i}[] = {arr(m)};")
    hm.append(f"  {{ {kl}, {ml}, hk{i}, hm{i}, {arr(hmac.new(k, m, hashlib.sha256).digest())} }}")
lines.append("static const sha_vec_t SHA_VECS[] = {\n" + ",\n".join(sha) + "\n};")
lines.append("static const hmac_vec_t HMAC_VECS[] = {\n" + ",\n".join(hm) + "\n};")
open("crypto_vectors.h", "w").write("\n".join(lines) + "\n")
print("crypto_vectors.h généré :", len(sha), "SHA-256 et", len(hm), "HMAC")
