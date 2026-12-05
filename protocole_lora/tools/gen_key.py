#!/usr/bin/env python3
"""Génère une clé aléatoire de 32 octets au format du fichier src/secrets.h."""
import os

k = os.urandom(32)
print("static const uint8_t MESH_KEY[32] = {")
for i in range(0, 32, 16):
    print("    " + ", ".join(f"0x{b:02X}" for b in k[i:i + 16]) + ("," if i == 0 else ""))
print("};")
print("// Remplacer aussi : #define MESH_KEY_IS_PLACEHOLDER 1  ->  0")
