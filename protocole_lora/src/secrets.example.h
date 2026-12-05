#pragma once
/*
 * Clé secrète partagée par les nœuds (32 octets). Elle signe les autorisations de largage.
 * CETTE VALEUR EST UN EXEMPLE PUBLIC : la remplacer avant tout essai réel (python tools/gen_key.py),
 * flasher les mêmes octets sur les cartes, et ne jamais publier ce fichier : il est ignoré par git, copier secrets.example.h en secrets.h puis remplacer la clé.
 * Mode automatique : la carte de la station sol n'a pas besoin de la clé, on peut y mettre n'importe quelles valeurs.
 */
#include <stdint.h>

#define MESH_KEY_IS_PLACEHOLDER 1

static const uint8_t MESH_KEY[32] = {
    0x00, 0x01, 0x02, 0x03, 0x04, 0x05, 0x06, 0x07, 0x08, 0x09, 0x0A, 0x0B, 0x0C, 0x0D, 0x0E, 0x0F,
    0x10, 0x11, 0x12, 0x13, 0x14, 0x15, 0x16, 0x17, 0x18, 0x19, 0x1A, 0x1B, 0x1C, 0x1D, 0x1E, 0x1F
};
