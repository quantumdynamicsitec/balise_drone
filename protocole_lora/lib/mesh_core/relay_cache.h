/*
 * Mémoire des dernières trames vues (source, numéro de séquence), pour ne traiter et ne relayer
 * chaque trame qu'une fois dans un réseau où plusieurs chemins existent.
 * Les entrées expirent : les numéros de séquence tournent (0 à 255), une vieille entrée ne doit
 * jamais faire rejeter une nouvelle trame.
 */
#ifndef RELAY_CACHE_H
#define RELAY_CACHE_H

#include <stdint.h>

#define RELAY_CACHE_SIZE   16
#define RELAY_CACHE_TTL_MS 10000u

typedef struct {
    uint16_t key[RELAY_CACHE_SIZE];
    uint32_t t[RELAY_CACHE_SIZE];
    uint8_t  idx;
} relay_cache_t;

static inline void relay_cache_init(relay_cache_t *c)
{
    for (int i = 0; i < RELAY_CACHE_SIZE; i++) { c->key[i] = 0xFFFFu; c->t[i] = 0; }   /* source <= 15 : 0xFFFF n'existe pas */
    c->idx = 0;
}

/* Renvoie 1 si la trame a déjà été vue récemment, sinon l'enregistre et renvoie 0. */
static inline int relay_cache_seen(relay_cache_t *c, uint8_t src, uint8_t seq, uint32_t now_ms)
{
    uint16_t k = (uint16_t)(((uint16_t)(src & 0x0Fu) << 8) | seq);
    for (int i = 0; i < RELAY_CACHE_SIZE; i++)
        if (c->key[i] == k && (uint32_t)(now_ms - c->t[i]) < RELAY_CACHE_TTL_MS) return 1;
    c->key[c->idx] = k;
    c->t[c->idx] = now_ms;
    c->idx = (uint8_t)((c->idx + 1) % RELAY_CACHE_SIZE);
    return 0;
}

#endif
