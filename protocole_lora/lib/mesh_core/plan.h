/*
 * Plan de largage : liste de points (waypoints, point de largage, point d'impact),
 * transport en fragments sur la radio, et empreinte pour lier l'autorisation au contenu exact.
 *
 * Altitudes : décimètres au-dessus du point de décollage (référence relative).
 * Fragment (PLAN_FRAG) : plan_id u16, idx u8, total u8, n u8, puis 1 ou 2 points de 11 octets
 *   (kind u8, lat i32, lon i32, alt i16) -> 5 + 11 x (1 ou 2) octets, au plus 27.
 */
#ifndef PLAN_H
#define PLAN_H

#include <stdint.h>
#include "lora_proto.h"

#ifdef __cplusplus
extern "C" {
#endif

#define PLAN_MAX_ITEMS      12
#define PLAN_ITEMS_PER_FRAG 2
#define PLAN_MAX_FRAGS      (PLAN_MAX_ITEMS / PLAN_ITEMS_PER_FRAG)

typedef enum { PLAN_WAYPOINT = 0, PLAN_RELEASE = 1, PLAN_IMPACT = 2 } plan_kind_t;

typedef struct {
    uint8_t kind;
    int32_t lat_e7;
    int32_t lon_e7;
    int16_t alt_dm;
} plan_item_t;

typedef struct {
    uint16_t    plan_id;    /* 0 et 0xFFFF réservés */
    uint8_t     n;
    plan_item_t items[PLAN_MAX_ITEMS];
} plan_t;

/* 0 si valide. Négatif sinon : -1 identifiant, -2 nombre de points, -3 genre inconnu,
   -4 il faut exactement un point de largage et un point d'impact, -5 coordonnées hors limites. */
int plan_validate(const plan_t *p);

/* 8 octets : début de SHA-256 d'une sérialisation canonique (identifiant, nombre, points). */
void plan_hash(const plan_t *p, uint8_t out[8]);

uint8_t plan_frag_count(const plan_t *p);
void    plan_pack_frag(lp_frame_t *f, const plan_t *p, uint8_t idx);   /* renseigne type et charge utile */

typedef struct {
    plan_t   plan;
    uint16_t mask;     /* fragments reçus */
    uint8_t  total;    /* nombre de fragments attendu */
    uint8_t  active;   /* au moins un fragment reçu */
} plan_rx_t;

void     plan_rx_reset(plan_rx_t *r);
/* 1 : ce fragment complète le plan. 0 : accepté (ou déjà reçu). -1 : fragment invalide. */
int      plan_rx_add(plan_rx_t *r, const lp_frame_t *f);
uint16_t plan_full_mask(uint8_t total);
int      plan_rx_complete(const plan_rx_t *r);

#ifdef __cplusplus
}
#endif

#endif
