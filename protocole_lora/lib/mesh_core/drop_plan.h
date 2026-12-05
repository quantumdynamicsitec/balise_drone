/*
 * DROP_PLAN du dépôt Cohendrone (interfaces/mavlink/tunnel_payloads.md, ADR-0089), décodé et contrôlé côté largueur
 * quand le drone 2 n'a pas de calculateur compagnon (décision A-12 d'architecture_drones) : la carte LoRa remplace le
 * TANKER applicatif et doit refuser, comme lui, tout ce qui n'est pas un ordre sûr.
 *
 * Trame de 114 octets, petit-boutiste : plan_id u32, target_id u32, t_calcul_us u64, validite_s u16, etat u8,
 * n_points u8, cap_cdeg u16, agl_cm u16, vitesse_cms u16, sigma_cm u16, vent_cms u16, vent_dir_cdeg u16,
 * feu (lat, lon) i32 x2, largage (lat, lon) i32 x2, points i32 x16 (8 couples), crc16 u16 (CRC-16/CCITT-FALSE
 * sur les 112 octets précédents).
 */
#ifndef DROP_PLAN_H
#define DROP_PLAN_H

#include <stddef.h>
#include <stdint.h>
#include "plan.h"

#ifdef __cplusplus
extern "C" {
#endif

#define DP_SIZE        114u
#define DP_MAX_POINTS  8u
#define DP_ETAT_PROPOSE      1
#define DP_ETAT_ORDRE_VALIDE 2
#define DP_ETAT_ORDRE_AUTO   3

typedef struct {
    uint32_t plan_id, target_id;
    uint64_t t_calcul_us;
    uint16_t validite_s;
    uint8_t  etat, n_points;
    uint16_t cap_cdeg, agl_cm, vitesse_cms, sigma_cm, vent_cms, vent_dir_cdeg;
    int32_t  feu_lat, feu_lon, largage_lat, largage_lon;
    int32_t  pts[2 * DP_MAX_POINTS];
} drop_plan_t;

/* Décodage : 0, ou -1 longueur, -2 CRC, -3 nombre de points hors de 2..8, -4 état inconnu. */
int drop_plan_decode(const uint8_t *raw, size_t len, drop_plan_t *out);

/* Limites propres au largueur. Rien n'est supposé : une zone non renseignée refuse tout (fail-closed). */
typedef struct {
    uint8_t  zone_set;                 /* 1 une fois le centre et le rayon renseignés */
    int32_t  zone_lat_e7, zone_lon_e7; /* centre de la zone de vol */
    uint32_t zone_radius_m;            /* tous les points du plan, le feu et le largage doivent y rester */
    uint16_t agl_max_cm;               /* plafond de hauteur (règlement : 30 m -> 3000) */
    uint8_t  have_last;
    uint32_t last_plan_id;             /* dernier ordre accepté : rejoue interdit */
} dp_limits_t;

/* Refus de drop_plan_accept (valeurs négatives distinctes de celles du décodage) */
#define DP_REFUSE_PROPOSAL (-10)   /* un plan seulement proposé n'est jamais un ordre */
#define DP_REFUSE_REPLAY   (-11)   /* identifiant déjà vu ou plus ancien */
#define DP_REFUSE_NO_CLOCK (-12)   /* pas d'heure commune : impossible de juger la péremption, on refuse */
#define DP_REFUSE_EXPIRED  (-13)
#define DP_REFUSE_FUTURE   (-14)   /* daté du futur (plus de 2 s) */
#define DP_REFUSE_NO_ZONE  (-15)
#define DP_REFUSE_ZONE     (-16)   /* un point hors de la zone de vol */
#define DP_REFUSE_HEIGHT   (-17)   /* hauteur nulle ou au-dessus du plafond */

/* 0 si l'ordre peut être exécuté. `clock_ok` : l'heure commune (GPS) est disponible ; `now_us` : cette heure. */
int drop_plan_accept(const drop_plan_t *p, const dp_limits_t *lim, uint8_t clock_ok, uint64_t now_us);

/* Convertit en plan_t (points de vol, point de largage, point d'impact) puis valide. Ordre : les n-1 premiers points,
   le point de largage, le dernier point (sortie), puis le feu. Hauteurs en décimètres au-dessus du décollage.
   0, ou le code négatif de plan_validate. */
int drop_plan_to_plan(const drop_plan_t *p, plan_t *out);

#ifdef __cplusplus
}
#endif

#endif
