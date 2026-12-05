/*
 * Largueur sans calculateur compagnon (A-12, lot L5) : la carte LoRa parle directement à l'ArduPlane du drone 2.
 * Elle remplit, pour l'essentiel, le rôle du TANKER applicatif du dépôt Cohendrone :
 *   DROP_PLAN reçu du SCOUT -> décodage (CRC), refus motivés, plan converti en mission, envoi à l'autopilote,
 *   puis PLAN_REPORT au SCOUT (accepté, ou refus avec la raison du contrat).
 * Ce que ce module ne fait PAS : affiner la solution de largage en finale avec la vitesse et la hauteur mesurées
 * (ADR-0013). La trappe s'ouvre au franchissement du point de largage calculé par le SCOUT, vent compris ; l'écart
 * avec le dépôt est à faire accepter. Heure commune : le temps UTC de l'autopilote (SYSTEM_TIME.time_unix_usec, GPS) ;
 * tant qu'il n'est pas valide, tout ordre est refusé (raison FUTUR), et le SCOUT doit dater t_calcul_us dans la même
 * horloge, ce que le dépôt ne fixe pas encore (en simulation il utilise time_boot_ms).
 */
#ifndef FC_DIRECT_H
#define FC_DIRECT_H

#include "drop_plan.h"
#include "mission_client.h"
#include "tunnel_bridge.h"

#ifdef __cplusplus
extern "C" {
#endif

/* RaisonPlan du contrat (tunnel_payloads.md) */
#define RP_ACCEPTE 0
#define RP_PERIME 1
#define RP_REJOUE 2
#define RP_FUTUR 3
#define RP_DEJA_ENGAGE 4
#define RP_PLAN_IMPOSSIBLE 8
#define RP_PAS_UN_ORDRE 12

typedef struct {
    tunnel_bridge_t *br;
    mission_client_t mc;
    dp_limits_t lim;
    drop_plan_t pending;        /* l'ordre en cours d'envoi à l'autopilote */
    uint8_t  have_pending;
    uint8_t  clock_ok;
    uint64_t unix_us_at_sync;   /* temps UTC au dernier SYSTEM_TIME valide */
    uint32_t ms_at_sync;
    uint32_t now_ms;
    uint32_t reports_sent, orders_started, orders_refused;
    int      last_refusal;
} fc_direct_t;

/* Branche les crochets du pont. `uart_write` est celui du pont (Serial1 vers l'autopilote). */
void fc_direct_init(fc_direct_t *f, tunnel_bridge_t *br, uint8_t fc_sysid, uint8_t servo_channel,
                    uint16_t pwm_open, uint16_t pwm_closed, uint8_t start_auto);
/* Zone de vol et plafond de hauteur : sans eux, tout ordre est refusé. */
void fc_direct_set_zone(fc_direct_t *f, int32_t lat_e7, int32_t lon_e7, uint32_t radius_m, uint16_t agl_max_cm);
void fc_direct_tick(fc_direct_t *f, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
