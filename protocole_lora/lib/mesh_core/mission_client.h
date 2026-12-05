/*
 * Envoi d'une mission à l'ArduPlane du drone 2 par le protocole de mission MAVLink (côté "station" : COUNT, puis
 * réponse aux REQUEST_INT, puis ACK), pour un largueur sans calculateur compagnon (A-12).
 *
 * Contenu de la mission : l'élément 0 est le point de départ (ArduPilot le remplace par sa position de départ), puis
 * un NAV_WAYPOINT par point de vol ; au point de largage : NAV_WAYPOINT puis DO_SET_SERVO ouvert ; après le dernier
 * point : DO_SET_SERVO fermé, puis retour au point de départ (RTL). Le point d'impact n'est pas volé.
 *
 * Passage en AUTO : désactivé par défaut (`start_auto` = 0), le pilote bascule alors la mission avec son interrupteur.
 * À activer seulement après décision d'équipe et essai en simulateur ArduPlane (rien de ce module n'a volé).
 */
#ifndef MISSION_CLIENT_H
#define MISSION_CLIENT_H

#include <stddef.h>
#include <stdint.h>
#include "plan.h"
#include "mav_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MC_MAX_ITEMS 20
#define MC_TIMEOUT_MS 1500u
#define MC_MAX_RETRIES 3

#define MAVCMD_NAV_WAYPOINT 16
#define MAVCMD_NAV_RETURN_TO_LAUNCH 20
#define MAVCMD_DO_SET_SERVO 183
#define MAVCMD_DO_SET_MODE 176
#define MAVFRAME_GLOBAL 0
#define MAVFRAME_MISSION 2
#define MAVFRAME_GLOBAL_RELATIVE_ALT_INT 6
#define PLANE_MODE_AUTO 10

typedef struct {
    uint16_t command;
    uint8_t  frame;
    float    p1, p2, p3, p4;
    int32_t  x, y;
    float    z;
} mc_item_t;

typedef enum { MC_IDLE = 0, MC_UPLOADING, MC_DONE, MC_FAILED } mc_state_t;

typedef struct {
    uint8_t  fc_sysid, fc_compid;       /* l'autopilote : sysid du drone 2 (2), composant 1 */
    uint8_t  my_sysid, my_compid;       /* le compagnon prend le sysid du véhicule, composant 191 */
    uint8_t  servo_channel;             /* sortie servo (1 à 16) de la trappe de largage */
    uint16_t pwm_open, pwm_closed;
    uint8_t  start_auto;
    void   (*write)(void *ctx, const uint8_t *buf, size_t len);
    void    *ctx;

    mc_item_t items[MC_MAX_ITEMS];
    uint8_t   n;
    mc_state_t state;
    uint32_t  t_last_ms;
    uint8_t   retries, seq;
    uint16_t  last_plan_id;
} mission_client_t;

void mc_init(mission_client_t *c, uint8_t fc_sysid, uint8_t servo_channel, uint16_t pwm_open, uint16_t pwm_closed, uint8_t start_auto,
             void (*write)(void *, const uint8_t *, size_t), void *ctx);
/* Construit la liste d'éléments depuis le plan et envoie MISSION_COUNT. 0, ou -1 occupé, -2 plan invalide. */
int mc_start(mission_client_t *c, const plan_t *p, uint32_t now_ms);
/* Un message de l'autopilote (les autres sysid sont ignorés). */
void mc_on_msg(mission_client_t *c, const mav_msg_t *m, uint32_t now_ms);
/* À appeler souvent : renvoie le COUNT sans réponse, puis abandonne. */
void mc_tick(mission_client_t *c, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
