/*
 * Véhicule MAVLink virtuel pour Mission Planner (ou tout autre GCS MAVLink).
 *
 * La station sol se présente comme un véhicule qui "porte" le plan de largage proposé par le drone 1 :
 *   - "Read WPs" (lire les points) : le GCS reçoit le plan proposé et l'affiche sur la carte.
 *   - "Write WPs" (écrire les points) : l'opérateur, après correction éventuelle, VALIDE le plan.
 *   - "Clear" (effacer la mission) : l'opérateur REJETTE le plan.
 * Le véhicule refuse toute autre commande (armement, changement de mode, etc.).
 *
 * Correspondance plan <-> mission (seq 0 = point "home", copie du premier point, frame 0) :
 *   WAYPOINT -> NAV_WAYPOINT (16), frame 3 (altitude relative)
 *   RELEASE  -> NAV_WAYPOINT (16) suivi de DO_SET_SERVO (183, servo MAV_DROP_SERVO_CH, PWM MAV_DROP_PWM_OPEN)
 *   IMPACT   -> DO_SET_ROI (201), mode lieu, frame 3 : repère d'affichage, jamais survolé
 */
#ifndef MAV_SERVER_H
#define MAV_SERVER_H

#include <stddef.h>
#include <stdint.h>
#include "mav_codec.h"
#include "plan.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MAV_DROP_SERVO_CH    7
#define MAV_DROP_PWM_OPEN    2000
#define MAV_MAX_ITEMS        20
#define MAV_HB_MS            1000u
#define MAV_REQ_TIMEOUT_MS   1000u
#define MAV_REQ_MAX_RETRIES  5

#define MAV_SEV_CRITICAL 2
#define MAV_SEV_WARNING  4
#define MAV_SEV_INFO     6

typedef struct {
    uint8_t  frame;
    uint16_t cmd;
    float    p1, p2, p3, p4;
    int32_t  x, y;       /* lat, lon en degrés x 1e7 */
    float    z;          /* altitude en mètres */
} mav_item_t;

typedef struct {
    void     (*write)(void *ctx, const uint8_t *buf, size_t len);
    uint32_t (*now_ms)(void *ctx);
    /* L'opérateur a écrit un plan valide. Renvoie 0 si pris en charge, autre valeur si impossible (occupé...). */
    int      (*plan_from_gcs)(void *ctx, const plan_t *p);
    /* L'opérateur a effacé la mission : plan rejeté. */
    void     (*plan_rejected)(void *ctx, uint16_t plan_id);
    void     *ctx;
} mav_server_io_t;

typedef struct {
    uint8_t         sysid, compid;
    mav_server_io_t io;
    mav_parser_t    parser;
    uint8_t         seq;
    uint32_t        last_hb;
    uint8_t         gcs_sys, gcs_comp;
    uint8_t         read_only;   /* mode automatique : affichage seul, écriture et effacement refusés */
    uint8_t         have_plan;
    plan_t          plan;
    mav_item_t      items[MAV_MAX_ITEMS];
    int             n_items;
    uint8_t         up_active;
    uint16_t        up_expected, up_next;
    mav_item_t      up_items[MAV_MAX_ITEMS];
    uint32_t        up_last;
    uint8_t         up_retries;
} mav_server_t;

void mav_server_init(mav_server_t *s, uint8_t sysid, uint8_t compid, const mav_server_io_t *io);
void mav_server_feed(mav_server_t *s, const uint8_t *data, size_t n);
void mav_server_tick(mav_server_t *s);
/* Nouveau plan proposé (NULL pour effacer). Prévient l'opérateur par un message d'état. */
void mav_server_set_plan(mav_server_t *s, const plan_t *p);
/* En lecture seule, "Write WPs" et "Clear" sont refusés (MAV_MISSION_DENIED) : l'opérateur regarde, sans pouvoir agir. */
void mav_server_set_read_only(mav_server_t *s, int read_only);
void mav_server_status(mav_server_t *s, uint8_t severity, const char *text);

/* Exposés pour les tests */
int         mav_plan_to_items(const plan_t *p, mav_item_t *out, int max);
/* NULL si réussi, sinon message d'erreur ; *err_code reçoit le code MAV_MISSION_* à renvoyer */
const char *mav_items_to_plan(const mav_item_t *it, int n, uint16_t plan_id, plan_t *out, uint8_t *err_code);

#ifdef __cplusplus
}
#endif

#endif
