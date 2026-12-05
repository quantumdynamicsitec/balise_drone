/*
 * Noyau du réseau maillé : logique commune aux trois nœuds (détecteur, largueur, station sol),
 * indépendante du matériel. Le firmware ESP32 et le simulateur PC l'utilisent tel quel.
 *
 *   détecteur --PLAN--> sol --(plan validé + AUTH signé)--> largueur
 *
 * - Chaque trame non-heartbeat est relayée une fois par les nœuds qui ne sont pas sa destination.
 * - Un plan est découpé en fragments, acquittés par un masque cumulatif (PLAN_ACK) et réémis.
 * - Le largueur répond à un plan complet par un nonce aléatoire. L'autorisation de la station sol
 *   doit porter ce nonce et un HMAC-SHA256 (clé partagée) calculé sur l'identifiant, la décision,
 *   le nonce et l'empreinte du plan reçu : elle ne vaut que pour ce plan exact, une seule fois.
 */
#ifndef MESH_NODE_H
#define MESH_NODE_H

#include <stddef.h>
#include <stdint.h>
#include "lora_proto.h"
#include "plan.h"
#include "relay_cache.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MESH_HB_MS            1000u
#define MESH_LINK_TIMEOUT_MS  5000u
#define MESH_RETRY_MS         1500u
#define MESH_MAX_TRIES        8u
#define MESH_AUTH_VALID_MS    120000u
#define MESH_RELAY_Q          4

/* Modes de fonctionnement (identiques sur les trois nœuds) :
 *  - MESH_MODE_AUTO      : le détecteur envoie le plan directement au largueur et signe lui-même l'autorisation.
 *                          La station sol n'écoute que (affichage) : elle ne peut ni valider, ni annuler, ni modifier.
 *  - MESH_MODE_VALIDATED : le plan passe par la station sol, dont l'opérateur le valide (et peut le corriger).
 */
#define MESH_MODE_VALIDATED   0
#define MESH_MODE_AUTO        1

/* États annoncés dans le heartbeat */
#define MESH_ST_IDLE      1   /* patrouille / repos */
#define MESH_ST_SENDING   2   /* envoi d'un plan en cours */
#define MESH_ST_REVIEW    3   /* sol : plan reçu, en attente de l'opérateur ; largueur : plan reçu, en attente d'autorisation */
#define MESH_ST_AUTHORIZED 4  /* largueur : largage autorisé */

typedef enum {
    MESH_EV_PLAN_DELIVERED = 1,  /* le destinataire a reçu tous les fragments */
    MESH_EV_PLAN_FAILED,         /* aucune réponse après MESH_MAX_TRIES */
    MESH_EV_AUTH_DELIVERED,      /* sol : le largueur a accepté l'autorisation */
    MESH_EV_AUTH_FAILED,         /* sol : pas d'accusé de l'autorisation */
    MESH_EV_AUTH_REJECTED,       /* largueur : autorisation invalide (arg : 1 pas de plan, 2 nonce, 3 signature) */
    MESH_EV_AUTHORIZED,          /* largueur : largage autorisé */
    MESH_EV_EXPIRED,             /* largueur : pas d'autorisation à temps, plan abandonné */
    MESH_EV_ABORTED,
    MESH_EV_LINK_UP,             /* arg : identifiant du pair */
    MESH_EV_LINK_DOWN
} mesh_event_t;

typedef struct {
    int      (*tx)(void *ctx, const lp_frame_t *f);          /* 1 si émise, 0 si refusée (limite de temps d'émission) */
    uint32_t (*now_ms)(void *ctx);
    uint32_t (*rand32)(void *ctx);
    void     (*event)(void *ctx, mesh_event_t ev, uint8_t arg, uint16_t plan_id);
    void     (*plan_received)(void *ctx, const plan_t *p);   /* sol : plan proposé à relire ; largueur : plan reçu */
    void     (*drop_authorized)(void *ctx, const plan_t *p); /* largueur : à appeler pour exécuter la mission */
    void     *ctx;
    /* Datagramme TUNNEL reçu (src -> dst). Appelé pour un datagramme qui nous est destiné, et, sur la station sol seulement,
       pour ceux qu'elle ne fait que relayer (observation). Facultatif. */
    void     (*datagram)(void *ctx, uint8_t src, uint8_t dst, uint16_t payload_type, const uint8_t *data, uint8_t dlen);
} mesh_io_t;

typedef struct {
    plan_t   plan;
    uint8_t  dst;
    uint8_t  stage;       /* 0 repos, 1 envoi des fragments, 2 envoi de l'autorisation */
    uint8_t  want_auth;
    uint8_t  auth_value;
    uint8_t  tries;
    uint16_t acked;
    uint32_t nonce;
    uint32_t last_ms;
} mesh_tx_t;

typedef struct {
    uint8_t       id;
    uint8_t       key[32];
    size_t        klen;
    mesh_io_t     io;
    uint8_t       seq;
    uint8_t       state;
    uint32_t      last_hb_sent;
    uint32_t      hb_last[4];
    uint8_t       hb_seen[4];
    uint8_t       link_up[4];
    relay_cache_t cache;
    struct { lp_frame_t f; uint32_t due; uint8_t used; } relay[MESH_RELAY_Q];
    mesh_tx_t     tx;
    plan_rx_t     rx;
    uint8_t       rx_reported;
    uint32_t      nonce;            /* largueur : défi en cours (0 = aucun) */
    uint32_t      rx_done_ms;
    uint8_t       authorized;
    uint32_t      consumed_nonce;   /* largueur : nonce de la dernière autorisation acceptée */
    uint16_t      authorized_plan;
    uint8_t       mode;
    plan_rx_t     obs;              /* sol, mode AUTO : plan intercepté entre détecteur et largueur (lecture seule) */
    uint8_t       obs_reported;
    uint8_t       obs_auth_seen;
} mesh_node_t;

void mesh_init(mesh_node_t *n, uint8_t id, const uint8_t *key, size_t klen, const mesh_io_t *io);
void mesh_set_mode(mesh_node_t *n, uint8_t mode);   /* à appeler juste après mesh_init */
void mesh_rx(mesh_node_t *n, const lp_frame_t *f);
void mesh_tick(mesh_node_t *n);

/* Détecteur : envoie un plan. Mode VALIDATED : vers la station sol. Mode AUTO : vers le largueur, avec autorisation signée.
   0 si accepté, négatif sinon (-1 invalide, -2 occupé). */
int mesh_submit_plan(mesh_node_t *n, const plan_t *p);
/* Sol : l'opérateur a relu le plan (éventuellement corrigé). authorize = 1 : envoi au largueur puis autorisation ;
   0 : annulation. 0 si accepté, négatif sinon (-4 : interdit en mode AUTO). */
int mesh_validate_plan(mesh_node_t *n, const plan_t *p, int authorize);
/* Diffuse une annulation (en mode AUTO, seul le détecteur peut le faire : -4 sinon). */
int mesh_abort(mesh_node_t *n, uint16_t plan_id);

/* Largueur, mode AUTO : la mission est terminée, le nœud accepte de nouveau un plan. Tant qu'elle n'est pas appelée,
   un plan différent reçu pendant une mission autorisée est ignoré. */
void    mesh_mission_done(mesh_node_t *n);

/* Datagramme TUNNEL opaque vers un nœud (ou LP_NODE_BCAST), relayé comme les autres trames. Aucun accusé, aucune
   réémission : la fiabilité est celle de l'application (docs/07 du dépôt Cohendrone). 0 si émis, -1 si trop grand,
   -3 si l'émission est refusée (limite de temps d'émission). */
int     mesh_send_datagram(mesh_node_t *n, uint8_t dst, uint16_t payload_type, const uint8_t *data, size_t dlen);

int     mesh_peer_up(const mesh_node_t *n, uint8_t peer);
uint8_t mesh_state(const mesh_node_t *n);

/* Signature d'une autorisation : 8 premiers octets de HMAC-SHA256("AUTH1" | plan_id | authorize | nonce | empreinte). */
void mesh_auth_tag(const uint8_t *key, size_t klen, uint16_t plan_id, uint8_t authorize,
                   uint32_t nonce, const uint8_t plan_hash[8], uint8_t tag[8]);

#ifdef __cplusplus
}
#endif

#endif
