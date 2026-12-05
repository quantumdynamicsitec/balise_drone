/*
 * Pont MAVLink TUNNEL <-> réseau maillé.
 *
 * Le dépôt Cohendrone (ADR-0006, ADR-0017, ADR-0089) fait parler les deux calculateurs compagnons en messages
 * MAVLink TUNNEL (id 385) sur une liaison interdrone dédiée : `uav_comms.mavlink_link.MavlinkTunnelPort` écrit et lit
 * ces trames sur un port série, et le code applicatif (`uav_mission`) gère lui-même les réémissions (2 s, puis rappel
 * toutes les 10 s), les doublons et la péremption. Ce pont est donc un tuyau : il ne réémet rien, il ne retient rien.
 *
 *   Jetson ──UART MAVLink──> ESP32 ══ radio maillée ══> ESP32 ──UART MAVLink──> Jetson
 *
 * Ce qu'il ajoute, parce que l'ESP32 connaît l'émetteur réel de chaque trame (l'octet SRC de la trame radio) :
 *  - une liste blanche des types de payload_type du contrat (interfaces/mavlink/tunnel_payloads.md), avec leur taille
 *    exacte ; 32772 et 32773 (retirés par ADR-0088) sont refusés ;
 *  - "le TANKER n'accepte DROP_PLAN que du SCOUT" et "jamais un plan seulement proposé" : vérifiés ici aussi ;
 *  - mode automatique : la station sol n'émet rien et ne reçoit rien d'actionnable (elle observe) ;
 *  - un HEARTBEAT MAVLink du pair vers le compagnon tant que le pair est joignable : c'est ce que
 *    `MavlinkTunnelPort` attend pour considérer le lien actif, et sa disparition signale une coupure.
 *
 * Identifiants MAVLink (contrat, start_sitl.py) : SCOUT = détecteur = sysid 1, TANKER = largueur = sysid 2,
 * station sol = 255.
 */
#ifndef TUNNEL_BRIDGE_H
#define TUNNEL_BRIDGE_H

#include <stddef.h>
#include <stdint.h>
#include "mesh_node.h"
#include "mav_codec.h"

#ifdef __cplusplus
extern "C" {
#endif

#define TUN_FIRE_TARGET    32768u
#define TUN_TARGET_ACK     32769u
#define TUN_DROP_INTENT    32770u
#define TUN_DROP_REPORT    32771u
#define TUN_ENGAGE_ORDER_RETIRE  32772u   /* gelés par ADR-0088/0089 : jamais acceptés */
#define TUN_ENGAGE_CANCEL_RETIRE 32773u
#define TUN_PLAN_REPORT    32774u
#define TUN_DROP_PLAN      32775u
#define TUN_PLAN_DECISION  32776u

#define TUN_ETAT_PROPOSE      1   /* DROP_PLAN, octet 18 */
#define TUN_DECISION_VALIDER  1   /* PLAN_DECISION, octet 16 */
#define TUN_DECISION_ANNULER  2

#define TUN_SYSID_SCOUT   1
#define TUN_SYSID_TANKER  2
#define TUN_SYSID_GCS     255
#define TUN_COMPID        191     /* MAV_COMP_ID_ONBOARD_COMPUTER */

/* Raisons de refus (valeurs négatives) */
#define TUN_ERR_TYPE     (-1)   /* payload_type hors contrat, ou retiré */
#define TUN_ERR_SIZE     (-2)   /* longueur différente de celle du contrat */
#define TUN_ERR_ROLE     (-3)   /* ce nœud n'a pas le droit d'émettre ce type */
#define TUN_ERR_MODE     (-4)   /* interdit dans ce mode (station sol en mode automatique) */
#define TUN_ERR_SOURCE   (-5)   /* émetteur radio non autorisé pour ce type */
#define TUN_ERR_PROPOSAL (-6)   /* un plan seulement proposé n'est jamais un ordre */
#define TUN_ERR_DECISION (-7)   /* décision non permise sur ce chemin */

/* Longueur exacte du payload du contrat pour ce type, 0 si le type est inconnu ou retiré. */
size_t tunnel_payload_size(uint16_t payload_type);

/* Émission : le nœud `role` (LP_NODE_*), dans le mode `mode`, peut-il envoyer ce payload ? Renvoie 0 et le destinataire
   radio dans *dst, ou une raison de refus. */
int tunnel_policy_tx(uint8_t role, uint8_t mode, uint16_t pt, const uint8_t *data, size_t len, uint8_t *dst);

/* Réception : le nœud `role` peut-il remettre ce payload, reçu du nœud radio `src`, à son compagnon ? 0 ou refus. */
int tunnel_policy_rx(uint8_t role, uint8_t mode, uint8_t src, uint16_t pt, const uint8_t *data, size_t len);

typedef struct {
    uint32_t tx_ok, tx_refused, tx_radio_busy;     /* UART -> radio */
    uint32_t rx_delivered, rx_refused;             /* radio -> UART */
    uint32_t uart_other;                           /* messages MAVLink valides non TUNNEL, ignorés */
    int      last_refusal;                         /* dernière raison de refus (0 = aucune) */
} tunnel_stats_t;

typedef struct {
    mesh_node_t *mesh;
    void       (*uart_write)(void *ctx, const uint8_t *buf, size_t len);
    void        *uctx;
    uint8_t      forward_to_ground_uart;   /* station sol : recopie en TUNNEL les échanges observés (format "copie sol") */
    mav_parser_t parser;
    uint8_t      mav_seq;
    uint32_t     last_hb_ms;
    uint8_t      hb_started;
    tunnel_stats_t st;
    /* Crochets du largueur sans calculateur compagnon (lot L5, fc_direct) ; NULL = comportement du profil TUNNEL ordinaire. */
    void       (*on_deliver)(void *hctx, uint8_t src, uint16_t pt, const uint8_t *data, uint8_t dlen);   /* à la place de l'écriture TUNNEL */
    void       (*on_fc_msg)(void *hctx, const mav_msg_t *m);       /* tout message MAVLink non TUNNEL venu du contrôleur de vol */
    void        *hctx;
    uint8_t      no_peer_heartbeat;   /* ne pas émettre le HEARTBEAT du pair : l'autopilote n'a pas à voir un second véhicule */
} tunnel_bridge_t;

void tunnel_bridge_init(tunnel_bridge_t *b, mesh_node_t *mesh,
                        void (*uart_write)(void *, const uint8_t *, size_t), void *uctx);
/* Un octet venu de l'UART du compagnon. */
void tunnel_bridge_uart_byte(tunnel_bridge_t *b, uint8_t c);
/* À brancher sur mesh_io_t.datagram (le contexte du mesh doit permettre de retrouver le pont). */
void tunnel_bridge_on_datagram(tunnel_bridge_t *b, uint8_t src, uint8_t dst, uint16_t pt, const uint8_t *data, uint8_t dlen);
/* À appeler souvent : émet le HEARTBEAT du pair vers le compagnon, à 1 Hz, tant que le pair est joignable. */
void tunnel_bridge_tick(tunnel_bridge_t *b, uint32_t now_ms);

#ifdef __cplusplus
}
#endif

#endif
