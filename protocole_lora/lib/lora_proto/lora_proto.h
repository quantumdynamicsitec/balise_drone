/*
 * lora_proto : format de trame du lien radio entre les deux drones.
 * C99 pur, sans dépendance Arduino : la même source est compilée sur l'ESP32
 * et testée avec gcc sur PC (voir test/test_proto.c).
 *
 * Trame (octets) :
 *   0      SYNC     0xA5
 *   1      VER<<4 | TYPE
 *   2      SEQ      compteur 0..255 (par émetteur)
 *   3      SRC<<4 | DST
 *   4      LEN      longueur de la charge utile (0..LP_MAX_PAYLOAD)
 *   5..    PAYLOAD
 *   fin    CRC16 (little-endian), CRC-16/CCITT-FALSE sur tous les octets précédents
 */
#ifndef LORA_PROTO_H
#define LORA_PROTO_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define LP_SYNC          0xA5u
#define LP_VERSION       1u
#define LP_MAX_DATAGRAM  128u                      /* charge utile d'un MAVLink TUNNEL */
#define LP_MAX_PAYLOAD   (2u + LP_MAX_DATAGRAM)    /* type de charge (2 o) + datagramme */
#define LP_HEADER_LEN    5u
#define LP_CRC_LEN       2u
#define LP_MAX_FRAME     (LP_HEADER_LEN + LP_MAX_PAYLOAD + LP_CRC_LEN)

/* Identifiants de nœuds (4 bits) */
#define LP_NODE_DETECTOR 1u   /* drone 1 */
#define LP_NODE_DROPPER  2u   /* drone 2 */
#define LP_NODE_GROUND   3u   /* station sol */
#define LP_NODE_BCAST    15u

/* Types de messages (4 bits) */
typedef enum {
    LP_T_HEARTBEAT = 0,
    LP_T_ALERT     = 1,
    LP_T_ACK       = 2,
    LP_T_AUTH      = 3,   /* autorisation ou refus de largage, signé HMAC (station sol vers largueur) */
    LP_T_ABORT     = 4,
    LP_T_PLAN_FRAG = 5,   /* fragment d'un plan de largage (voir plan.h) */
    LP_T_PLAN_ACK  = 6,   /* accusé cumulatif des fragments reçus + nonce du largueur */
    LP_T_TUNNEL    = 7    /* datagramme opaque : charge utile d'un MAVLink TUNNEL (voir tunnel_bridge.h) */
} lp_type_t;

typedef enum {
    LP_OK = 0,
    LP_ERR_SHORT,     /* moins d'octets que le minimum ou que LEN annoncé */
    LP_ERR_SYNC,
    LP_ERR_VERSION,
    LP_ERR_LEN,       /* LEN > LP_MAX_PAYLOAD */
    LP_ERR_CRC,
    LP_ERR_BUF        /* buffer de sortie trop petit */
} lp_status_t;

typedef struct {
    uint8_t type;
    uint8_t seq;
    uint8_t src;
    uint8_t dst;
    uint8_t len;
    uint8_t payload[LP_MAX_PAYLOAD];
} lp_frame_t;

/* ---- Charges utiles ---- */

/* HEARTBEAT : 2 octets */
typedef struct {
    uint8_t state;        /* 0 repos, 1 patrouille, 2 alerte envoyée/reçue, 3 largage autorisé */
    uint8_t battery_pct;  /* 0..100, 255 = inconnu */
} lp_heartbeat_t;

/* ALERT : 19 octets */
typedef struct {
    uint16_t alert_id;
    int32_t  lat_e7;        /* degrés x 1e7 */
    int32_t  lon_e7;
    int16_t  alt_dm;        /* altitude du foyer (AMSL), décimètres */
    uint8_t  confidence;    /* 0..100 % */
    uint8_t  klass;         /* 0 flamme, 1 fumée, 2 les deux */
    uint32_t timestamp_s;   /* secondes (UNIX ou temps GPS, à fixer côté Pi) */
    uint8_t  err_radius_m;  /* incertitude de position, mètres (255 = >= 255) */
} lp_alert_t;

/* ACK : 4 octets */
typedef struct {
    uint8_t  acked_seq;
    uint8_t  acked_type;
    uint16_t alert_id;      /* identifiant d'alerte ou de plan ; 0 si non applicable */
} lp_ack_t;

/* AUTH : 15 octets. tag = 8 premiers octets de HMAC-SHA256 (voir mesh_node.c). */
typedef struct {
    uint16_t plan_id;
    uint8_t  authorize;     /* 1 = largage autorisé, 0 = refusé */
    uint32_t nonce;         /* défi fourni par le largueur : une autorisation ne sert qu'une fois */
    uint8_t  tag[8];
} lp_auth_t;

/* PLAN_ACK : 8 octets */
typedef struct {
    uint16_t plan_id;
    uint16_t mask;          /* bit i = fragment i reçu */
    uint32_t nonce;         /* 0 tant que le plan n'est pas complet (renseigné par le largueur seulement) */
} lp_plan_ack_t;

/* ABORT : 2 octets */
typedef struct {
    uint16_t alert_id;      /* 0xFFFF = toutes les alertes */
} lp_abort_t;

/* ---- API ---- */

uint16_t lp_crc16(const uint8_t *data, size_t len);

/* Écrit la trame dans buf. Renvoie la longueur écrite, ou 0 si erreur (buf trop petit, len trop grand). */
size_t lp_encode(const lp_frame_t *f, uint8_t *buf, size_t cap);

lp_status_t lp_decode(const uint8_t *buf, size_t len, lp_frame_t *out);

/* Les fonctions pack_* écrivent dans f->payload et f->len ; unpack_* renvoient 0 si OK, -1 si f->len est incorrect. */
void lp_pack_heartbeat(lp_frame_t *f, const lp_heartbeat_t *p);
int  lp_unpack_heartbeat(const lp_frame_t *f, lp_heartbeat_t *p);
void lp_pack_alert(lp_frame_t *f, const lp_alert_t *p);
int  lp_unpack_alert(const lp_frame_t *f, lp_alert_t *p);
void lp_pack_ack(lp_frame_t *f, const lp_ack_t *p);
int  lp_unpack_ack(const lp_frame_t *f, lp_ack_t *p);
void lp_pack_auth(lp_frame_t *f, const lp_auth_t *p);
int  lp_unpack_auth(const lp_frame_t *f, lp_auth_t *p);
void lp_pack_plan_ack(lp_frame_t *f, const lp_plan_ack_t *p);
int  lp_unpack_plan_ack(const lp_frame_t *f, lp_plan_ack_t *p);
void lp_pack_abort(lp_frame_t *f, const lp_abort_t *p);
int  lp_unpack_abort(const lp_frame_t *f, lp_abort_t *p);

/* TUNNEL : [payload_type u16 LE][données 0..LP_MAX_DATAGRAM]. pack renvoie 0, ou -1 si dlen est trop grand ;
   unpack renvoie la longueur des données, ou -1 si la trame est invalide. */
int  lp_pack_datagram(lp_frame_t *f, uint16_t payload_type, const uint8_t *data, size_t dlen);
int  lp_unpack_datagram(const lp_frame_t *f, uint16_t *payload_type, const uint8_t **data);

/* Initialise l'en-tête d'une trame (type, numéro, source, destination), len = 0. */
void lp_init(lp_frame_t *f, uint8_t type, uint8_t seq, uint8_t src, uint8_t dst);

#ifdef __cplusplus
}
#endif

#endif
