/*
 * Codec MAVLink minimal (trames v2 en émission ; v1 et v2 en réception), sans dépendance.
 * Les constantes CRC_EXTRA ont été recoupées avec pymavlink (voir test/test_mav_pymavlink.py).
 */
#ifndef MAV_CODEC_H
#define MAV_CODEC_H

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MAV_MAX_PAYLOAD 255
#define MAV_MAX_FRAME   (10 + MAV_MAX_PAYLOAD + 2 + 13)

/* Messages gérés */
#define MAVMSG_HEARTBEAT            0
#define MAVMSG_SYSTEM_TIME          2
#define MAVMSG_PARAM_REQUEST_READ   20
#define MAVMSG_PARAM_REQUEST_LIST   21
#define MAVMSG_PARAM_VALUE          22
#define MAVMSG_MISSION_ITEM         39
#define MAVMSG_MISSION_REQUEST      40
#define MAVMSG_MISSION_REQUEST_LIST 43
#define MAVMSG_MISSION_COUNT        44
#define MAVMSG_MISSION_CLEAR_ALL    45
#define MAVMSG_MISSION_ACK          47
#define MAVMSG_MISSION_REQUEST_INT  51
#define MAVMSG_MISSION_ITEM_INT     73
#define MAVMSG_COMMAND_LONG         76
#define MAVMSG_COMMAND_ACK          77
#define MAVMSG_AUTOPILOT_VERSION    148
#define MAVMSG_STATUSTEXT           253
#define MAVMSG_TUNNEL               385   /* payload_type u16, target_system, target_component, payload_length, payload[128] */

typedef struct {
    uint32_t msgid;
    uint8_t  len;                       /* longueur reçue (peut être tronquée en v2) */
    uint8_t  sysid, compid, seq;
    uint8_t  payload[MAV_MAX_PAYLOAD];  /* complété par des zéros au-delà de len */
} mav_msg_t;

typedef struct {
    uint8_t  buf[MAV_MAX_FRAME];
    uint16_t n;
    uint16_t need;
    uint8_t  stx;
} mav_parser_t;

void   mav_parser_init(mav_parser_t *p);
/* Renvoie 1 quand un message complet et valide (CRC) vient d'être reconnu, 0 sinon. */
int    mav_parse_byte(mav_parser_t *p, uint8_t c, mav_msg_t *out);
/* Encode en MAVLink 2 (sans troncature de la charge utile). Renvoie la longueur écrite, 0 si message inconnu. */
size_t mav_encode(uint32_t msgid, const uint8_t *payload, uint8_t len, uint8_t seq, uint8_t sysid, uint8_t compid, uint8_t *out);
/* 1 si le CRC_EXTRA du message est connu */
int    mav_crc_extra(uint32_t msgid, uint8_t *extra);
uint16_t mav_crc(const uint8_t *data, size_t len, uint8_t extra);

static inline void     mav_put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static inline void     mav_put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static inline uint16_t mav_get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static inline uint32_t mav_get32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
void  mav_putf(uint8_t *p, float v);
float mav_getf(const uint8_t *p);

#ifdef __cplusplus
}
#endif

#endif
