/* Identification directe europeenne (lot 2) : messages Open Drone ID, message pack, Wi-Fi Beacon, annonce Bluetooth 4.
 * Port C de app/balise_core/odid.py. Portable : teste sur PC contre la reference Python (tests/test_odid_c.py).
 * Ce module construit des octets ; il ne transmet rien.
 * Formats d'apres opendroneid-core-c (Apache-2.0), code ecrit ici. Points « A CONFIRMER » : voir docs/DECISIONS.md D-21. */
#ifndef ODID_H
#define ODID_H
#include <stddef.h>
#include <stdint.h>

#define ODID_MSG_SIZE 25
#define ODID_ID_SIZE 20
#define ODID_STR_SIZE 23
#define ODID_PACK_MAX 9
#define ODID_PACK_BUF (3 + ODID_MSG_SIZE * ODID_PACK_MAX)
#define ODID_BEACON_MAX 400
#define ODID_BT4_SIZE 31

typedef struct {
    uint8_t ua_type, id_type;
    char uas_id[ODID_ID_SIZE + 2], operator_id[ODID_ID_SIZE + 2], self_text[ODID_STR_SIZE + 2], ssid[34];
    uint8_t status, height_type, h_acc, v_acc, baro_acc, speed_acc, ts_acc;
    double direction, speed_h, speed_v, lat, lon, alt_baro, alt_geo, height, ts;
    double op_lat, op_lon, area_ceiling, area_floor, op_alt;
    uint8_t op_loc_type, classification, category_eu, class_eu;
    uint16_t area_count; int area_radius; uint32_t sys_ts;
    uint8_t mac[6]; uint16_t counter, seq; uint64_t ts_us;
} odid_scene_t;

/* Valeurs par defaut (identiques a DEFAULTS de tests/test_odid_c.py). */
void odid_scene_init(odid_scene_t *s);
/* Renseigne un champ depuis sa valeur texte ; 0, -1 (cle inconnue) ou -2 (valeur invalide). */
int odid_scene_set(odid_scene_t *s, const char *key, const char *val);
/* Type d'une cle : 'n' nombre, 's' chaine, 'x' hexadecimal (mac), 0 si inconnue. */
char odid_key_type(const char *key);
extern const char *const odid_scene_keys[];

/* Encodeurs : 0 si bon, -1 si une valeur est hors bornes. Chaque message fait ODID_MSG_SIZE octets. */
int odid_enc_basic(uint8_t out[ODID_MSG_SIZE], const odid_scene_t *s);
int odid_enc_location(uint8_t out[ODID_MSG_SIZE], const odid_scene_t *s);
int odid_enc_self(uint8_t out[ODID_MSG_SIZE], const odid_scene_t *s);
int odid_enc_system(uint8_t out[ODID_MSG_SIZE], const odid_scene_t *s);
int odid_enc_operator(uint8_t out[ODID_MSG_SIZE], const odid_scene_t *s);
/* Message pack ; retourne la longueur ou -1. */
int odid_enc_pack(uint8_t *out, size_t cap, const uint8_t (*msgs)[ODID_MSG_SIZE], int n);
/* Trame Wi-Fi Beacon ; retourne la longueur ou -1 / -2 (tampon trop petit). */
int odid_wifi_beacon(uint8_t *buf, size_t cap, const odid_scene_t *s, const uint8_t *pack, size_t packlen);
/* Annonce Bluetooth 4 de 31 octets ; 0 ou -1. */
int odid_bt4(uint8_t out[ODID_BT4_SIZE], unsigned counter, const uint8_t msg[ODID_MSG_SIZE]);
/* Construit tout ; retourne 0 ou -1. pack : basic, location, self, system, operator. */
int odid_build_all(const odid_scene_t *s, uint8_t msgs[5][ODID_MSG_SIZE], uint8_t *pack, int *packlen,
                   uint8_t *beacon, int *beaconlen, uint8_t bt4[ODID_BT4_SIZE]);
/* 1 si les 16 caracteres publics du numero d'exploitant ont le bon format (le caractere de controle n'est pas calcule). */
int odid_operator_public_valid(const char *s);
#endif
