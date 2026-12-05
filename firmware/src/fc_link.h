/* Lecture du HEARTBEAT MAVLink du controleur de vol (lot 3). Reception seule : ce module n'emet rien et n'agit sur
 * AUCUNE decision d'emission reglementaire ; il informe seulement (etat « arme », age du dernier battement).
 * Aucune dependance materielle. Verifie contre pymavlink (tests/test_fclink.py). */
#ifndef FC_LINK_H
#define FC_LINK_H
#include <stdint.h>

#define FC_MAX_FRAME 280u              /* 9 + 255 + 2 + 13 (signature) */
#define FC_TIMEOUT_MS 3000             /* sans battement depuis ce delai : liaison consideree perdue */

/* Lot 4 : position du controleur de vol, lue dans GLOBAL_POSITION_INT (33) et GPS_RAW_INT (24), toujours en reception seule. */
#define FC_EV_GPOS 1u                  /* un GLOBAL_POSITION_INT valide vient d'etre decode */
#define FC_EV_GPS 2u                   /* un GPS_RAW_INT valide vient d'etre decode */
#define FC_POS_TIMEOUT_MS 2000         /* position ou etat GPS plus vieux que ce delai : inutilisable */

typedef struct {
    int32_t lat_e7, lon_e7, alt_mm, rel_alt_mm;
    int16_t vx_cms, vy_cms, vz_cms;    /* vitesses nord, est, bas, en cm/s */
    uint16_t hdg_cdeg;                 /* 65535 : inconnu */
} fc_gpos_t;

typedef struct {
    uint8_t sysid_expected;            /* 0 : accepter tout identifiant de systeme */
    uint8_t buf[FC_MAX_FRAME];
    uint16_t idx, need;
    uint8_t ver;                       /* 1 ou 2 ; 0 hors trame */
    uint32_t crc_errors, dropped;
    uint8_t events;                    /* FC_EV_*, remis a zero par fc_pos_update */
    fc_gpos_t gpos;                    /* dernier GLOBAL_POSITION_INT valide */
    uint8_t fix_type, sats;            /* dernier GPS_RAW_INT valide */
} fc_parser_t;

typedef struct {
    uint8_t sysid, compid, type, autopilot, base_mode, system_status;
    uint32_t custom_mode;
} fc_heartbeat_t;

typedef struct {
    int armed;
    int64_t last_ms;                   /* -1 : aucun battement recu */
    uint32_t count;
} fc_state_t;

void fc_init(fc_parser_t *p, uint8_t sysid_expected);
/* Retourne 1 si un HEARTBEAT valide et accepte vient d'etre decode (rempli dans *out), -1 s'il est valide mais refuse
 * (autre composant, station sol, autopilote invalide, mauvais systeme), 0 sinon. Les trames dont le CRC est faux sont ignorees. */
int fc_feed(fc_parser_t *p, uint8_t byte, fc_heartbeat_t *out);
int fc_is_armed(const fc_heartbeat_t *h);

void fc_state_init(fc_state_t *s);
void fc_state_update(fc_state_t *s, const fc_heartbeat_t *h, int64_t now_ms);
int fc_link_alive(const fc_state_t *s, int64_t now_ms);
int fc_armed_now(const fc_state_t *s, int64_t now_ms);   /* arme ET liaison vivante */

typedef struct {
    fc_gpos_t gpos; int64_t gpos_ms;
    uint8_t fix_type; int64_t gps_ms;
} fc_pos_state_t;

typedef struct {
    double lat, lon, speed_ms, course_deg, alt_msl_m, rel_alt_m, vz_up_ms;
} fc_fix_t;

void fc_pos_init(fc_pos_state_t *s);
/* A appeler apres chaque octet donne a fc_feed : recupere les evenements du decodeur et date les messages. */
void fc_pos_update(fc_pos_state_t *s, fc_parser_t *p, int64_t now_ms);
/* 1 si une position utilisable existe : GPS_RAW_INT recent avec fix 3D ou mieux, GLOBAL_POSITION_INT recent,
 * coordonnees dans leurs plages et differentes de (0, 0). Sinon 0 et *out n'est pas modifie. */
int fc_pos_get(const fc_pos_state_t *s, int64_t now_ms, fc_fix_t *out);
#endif
