/* Encodeur du signalement electronique francais (trame beacon + element 6A:5C:35).
 * Portable : aucune dependance ESP-IDF, teste sur PC contre app/balise_core/frames.py. */
#ifndef FR_FRAME_H
#define FR_FRAME_H
#include <stddef.h>
#include <stdint.h>

#define FR_ID_LEN 30
#define FR_MAX_FRAME 256

typedef struct {
    char id[FR_ID_LEN + 1];
    double lat, lon, to_lat, to_lon;
    int alt_m, height_m;
    int speed_ms;
    int course_deg;
} fr_state_t;

/* 0 si l'identifiant est valide (30 caracteres A-Z 0-9). */
int fr_id_valid(const char *id);
/* Construit l'identifiant ; retourne 0 ou -1. */
int fr_build_id(char out[FR_ID_LEN + 1], const char *manuf, const char *model, const char *serial);
/* Coordonnee x1e5 en entier signe grand-boutiste ; retourne 0 ou -1 si hors bornes. */
int fr_encode_coord(double deg, double limit, uint8_t out[4]);
/* Ecrit le beacon complet ; retourne la longueur ou -1 (parametre invalide) / -2 (tampon trop petit). */
int fr_build_beacon(uint8_t *buf, size_t cap, const uint8_t mac[6], uint16_t seq,
                    uint64_t timestamp_us, const fr_state_t *s);
#endif
