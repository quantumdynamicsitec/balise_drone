/* Analyseur UBX-NAV-PVT en flux octet par octet. Miroir de app/balise_core/gnss.py (parse_ubx_pvt). */
#ifndef UBX_H
#define UBX_H
#include <stdint.h>
typedef struct {
    uint32_t itow_ms; int fix, valid, sats;
    double lat, lon, alt_ellipsoid_m, alt_msl_m, speed_ms, vz_ms, course;
} ubx_pvt_t;
typedef struct { uint8_t buf[100]; int n, want; } ubx_parser_t;
void ubx_init(ubx_parser_t *p);
/* Retourne 1 quand un NAV-PVT valide vient d'etre decode dans *out. */
int ubx_feed(ubx_parser_t *p, uint8_t byte, ubx_pvt_t *out);
#endif
