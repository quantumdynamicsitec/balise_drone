/* Analyseur NMEA (GGA, RMC, VTG, GSA). Miroir de app/balise_core/gnss.py. Valeurs absentes = NAN. */
#ifndef NMEA_H
#define NMEA_H
typedef struct {
    char type;                 /* 'G' GGA, 'R' RMC, 'V' VTG, 'S' GSA */
    int quality, sats, fix, valid;
    double lat, lon, speed_ms, course, alt_msl, geoid, hdop, pdop;
} nmea_t;
int nmea_checksum_ok(const char *line);
/* 0 si la phrase est valide et geree, -1 sinon. */
int nmea_parse(const char *line, nmea_t *out);
#endif
