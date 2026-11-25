#include "nmea.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define KNOT 0.514444

int nmea_checksum_ok(const char *line) {
    while (*line == ' ' || *line == '\r' || *line == '\n') line++;
    if (*line != '$') return 0;
    const char *star = strrchr(line, '*');
    if (!star) return 0;
    unsigned x = 0;
    for (const char *p = line + 1; p < star; p++) x ^= (unsigned char)*p;
    char *e; char hex[3] = {star[1], star[1] ? star[2] : 0, 0};
    if (!hex[0] || !hex[1]) return 0;
    long v = strtol(hex, &e, 16);
    return *e == 0 && (unsigned)v == x;
}

static int num(const char *s, double *out) {      /* champ vide -> NAN ; invalide -> -1 */
    if (!*s) { *out = NAN; return 0; }
    char *e; *out = strtod(s, &e);
    return *e == 0 ? 0 : -1;
}
static int inum(const char *s, int dflt, int *out) {
    if (!*s) { *out = dflt; return 0; }
    char *e; long v = strtol(s, &e, 10);
    if (*e) return -1;
    *out = (int)v; return 0;
}
static int deg(const char *v, const char *hemi, double *out) {
    if (!*v) { *out = NAN; return 0; }
    const char *dot = strchr(v, '.');
    if (!dot || dot - v < 3) return -1;               /* au moins un chiffre de degres */
    size_t nd = (size_t)(dot - v) - 2;
    char a[16]; if (nd >= sizeof a) return -1;
    memcpy(a, v, nd); a[nd] = 0;
    double d, m;
    if (num(a, &d) || isnan(d)) return -1;
    if (num(v + nd, &m) || isnan(m)) return -1;
    double r = d + m / 60.0;
    *out = (hemi[0] == 'S' || hemi[0] == 'W') ? -r : r;
    return 0;
}

int nmea_parse(const char *line, nmea_t *o) {
    if (!nmea_checksum_ok(line)) return -1;
    char buf[200];
    while (*line == ' ' || *line == '\r' || *line == '\n') line++;
    const char *star = strrchr(line, '*');
    size_t n = (size_t)(star - (line + 1));
    if (n >= sizeof buf) return -1;
    memcpy(buf, line + 1, n); buf[n] = 0;
    char *f[24]; int nf = 0; char *p = buf;
    for (int i = 0; i < 24; i++) f[i] = (char *)"";   /* champs absents : chaines vides, jamais de pointeur indetermine */
    f[nf++] = p;
    for (; *p && nf < 24; p++) if (*p == ',') { *p = 0; f[nf++] = p + 1; }
    if (strlen(f[0]) < 3) return -1;
    const char *kind = f[0] + strlen(f[0]) - 3;
    memset(o, 0, sizeof *o);
    o->lat = o->lon = o->speed_ms = o->course = o->alt_msl = o->geoid = o->hdop = o->pdop = NAN;
    if (!strcmp(kind, "GGA")) {
        if (nf <= 11) return -1;
        o->type = 'G';
        if (inum(f[6], 0, &o->quality) || deg(f[2], f[3], &o->lat) || deg(f[4], f[5], &o->lon) ||
            inum(f[7], 0, &o->sats) || num(f[8], &o->hdop) || num(f[9], &o->alt_msl) || num(f[11], &o->geoid)) return -1;
        return 0;
    }
    if (!strcmp(kind, "RMC")) {
        if (nf <= 9) return -1;
        o->type = 'R'; o->valid = f[2][0] == 'A' && f[2][1] == 0;
        double sp;
        if (deg(f[3], f[4], &o->lat) || deg(f[5], f[6], &o->lon) || num(f[7], &sp) || num(f[8], &o->course)) return -1;
        o->speed_ms = sp * KNOT;
        return 0;
    }
    if (!strcmp(kind, "VTG")) {
        if (nf <= 7) return -1;
        o->type = 'V'; double kmh;
        if (num(f[1], &o->course) || num(f[7], &kmh)) return -1;
        o->speed_ms = kmh / 3.6;
        return 0;
    }
    if (!strcmp(kind, "GSA")) {
        if (nf <= 16) return -1;
        o->type = 'S';
        if (inum(f[2], 1, &o->fix) || num(f[15], &o->pdop) || num(f[16], &o->hdop)) return -1;
        return 0;
    }
    return -1;
}
