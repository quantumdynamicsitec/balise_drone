#include "plan_line.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

/* Lit un champ jusqu'à la prochaine virgule (ou la fin). Renvoie NULL si le champ est vide ou n'est pas un nombre complet. */
static const char *next_num(const char *p, double *v, char sep_after)
{
    char *end;
    if (*p == ',' || *p == '\0') return NULL;
    *v = strtod(p, &end);
    if (end == p || !isfinite(*v)) return NULL;
    if (sep_after) { if (*end != ',') return NULL; return end + 1; }
    if (*end != '\0' && *end != '\r' && *end != '\n') return NULL;
    return end;
}

const char *plan_parse_line(const char *line, plan_t *out)
{
    double v;
    const char *p;
    int n, i;

    if (strncmp(line, "PLAN,", 5) != 0) return "commande inconnue";
    p = next_num(line + 5, &v, 1);
    if (!p || v != floor(v)) return "format";
    if (v < 2 || v > PLAN_MAX_ITEMS) return "nombre de points";
    n = (int)v;

    memset(out, 0, sizeof(*out));
    out->n = (uint8_t)n;
    for (i = 0; i < n; i++) {
        double kind, lat, lon, alt;
        char last = (i == n - 1) ? 0 : 1;
        if (!(p = next_num(p, &kind, 1))) return "format";
        if (!(p = next_num(p, &lat, 1))) return "format";
        if (!(p = next_num(p, &lon, 1))) return "format";
        if (!(p = next_num(p, &alt, last))) return "format";
        if (kind != 0 && kind != 1 && kind != 2) return "genre inconnu";
        if (!(lat >= -90.0 && lat <= 90.0)) return "latitude hors limites";
        if (!(lon >= -180.0 && lon <= 180.0)) return "longitude hors limites";
        if (!(alt >= -500.0 && alt <= 3000.0)) return "altitude hors limites";
        out->items[i].kind = (uint8_t)kind;
        out->items[i].lat_e7 = (int32_t)llround(lat * 1e7);
        out->items[i].lon_e7 = (int32_t)llround(lon * 1e7);
        out->items[i].alt_dm = (int16_t)lround(alt * 10.0);
    }
    /* Même contrôle que celui du réseau : un largage et un impact exactement. */
    out->plan_id = 1;                       /* identifiant provisoire pour passer le contrôle */
    i = plan_validate(out);
    out->plan_id = 0;
    if (i != 0) return "il faut un point de largage et un point d'impact";
    return NULL;
}
