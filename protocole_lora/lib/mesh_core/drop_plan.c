#include "drop_plan.h"
#include <math.h>
#include <string.h>

static uint16_t crc16_ccitt_false(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)d[i] << 8);
        for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}

static uint16_t u16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t u32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }
static int32_t  i32(const uint8_t *p) { return (int32_t)u32(p); }

int drop_plan_decode(const uint8_t *raw, size_t len, drop_plan_t *o)
{
    if (len != DP_SIZE) return -1;
    if (crc16_ccitt_false(raw, DP_SIZE - 2) != u16(&raw[DP_SIZE - 2])) return -2;
    memset(o, 0, sizeof(*o));
    o->plan_id = u32(raw);
    o->target_id = u32(raw + 4);
    o->t_calcul_us = (uint64_t)u32(raw + 8) | ((uint64_t)u32(raw + 12) << 32);
    o->validite_s = u16(raw + 16);
    o->etat = raw[18];
    o->n_points = raw[19];
    if (o->n_points < 2 || o->n_points > DP_MAX_POINTS) return -3;
    if (o->etat < DP_ETAT_PROPOSE || o->etat > DP_ETAT_ORDRE_AUTO) return -4;
    o->cap_cdeg = u16(raw + 20);
    o->agl_cm = u16(raw + 22);
    o->vitesse_cms = u16(raw + 24);
    o->sigma_cm = u16(raw + 26);
    o->vent_cms = u16(raw + 28);
    o->vent_dir_cdeg = u16(raw + 30);
    o->feu_lat = i32(raw + 32); o->feu_lon = i32(raw + 36);
    o->largage_lat = i32(raw + 40); o->largage_lon = i32(raw + 44);
    for (unsigned i = 0; i < 2 * DP_MAX_POINTS; i++) o->pts[i] = i32(raw + 48 + 4 * i);
    return 0;
}

static int in_zone(const dp_limits_t *l, int32_t lat, int32_t lon)
{
    const double k = 0.0111319490793;                 /* mètres par unité de 1e-7 degré, équateur */
    double dlat = ((double)lat - (double)l->zone_lat_e7) * k;
    double c = cos((double)l->zone_lat_e7 * 1e-7 * 3.14159265358979323846 / 180.0);
    double dlon = ((double)lon - (double)l->zone_lon_e7) * k * c;
    double r = (double)l->zone_radius_m;
    return dlat * dlat + dlon * dlon <= r * r;
}

int drop_plan_accept(const drop_plan_t *p, const dp_limits_t *lim, uint8_t clock_ok, uint64_t now_us)
{
    if (p->etat == DP_ETAT_PROPOSE) return DP_REFUSE_PROPOSAL;
    if (lim->have_last && p->plan_id <= lim->last_plan_id) return DP_REFUSE_REPLAY;
    if (!clock_ok) return DP_REFUSE_NO_CLOCK;
    if (p->t_calcul_us > now_us + 2000000ull) return DP_REFUSE_FUTURE;
    if (now_us > p->t_calcul_us && now_us - p->t_calcul_us > (uint64_t)p->validite_s * 1000000ull) return DP_REFUSE_EXPIRED;
    if (!lim->zone_set) return DP_REFUSE_NO_ZONE;
    if (p->agl_cm == 0 || p->agl_cm > lim->agl_max_cm) return DP_REFUSE_HEIGHT;
    for (unsigned i = 0; i < p->n_points; i++)
        if (!in_zone(lim, p->pts[2 * i], p->pts[2 * i + 1])) return DP_REFUSE_ZONE;
    if (!in_zone(lim, p->largage_lat, p->largage_lon) || !in_zone(lim, p->feu_lat, p->feu_lon)) return DP_REFUSE_ZONE;
    return 0;
}

int drop_plan_to_plan(const drop_plan_t *p, plan_t *out)
{
    memset(out, 0, sizeof(*out));
    uint16_t id = (uint16_t)(p->plan_id & 0xFFFF);
    out->plan_id = (id == 0 || id == 0xFFFF) ? 1 : id;     /* 0 et 0xFFFF sont réservés dans plan_t */
    int16_t alt = (int16_t)(p->agl_cm / 10u);
    uint8_t n = 0;
    for (unsigned i = 0; i + 1 < p->n_points; i++) out->items[n++] = (plan_item_t){ PLAN_WAYPOINT, p->pts[2 * i], p->pts[2 * i + 1], alt };
    out->items[n++] = (plan_item_t){ PLAN_RELEASE, p->largage_lat, p->largage_lon, alt };
    unsigned last = p->n_points - 1u;
    out->items[n++] = (plan_item_t){ PLAN_WAYPOINT, p->pts[2 * last], p->pts[2 * last + 1], alt };
    out->items[n++] = (plan_item_t){ PLAN_IMPACT, p->feu_lat, p->feu_lon, 0 };
    out->n = n;
    return plan_validate(out);
}
