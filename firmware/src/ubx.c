#include "ubx.h"
#include <math.h>
#include <string.h>

void ubx_init(ubx_parser_t *p) { p->n = 0; p->want = 0; }
static int32_t i32(const uint8_t *b) { return (int32_t)((uint32_t)b[0] | (uint32_t)b[1] << 8 | (uint32_t)b[2] << 16 | (uint32_t)b[3] << 24); }

/* Echec en cours de trame : on rejoue les octets deja recus (sauf le premier) pour retrouver un debut de trame valide. */
static int resync(ubx_parser_t *p, ubx_pvt_t *o) {
    uint8_t tmp[100]; int m = p->n - 1, r = 0;
    memcpy(tmp, p->buf + 1, (size_t)m);
    p->n = 0;
    for (int i = 0; i < m; i++) if (ubx_feed(p, tmp[i], o)) r = 1;
    return r;
}

int ubx_feed(ubx_parser_t *p, uint8_t c, ubx_pvt_t *o) {
    if (p->n == 0) { if (c == 0xB5) p->buf[p->n++] = c; return 0; }
    if (p->n == 1) { if (c == 0x62) p->buf[p->n++] = c; else p->n = (c == 0xB5) ? 1 : 0; return 0; }
    p->buf[p->n++] = c;
    if (p->n == 4 && !(p->buf[2] == 0x01 && p->buf[3] == 0x07)) return resync(p, o);          /* autre message */
    if (p->n == 6) { unsigned len = p->buf[4] | (unsigned)p->buf[5] << 8; if (len != 92) return resync(p, o); }
    if (p->n < 100) return 0;
    uint8_t a = 0, b = 0;
    for (int i = 2; i < 98; i++) { a = (uint8_t)(a + p->buf[i]); b = (uint8_t)(b + a); }
    if (a != p->buf[98] || b != p->buf[99]) return resync(p, o);
    p->n = 0;
    const uint8_t *q = p->buf + 6;
    o->itow_ms = (uint32_t)i32(q);
    o->fix = q[20]; o->sats = q[23];
    o->valid = o->fix >= 3 && (q[21] & 1);
    o->lon = i32(q + 24) * 1e-7; o->lat = i32(q + 28) * 1e-7;
    o->alt_ellipsoid_m = i32(q + 32) / 1000.0; o->alt_msl_m = i32(q + 36) / 1000.0;
    o->speed_ms = i32(q + 60) / 1000.0; o->vz_ms = -i32(q + 56) / 1000.0;
    double h = i32(q + 64) * 1e-5; h = fmod(h, 360.0); if (h < 0) h += 360.0; o->course = h;
    return 1;
}
