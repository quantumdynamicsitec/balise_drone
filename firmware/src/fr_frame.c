#include "fr_frame.h"
#include <math.h>
#include <string.h>

static const uint8_t OUI[3] = {0x6A, 0x5C, 0x35};

int fr_id_valid(const char *id) {
    size_t n = 0;
    for (; id[n]; n++) {
        char c = id[n];
        if (!((c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'))) return -1;
    }
    return n == FR_ID_LEN ? 0 : -1;
}

static char up(char c) { return (c >= 'a' && c <= 'z') ? (char)(c - 32) : c; }
static int alnum_up(char c) { return (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9'); }

int fr_build_id(char out[FR_ID_LEN + 1], const char *manuf, const char *model, const char *serial) {
    size_t ls = strlen(serial);
    if (strlen(manuf) != 3 || strlen(model) != 3 || ls < 1 || ls > 24) return -1;
    size_t p = 0;
    for (int i = 0; i < 3; i++) { char c = up(manuf[i]); if (!alnum_up(c)) return -1; out[p++] = c; }
    for (int i = 0; i < 3; i++) { char c = up(model[i]); if (!alnum_up(c)) return -1; out[p++] = c; }
    for (size_t i = 0; i < 24 - ls; i++) out[p++] = '0';
    for (size_t i = 0; i < ls; i++) { char c = up(serial[i]); if (!alnum_up(c)) return -1; out[p++] = c; }
    out[p] = 0;
    return 0;
}

int fr_encode_coord(double deg, double limit, uint8_t out[4]) {
    if (!(deg >= -limit && deg <= limit)) return -1;
    int32_t v = (int32_t)llround(deg * 1e5);
    uint32_t u = (uint32_t)v;
    out[0] = u >> 24; out[1] = u >> 16; out[2] = u >> 8; out[3] = u;
    return 0;
}

static uint8_t *tlv(uint8_t *p, uint8_t t, const void *v, uint8_t n) {
    *p++ = t; *p++ = n; memcpy(p, v, n); return p + n;
}

int fr_build_beacon(uint8_t *buf, size_t cap, const uint8_t mac[6], uint16_t seq,
                    uint64_t ts, const fr_state_t *s) {
    if (fr_id_valid(s->id) != 0) return -1;
    if (s->alt_m < -32768 || s->alt_m > 32767 || s->height_m < -32768 || s->height_m > 32767) return -1;
    if (s->speed_ms < 0 || s->speed_ms > 255) return -1;
    uint8_t lat[4], lon[4], tla[4], tlo[4];
    if (fr_encode_coord(s->lat, 90, lat) || fr_encode_coord(s->lon, 180, lon) ||
        fr_encode_coord(s->to_lat, 90, tla) || fr_encode_coord(s->to_lon, 180, tlo)) return -1;
    uint8_t ie[4 + 3 + 32 + 6 + 6 + 4 + 4 + 6 + 6 + 3 + 4 + 8];
    uint8_t *q = ie;
    memcpy(q, OUI, 3); q += 3; *q++ = 0x01;
    uint8_t one = 1; q = tlv(q, 1, &one, 1);
    q = tlv(q, 2, s->id, FR_ID_LEN);
    q = tlv(q, 4, lat, 4); q = tlv(q, 5, lon, 4);
    uint8_t a[2] = {(uint8_t)((uint16_t)s->alt_m >> 8), (uint8_t)s->alt_m};
    uint8_t h[2] = {(uint8_t)((uint16_t)s->height_m >> 8), (uint8_t)s->height_m};
    q = tlv(q, 6, a, 2); q = tlv(q, 7, h, 2);
    q = tlv(q, 8, tla, 4); q = tlv(q, 9, tlo, 4);
    uint8_t sp = (uint8_t)s->speed_ms; q = tlv(q, 10, &sp, 1);
    int c = s->course_deg % 360; if (c < 0) c += 360;
    uint8_t co[2] = {(uint8_t)(c >> 8), (uint8_t)c}; q = tlv(q, 11, co, 2);
    size_t ielen = (size_t)(q - ie);
    if (ielen > 251) return -1;

    size_t need = 24 + 12 + 2 + 6 + 3 + 2 + ielen;
    if (cap < need) return -2;
    uint8_t *p = buf;
    *p++ = 0x80; *p++ = 0x00; *p++ = 0; *p++ = 0;
    memset(p, 0xFF, 6); p += 6;
    memcpy(p, mac, 6); p += 6; memcpy(p, mac, 6); p += 6;
    uint16_t sc = (uint16_t)((seq & 0xFFF) << 4);
    *p++ = (uint8_t)sc; *p++ = (uint8_t)(sc >> 8);
    for (int i = 0; i < 8; i++) *p++ = (uint8_t)(ts >> (8 * i));
    *p++ = 100; *p++ = 0; *p++ = 0x01; *p++ = 0x04;
    *p++ = 0; *p++ = 0;                                   /* SSID vide */
    *p++ = 1; *p++ = 4; *p++ = 0x82; *p++ = 0x84; *p++ = 0x8B; *p++ = 0x96;
    *p++ = 3; *p++ = 1; *p++ = 6;
    *p++ = 0xDD; *p++ = (uint8_t)ielen;
    memcpy(p, ie, ielen); p += ielen;
    return (int)(p - buf);
}
