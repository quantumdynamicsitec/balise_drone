#include "odid.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>

#define VERSION 2
#define INV_DIR 361.0
#define INV_SPEED_H 255.0
#define INV_SPEED_V 63.0
#define INV_TS 65535.0
#define MAX_SPEED_H 254.25
#define MAX_ALT 31767.5

static long long rnd(double x) { double r = floor(fabs(x) + 0.5); return (long long)(x < 0 ? -r : r); }
static long long clampll(long long v, long long lo, long long hi) { return v < lo ? lo : (v > hi ? hi : v); }
static void le16(uint8_t *p, unsigned v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void le32(uint8_t *p, uint32_t v) { for (int i = 0; i < 4; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static void le64(uint8_t *p, uint64_t v) { for (int i = 0; i < 8; i++) p[i] = (uint8_t)(v >> (8 * i)); }
static uint8_t hdr(unsigned t) { return (uint8_t)((t << 4) | VERSION); }

static int nib(unsigned lo, unsigned hi, uint8_t *out) { if (lo > 15 || hi > 15) return -1; *out = (uint8_t)(lo | (hi << 4)); return 0; }

static int text_field(uint8_t *dst, size_t size, const char *s) {
    size_t n = strlen(s);
    if (n > size) return -1;
    for (size_t i = 0; i < n; i++) if ((uint8_t)s[i] < 0x20 || (uint8_t)s[i] > 0x7E) return -1;
    memset(dst, 0, size); memcpy(dst, s, n); return 0;
}

static int enc_alt(double m, uint16_t *out) {
    if (!(m >= -1000 && m <= MAX_ALT)) return -1;
    *out = (uint16_t)clampll(rnd((m + 1000) / 0.5), 0, 65535); return 0;
}
static int enc_latlon(double d, double limit, int32_t *out) {
    if (!(d >= -limit && d <= limit)) return -1;
    *out = (int32_t)clampll(rnd(d * 1e7), -1800000000LL, 1800000000LL); return 0;
}
static int enc_ts(double s, uint16_t *out) {
    if (s == INV_TS) { *out = 0xFFFF; return 0; }
    if (!(s >= 0 && s <= 3600)) return -1;
    *out = (uint16_t)clampll(rnd(s * 10), 0, 36000); return 0;
}

int odid_enc_basic(uint8_t o[ODID_MSG_SIZE], const odid_scene_t *s) {
    uint8_t b1; if (nib(s->ua_type, s->id_type, &b1)) return -1;
    memset(o, 0, ODID_MSG_SIZE); o[0] = hdr(0); o[1] = b1;
    return text_field(o + 2, ODID_ID_SIZE, s->uas_id);
}
int odid_enc_operator(uint8_t o[ODID_MSG_SIZE], const odid_scene_t *s) {
    memset(o, 0, ODID_MSG_SIZE); o[0] = hdr(5); o[1] = 0;
    return text_field(o + 2, ODID_ID_SIZE, s->operator_id);
}
int odid_enc_self(uint8_t o[ODID_MSG_SIZE], const odid_scene_t *s) {
    memset(o, 0, ODID_MSG_SIZE); o[0] = hdr(3); o[1] = 0;
    return text_field(o + 2, ODID_STR_SIZE, s->self_text);
}

int odid_enc_location(uint8_t o[ODID_MSG_SIZE], const odid_scene_t *s) {
    if (s->status > 15 || s->height_type > 1) return -1;
    double dir = s->direction;
    if (!((dir >= 0 && dir <= 360) || dir == INV_DIR)) return -1;
    long long d = rnd(dir); if (d == 360) d = 0;
    int ew = d >= 180; if (ew) d -= 180;
    d = clampll(d, 0, 255);
    double v = s->speed_h; int mult; long long sp;
    if (!((v >= 0 && v <= MAX_SPEED_H) || v == INV_SPEED_H)) return -1;
    if (v <= 255 * 0.25) { sp = rnd(v / 0.25); mult = 0; } else { sp = clampll(rnd((v - 255 * 0.25) / 0.75), 0, 255); mult = 1; }
    double vv = s->speed_v;
    if (!((vv >= -62 && vv <= 62) || vv == INV_SPEED_V)) return -1;
    long long svb = clampll(rnd(vv / 0.5), -128, 127);
    int32_t la, lo; uint16_t ab, ag, h, ts;
    if (enc_latlon(s->lat, 90, &la) || enc_latlon(s->lon, 180, &lo) || enc_alt(s->alt_baro, &ab) || enc_alt(s->alt_geo, &ag) ||
        enc_alt(s->height, &h) || enc_ts(s->ts, &ts)) return -1;
    uint8_t a1, a2, a3;
    if (nib(s->h_acc, s->v_acc, &a1) || nib(s->speed_acc, s->baro_acc, &a2) || nib(s->ts_acc, 0, &a3)) return -1;
    memset(o, 0, ODID_MSG_SIZE);
    o[0] = hdr(1); o[1] = (uint8_t)(mult | (ew << 1) | (s->height_type << 2) | (s->status << 4));
    o[2] = (uint8_t)d; o[3] = (uint8_t)sp; o[4] = (uint8_t)(int8_t)svb;
    le32(o + 5, (uint32_t)la); le32(o + 9, (uint32_t)lo); le16(o + 13, ab); le16(o + 15, ag); le16(o + 17, h);
    o[19] = a1; o[20] = a2; le16(o + 21, ts); o[23] = a3; o[24] = 0;
    return 0;
}

int odid_enc_system(uint8_t o[ODID_MSG_SIZE], const odid_scene_t *s) {
    if (s->op_loc_type > 3 || s->classification > 7 || s->area_radius < 0 || s->area_radius > 2550) return -1;
    int32_t la, lo; uint16_t ce, fl, oa; uint8_t cl;
    if (enc_latlon(s->op_lat, 90, &la) || enc_latlon(s->op_lon, 180, &lo) || enc_alt(s->area_ceiling, &ce) || enc_alt(s->area_floor, &fl) ||
        enc_alt(s->op_alt, &oa) || nib(s->class_eu, s->category_eu, &cl)) return -1;
    memset(o, 0, ODID_MSG_SIZE);
    o[0] = hdr(4); o[1] = (uint8_t)(s->op_loc_type | (s->classification << 2));
    le32(o + 2, (uint32_t)la); le32(o + 6, (uint32_t)lo); le16(o + 10, s->area_count); o[12] = (uint8_t)(s->area_radius / 10);
    le16(o + 13, ce); le16(o + 15, fl); o[17] = cl; le16(o + 18, oa); le32(o + 20, s->sys_ts); o[24] = 0;
    return 0;
}

int odid_enc_pack(uint8_t *out, size_t cap, const uint8_t (*msgs)[ODID_MSG_SIZE], int n) {
    if (n < 1 || n > ODID_PACK_MAX || cap < (size_t)(3 + ODID_MSG_SIZE * n)) return -1;
    int count[16] = {0};
    for (int i = 0; i < n; i++) {
        unsigned t = msgs[i][0] >> 4; count[t]++;
        if (t == 0xF) return -1;
    }
    if (count[1] > 1 || count[3] > 1 || count[4] > 1 || count[5] > 1) return -1;
    out[0] = hdr(0xF); out[1] = ODID_MSG_SIZE; out[2] = (uint8_t)n;
    for (int i = 0; i < n; i++) memcpy(out + 3 + ODID_MSG_SIZE * i, msgs[i], ODID_MSG_SIZE);
    return 3 + ODID_MSG_SIZE * n;
}

int odid_wifi_beacon(uint8_t *buf, size_t cap, const odid_scene_t *s, const uint8_t *pack, size_t packlen) {
    size_t ssidlen = strlen(s->ssid);
    if (ssidlen < 1 || ssidlen > 32 || s->counter > 255) return -1;
    size_t body = 3 + 1 + 1 + packlen;
    if (body > 255) return -1;
    size_t total = 36 + 2 + ssidlen + 3 + 2 + body;
    if (cap < total) return -2;
    uint8_t *p = buf;
    le16(p, 0x0080); le16(p + 2, 0); memset(p + 4, 0xFF, 6); memcpy(p + 10, s->mac, 6); memcpy(p + 16, s->mac, 6);
    le16(p + 22, (unsigned)(s->seq & 0xFFF) << 4);
    le64(p + 24, s->ts_us); le16(p + 32, 100); le16(p + 34, 0x0420);
    p += 36;
    *p++ = 0x00; *p++ = (uint8_t)ssidlen; memcpy(p, s->ssid, ssidlen); p += ssidlen;
    *p++ = 0x01; *p++ = 0x01; *p++ = 0x8C;
    *p++ = 0xDD; *p++ = (uint8_t)body; *p++ = 0xFA; *p++ = 0x0B; *p++ = 0xBC; *p++ = 0x0D; *p++ = (uint8_t)s->counter;
    memcpy(p, pack, packlen);
    return (int)total;
}

int odid_bt4(uint8_t out[ODID_BT4_SIZE], unsigned counter, const uint8_t msg[ODID_MSG_SIZE]) {
    if (counter > 255) return -1;
    out[0] = 0x1E; out[1] = 0x16; out[2] = 0xFA; out[3] = 0xFF; out[4] = 0x0D; out[5] = (uint8_t)counter;
    memcpy(out + 6, msg, ODID_MSG_SIZE); return 0;
}

int odid_build_all(const odid_scene_t *s, uint8_t msgs[5][ODID_MSG_SIZE], uint8_t *pack, int *packlen,
                   uint8_t *beacon, int *beaconlen, uint8_t bt4[ODID_BT4_SIZE]) {
    if (odid_enc_basic(msgs[0], s) || odid_enc_location(msgs[1], s) || odid_enc_self(msgs[2], s) || odid_enc_system(msgs[3], s) ||
        odid_enc_operator(msgs[4], s)) return -1;
    *packlen = odid_enc_pack(pack, ODID_PACK_BUF, (const uint8_t (*)[ODID_MSG_SIZE])msgs, 5);
    if (*packlen < 0) return -1;
    *beaconlen = odid_wifi_beacon(beacon, ODID_BEACON_MAX, s, pack, (size_t)*packlen);
    if (*beaconlen < 0) return -1;
    return odid_bt4(bt4, s->counter, msgs[1]);
}

int odid_operator_public_valid(const char *s) {
    if (strlen(s) != 16) return 0;
    for (int i = 0; i < 16; i++) {
        char c = s[i];
        if (i < 3 ? !(c >= 'A' && c <= 'Z') : !((c >= 'a' && c <= 'z') || (c >= '0' && c <= '9'))) return 0;
    }
    return 1;
}

/* ---- scene : valeurs par defaut et affectation par nom ---- */
void odid_scene_init(odid_scene_t *s) {
    memset(s, 0, sizeof *s);
    s->ua_type = 2; s->id_type = 1;
    strcpy(s->uas_id, "FICTIF0001"); strcpy(s->operator_id, "ZZZfictif0000000"); strcpy(s->self_text, "essai"); strcpy(s->ssid, "RID-TEST");
    s->status = 2; s->direction = 90; s->speed_h = 10; s->speed_v = -1; s->lat = 48.15278; s->lon = -2.5; s->alt_baro = 120; s->alt_geo = 125;
    s->height_type = 0; s->height = 80; s->h_acc = 10; s->v_acc = 5; s->baro_acc = 4; s->speed_acc = 3; s->ts = 12.3; s->ts_acc = 2;
    s->op_lat = 48.1; s->op_lon = -2.4; s->op_loc_type = 0; s->classification = 1; s->area_count = 1; s->area_radius = 0;
    s->area_ceiling = -1000; s->area_floor = -1000; s->category_eu = 0; s->class_eu = 0; s->op_alt = -1000; s->sys_ts = 0;
    s->mac[0] = 0x02; s->mac[1] = 0xa1; s->mac[2] = 0xb2; s->mac[3] = 0xc3; s->mac[4] = 0xd4; s->mac[5] = 0xe5;
    s->counter = 0; s->seq = 0; s->ts_us = 0;
}

typedef struct { const char *name; char type; } key_t_;
static const key_t_ KEYS[] = {
    {"ua_type", 'n'}, {"id_type", 'n'}, {"uas_id", 's'}, {"operator_id", 's'}, {"self_text", 's'}, {"ssid", 's'},
    {"status", 'n'}, {"direction", 'n'}, {"speed_h", 'n'}, {"speed_v", 'n'}, {"lat", 'n'}, {"lon", 'n'}, {"alt_baro", 'n'}, {"alt_geo", 'n'},
    {"height_type", 'n'}, {"height", 'n'}, {"h_acc", 'n'}, {"v_acc", 'n'}, {"baro_acc", 'n'}, {"speed_acc", 'n'}, {"ts", 'n'}, {"ts_acc", 'n'},
    {"op_lat", 'n'}, {"op_lon", 'n'}, {"op_loc_type", 'n'}, {"classification", 'n'}, {"area_count", 'n'}, {"area_radius", 'n'},
    {"area_ceiling", 'n'}, {"area_floor", 'n'}, {"category_eu", 'n'}, {"class_eu", 'n'}, {"op_alt", 'n'}, {"sys_ts", 'n'},
    {"mac", 'x'}, {"counter", 'n'}, {"seq", 'n'}, {"ts_us", 'n'}, {0, 0}};
const char *const odid_scene_keys[] = {
    "ua_type", "id_type", "uas_id", "operator_id", "self_text", "ssid", "status", "direction", "speed_h", "speed_v", "lat", "lon", "alt_baro",
    "alt_geo", "height_type", "height", "h_acc", "v_acc", "baro_acc", "speed_acc", "ts", "ts_acc", "op_lat", "op_lon", "op_loc_type",
    "classification", "area_count", "area_radius", "area_ceiling", "area_floor", "category_eu", "class_eu", "op_alt", "sys_ts", "mac",
    "counter", "seq", "ts_us", 0};

char odid_key_type(const char *key) { for (const key_t_ *k = KEYS; k->name; k++) if (!strcmp(k->name, key)) return k->type; return 0; }

/* Un champ entier hors de son type C est refuse (pas de troncature silencieuse qui masquerait une valeur invalide). */
static int set_uint(double v, double max, void *dst, int bytes) {
    if (!(v >= 0 && v <= max) || v != floor(v)) return -2;
    switch (bytes) { case 1: *(uint8_t *)dst = (uint8_t)v; break; case 2: *(uint16_t *)dst = (uint16_t)v; break; case 4: *(uint32_t *)dst = (uint32_t)v; break; default: *(uint64_t *)dst = (uint64_t)v; }
    return 0;
}

int odid_scene_set(odid_scene_t *s, const char *key, const char *val) {
    char t = odid_key_type(key);
    if (!t) return -1;
    if (t == 's') {
        char *dst; size_t cap;
        if (!strcmp(key, "uas_id")) { dst = s->uas_id; cap = sizeof s->uas_id; }
        else if (!strcmp(key, "operator_id")) { dst = s->operator_id; cap = sizeof s->operator_id; }
        else if (!strcmp(key, "self_text")) { dst = s->self_text; cap = sizeof s->self_text; }
        else { dst = s->ssid; cap = sizeof s->ssid; }
        if (strlen(val) >= cap) return -2;               /* trop long : la valeur reste invalide plutot que tronquee */
        strcpy(dst, val); return 0;
    }
    if (t == 'x') {
        if (strlen(val) != 12) return -2;
        for (int i = 0; i < 6; i++) { char h[3] = {val[2 * i], val[2 * i + 1], 0}; char *e; long v = strtol(h, &e, 16); if (*e) return -2; s->mac[i] = (uint8_t)v; }
        return 0;
    }
    char *e; double v = strtod(val, &e);
    if (e == val || *e) return -2;
#define U(name, field, max, bytes) if (!strcmp(key, name)) return set_uint(v, max, &s->field, bytes)
#define D(name, field) if (!strcmp(key, name)) { s->field = v; return 0; }
    U("ua_type", ua_type, 255, 1); U("id_type", id_type, 255, 1); U("status", status, 255, 1); U("height_type", height_type, 255, 1);
    U("h_acc", h_acc, 255, 1); U("v_acc", v_acc, 255, 1); U("baro_acc", baro_acc, 255, 1); U("speed_acc", speed_acc, 255, 1); U("ts_acc", ts_acc, 255, 1);
    U("op_loc_type", op_loc_type, 255, 1); U("classification", classification, 255, 1); U("category_eu", category_eu, 255, 1); U("class_eu", class_eu, 255, 1);
    U("area_count", area_count, 65535, 2); U("counter", counter, 65535, 2); U("seq", seq, 65535, 2); U("sys_ts", sys_ts, 4294967295.0, 4); U("ts_us", ts_us, 9007199254740992.0, 8);
    if (!strcmp(key, "area_radius")) { if (!(v >= 0 && v <= 100000) || v != floor(v)) return -2; s->area_radius = (int)v; return 0; }
    D("direction", direction) D("speed_h", speed_h) D("speed_v", speed_v) D("lat", lat) D("lon", lon) D("alt_baro", alt_baro) D("alt_geo", alt_geo)
    D("height", height) D("ts", ts) D("op_lat", op_lat) D("op_lon", op_lon) D("area_ceiling", area_ceiling) D("area_floor", area_floor) D("op_alt", op_alt)
    return -1;
}
