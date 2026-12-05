#include "fc_link.h"
#include <string.h>
#include <math.h>

#define MAV_STX_V1 0xFE
#define MAV_STX_V2 0xFD
#define MAVLINK_IFLAG_SIGNED 0x01
#define HEARTBEAT_MSGID 0u
#define HEARTBEAT_CRC_EXTRA 50u
#define HEARTBEAT_PAYLOAD 9u
#define GPOS_MSGID 33u
#define GPOS_CRC_EXTRA 104u
#define GPOS_PAYLOAD 28u
#define GPSRAW_MSGID 24u
#define GPSRAW_CRC_EXTRA 24u
#define GPSRAW_PAYLOAD 30u                 /* champs de base ; les extensions de MAVLink 2 sont ignorees */
#define MAV_COMP_ID_AUTOPILOT1 1
#define MAV_TYPE_GCS 6
#define MAV_AUTOPILOT_INVALID 8
#define MAV_MODE_FLAG_SAFETY_ARMED 0x80

static uint16_t crc_acc(uint16_t crc, uint8_t b) {            /* CRC-16/MCRF4XX, celui de MAVLink */
    uint8_t tmp = (uint8_t)(b ^ (crc & 0xFF));
    tmp = (uint8_t)(tmp ^ (tmp << 4));
    return (uint16_t)((crc >> 8) ^ ((uint16_t)tmp << 8) ^ ((uint16_t)tmp << 3) ^ (tmp >> 4));
}

static int32_t rd_i32(const uint8_t *q) { return (int32_t)((uint32_t)q[0] | ((uint32_t)q[1] << 8) | ((uint32_t)q[2] << 16) | ((uint32_t)q[3] << 24)); }
static int16_t rd_i16(const uint8_t *q) { return (int16_t)((uint16_t)q[0] | ((uint16_t)q[1] << 8)); }

/* Verifie le CRC de la trame complete dans p->buf pour un message dont on connait CRC_EXTRA ; 1 si bon. */
static int frame_crc_ok(const fc_parser_t *p, unsigned hdr, unsigned len, uint8_t extra) {
    uint16_t crc = 0xFFFF;
    for (unsigned i = 0; i < hdr + len; i++) crc = crc_acc(crc, p->buf[i]);
    crc = crc_acc(crc, extra);
    return crc == (uint16_t)(p->buf[hdr + len] | ((uint16_t)p->buf[hdr + len + 1] << 8));
}

void fc_init(fc_parser_t *p, uint8_t sysid_expected) {
    memset(p, 0, sizeof *p);
    p->sysid_expected = sysid_expected;
}

static void reset(fc_parser_t *p) { p->idx = 0; p->need = 0; p->ver = 0; }

int fc_is_armed(const fc_heartbeat_t *h) { return (h->base_mode & MAV_MODE_FLAG_SAFETY_ARMED) != 0; }

int fc_feed(fc_parser_t *p, uint8_t b, fc_heartbeat_t *out) {
    if (p->ver == 0) {
        if (b == MAV_STX_V2) p->ver = 2;
        else if (b == MAV_STX_V1) p->ver = 1;
        p->idx = 0; p->need = 0;
        return 0;
    }
    p->buf[p->idx++] = b;
    const unsigned hdr = p->ver == 2 ? 9u : 5u;
    if (p->idx == hdr) {
        unsigned len = p->buf[0];
        if (p->ver == 2) {
            if (p->buf[1] & (uint8_t)~MAVLINK_IFLAG_SIGNED) { p->dropped++; reset(p); return 0; }   /* indicateur incompatible inconnu */
            p->need = (uint16_t)(hdr + len + 2u + ((p->buf[1] & MAVLINK_IFLAG_SIGNED) ? 13u : 0u));
        } else {
            p->need = (uint16_t)(hdr + len + 2u);
        }
        return 0;
    }
    if (p->need == 0 || p->idx < p->need) return 0;

    /* trame complete */
    const unsigned len = p->buf[0];
    uint32_t msgid = p->ver == 2 ? ((uint32_t)p->buf[6] | ((uint32_t)p->buf[7] << 8) | ((uint32_t)p->buf[8] << 16)) : p->buf[4];
    int ret = 0;
    if (msgid == HEARTBEAT_MSGID) {
        uint16_t crc = 0xFFFF;
        for (unsigned i = 0; i < hdr + len; i++) crc = crc_acc(crc, p->buf[i]);
        crc = crc_acc(crc, HEARTBEAT_CRC_EXTRA);
        const uint16_t got = (uint16_t)(p->buf[hdr + len] | ((uint16_t)p->buf[hdr + len + 1] << 8));
        if (crc != got) {
            p->crc_errors++;
        } else {
            uint8_t pl[HEARTBEAT_PAYLOAD] = {0};                       /* MAVLink 2 retire les zeros de queue */
            memcpy(pl, &p->buf[hdr], len < HEARTBEAT_PAYLOAD ? len : HEARTBEAT_PAYLOAD);
            fc_heartbeat_t h;
            h.custom_mode = (uint32_t)pl[0] | ((uint32_t)pl[1] << 8) | ((uint32_t)pl[2] << 16) | ((uint32_t)pl[3] << 24);
            h.type = pl[4]; h.autopilot = pl[5]; h.base_mode = pl[6]; h.system_status = pl[7];
            h.sysid = p->buf[p->ver == 2 ? 4 : 2];
            h.compid = p->buf[p->ver == 2 ? 5 : 3];
            const int ok = h.compid == MAV_COMP_ID_AUTOPILOT1 && h.type != MAV_TYPE_GCS && h.autopilot != MAV_AUTOPILOT_INVALID &&
                           (p->sysid_expected == 0 || h.sysid == p->sysid_expected);
            if (ok) { *out = h; ret = 1; } else ret = -1;
        }
    }
    else if (msgid == GPOS_MSGID || msgid == GPSRAW_MSGID) {
        const uint8_t sys = p->buf[p->ver == 2 ? 4 : 2], comp = p->buf[p->ver == 2 ? 5 : 3];
        const int from_fc = comp == MAV_COMP_ID_AUTOPILOT1 && (p->sysid_expected == 0 || sys == p->sysid_expected);
        if (!frame_crc_ok(p, hdr, len, msgid == GPOS_MSGID ? GPOS_CRC_EXTRA : GPSRAW_CRC_EXTRA)) {
            p->crc_errors++;
        } else if (from_fc && msgid == GPOS_MSGID) {
            uint8_t pl[GPOS_PAYLOAD] = {0};
            memcpy(pl, &p->buf[hdr], len < GPOS_PAYLOAD ? len : GPOS_PAYLOAD);
            p->gpos.lat_e7 = rd_i32(pl + 4); p->gpos.lon_e7 = rd_i32(pl + 8); p->gpos.alt_mm = rd_i32(pl + 12); p->gpos.rel_alt_mm = rd_i32(pl + 16);
            p->gpos.vx_cms = rd_i16(pl + 20); p->gpos.vy_cms = rd_i16(pl + 22); p->gpos.vz_cms = rd_i16(pl + 24);
            p->gpos.hdg_cdeg = (uint16_t)(pl[26] | ((uint16_t)pl[27] << 8));
            p->events |= FC_EV_GPOS;
        } else if (from_fc) {
            uint8_t pl[GPSRAW_PAYLOAD] = {0};
            memcpy(pl, &p->buf[hdr], len < GPSRAW_PAYLOAD ? len : GPSRAW_PAYLOAD);
            p->fix_type = pl[28]; p->sats = pl[29];
            p->events |= FC_EV_GPS;
        }
    }
    reset(p);
    return ret;
}

void fc_state_init(fc_state_t *s) { s->armed = 0; s->last_ms = -1; s->count = 0; }

void fc_state_update(fc_state_t *s, const fc_heartbeat_t *h, int64_t now_ms) {
    s->armed = fc_is_armed(h);
    s->last_ms = now_ms;
    s->count++;
}

int fc_link_alive(const fc_state_t *s, int64_t now_ms) {
    return s->last_ms >= 0 && now_ms - s->last_ms <= FC_TIMEOUT_MS;
}

int fc_armed_now(const fc_state_t *s, int64_t now_ms) { return s->armed && fc_link_alive(s, now_ms); }

void fc_pos_init(fc_pos_state_t *s) { memset(s, 0, sizeof *s); s->gpos_ms = -1; s->gps_ms = -1; }

void fc_pos_update(fc_pos_state_t *s, fc_parser_t *p, int64_t now_ms) {
    if (p->events & FC_EV_GPOS) { s->gpos = p->gpos; s->gpos_ms = now_ms; }
    if (p->events & FC_EV_GPS) { s->fix_type = p->fix_type; s->gps_ms = now_ms; }
    p->events = 0;
}

int fc_pos_get(const fc_pos_state_t *s, int64_t now_ms, fc_fix_t *out) {
    if (s->gpos_ms < 0 || s->gps_ms < 0) return 0;
    if (now_ms - s->gpos_ms > FC_POS_TIMEOUT_MS || now_ms - s->gps_ms > FC_POS_TIMEOUT_MS) return 0;
    if (s->fix_type < 3) return 0;
    const fc_gpos_t *g = &s->gpos;
    if (g->lat_e7 < -900000000 || g->lat_e7 > 900000000 || g->lon_e7 < -1800000000 || g->lon_e7 > 1800000000) return 0;
    if (g->lat_e7 == 0 && g->lon_e7 == 0) return 0;
    const double vn = g->vx_cms / 100.0, ve = g->vy_cms / 100.0;
    out->lat = g->lat_e7 / 1e7; out->lon = g->lon_e7 / 1e7;
    out->speed_ms = sqrt(vn * vn + ve * ve);
    out->course_deg = g->hdg_cdeg == 65535u ? 0.0 : g->hdg_cdeg / 100.0;
    out->alt_msl_m = g->alt_mm / 1000.0; out->rel_alt_m = g->rel_alt_mm / 1000.0;
    out->vz_up_ms = -g->vz_cms / 100.0;
    return 1;
}
