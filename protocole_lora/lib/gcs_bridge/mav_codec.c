#include "mav_codec.h"
#include <string.h>

static const struct { uint32_t id; uint8_t extra; } EXTRA[] = {
    { 0, 50 }, { 2, 137 }, { 20, 214 }, { 21, 159 }, { 22, 220 }, { 39, 254 }, { 40, 230 }, { 43, 132 },
    { 44, 221 }, { 45, 232 }, { 47, 153 }, { 51, 196 }, { 73, 38 }, { 76, 152 }, { 77, 143 }, { 148, 178 }, { 253, 83 }, { 385, 147 }
};

int mav_crc_extra(uint32_t msgid, uint8_t *extra)
{
    for (size_t i = 0; i < sizeof(EXTRA) / sizeof(EXTRA[0]); i++)
        if (EXTRA[i].id == msgid) { if (extra) *extra = EXTRA[i].extra; return 1; }
    return 0;
}

static uint16_t crc_acc(uint16_t crc, uint8_t b)
{
    uint8_t t = (uint8_t)(b ^ (crc & 0xFF));
    t = (uint8_t)(t ^ (t << 4));
    return (uint16_t)((crc >> 8) ^ ((uint16_t)t << 8) ^ ((uint16_t)t << 3) ^ (t >> 4));
}

uint16_t mav_crc(const uint8_t *data, size_t len, uint8_t extra)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < len; i++) crc = crc_acc(crc, data[i]);
    return crc_acc(crc, extra);
}

void mav_putf(uint8_t *p, float v) { uint32_t u; memcpy(&u, &v, 4); mav_put32(p, u); }
float mav_getf(const uint8_t *p) { uint32_t u = mav_get32(p); float v; memcpy(&v, &u, 4); return v; }

void mav_parser_init(mav_parser_t *p) { memset(p, 0, sizeof(*p)); }

int mav_parse_byte(mav_parser_t *p, uint8_t c, mav_msg_t *out)
{
    if (p->n == 0) {
        if (c == 0xFD || c == 0xFE) { p->stx = c; p->buf[p->n++] = c; p->need = 0; }
        return 0;
    }
    p->buf[p->n++] = c;

    if (p->stx == 0xFD) {
        if (p->n == 10) {
            uint8_t len = p->buf[1], inc = p->buf[2];
            if (inc & ~0x01u) { p->n = 0; return 0; }               /* drapeau d'incompatibilité inconnu : on jette */
            p->need = (uint16_t)(10 + len + 2 + ((inc & 1u) ? 13 : 0));
        }
    } else {
        if (p->n == 6) p->need = (uint16_t)(6 + p->buf[1] + 2);
    }
    if (p->n >= MAV_MAX_FRAME) { p->n = 0; return 0; }
    if (!p->need || p->n != p->need) return 0;

    /* trame complète */
    int ok = 0;
    uint8_t len = p->buf[1];
    uint32_t msgid; uint8_t seq, sys, comp; size_t hdr, crcpos;
    if (p->stx == 0xFD) { hdr = 10; seq = p->buf[4]; sys = p->buf[5]; comp = p->buf[6]; msgid = (uint32_t)p->buf[7] | ((uint32_t)p->buf[8] << 8) | ((uint32_t)p->buf[9] << 16); }
    else                { hdr = 6;  seq = p->buf[2]; sys = p->buf[3]; comp = p->buf[4]; msgid = p->buf[5]; }
    crcpos = hdr + len;
    uint8_t extra;
    if (mav_crc_extra(msgid, &extra)) {
        uint16_t calc = mav_crc(&p->buf[1], crcpos - 1, extra);
        uint16_t rx = mav_get16(&p->buf[crcpos]);
        if (calc == rx) {
            out->msgid = msgid; out->len = len; out->seq = seq; out->sysid = sys; out->compid = comp;
            memset(out->payload, 0, sizeof(out->payload));
            memcpy(out->payload, &p->buf[hdr], len);
            ok = 1;
        }
    }
    p->n = 0;
    return ok;
}

size_t mav_encode(uint32_t msgid, const uint8_t *payload, uint8_t len, uint8_t seq, uint8_t sysid, uint8_t compid, uint8_t *out)
{
    uint8_t extra;
    if (!mav_crc_extra(msgid, &extra)) return 0;
    out[0] = 0xFD; out[1] = len; out[2] = 0; out[3] = 0; out[4] = seq; out[5] = sysid; out[6] = compid;
    out[7] = (uint8_t)msgid; out[8] = (uint8_t)(msgid >> 8); out[9] = (uint8_t)(msgid >> 16);
    memcpy(&out[10], payload, len);
    mav_put16(&out[10 + len], mav_crc(&out[1], 9 + len, extra));
    return (size_t)(10 + len + 2);
}
