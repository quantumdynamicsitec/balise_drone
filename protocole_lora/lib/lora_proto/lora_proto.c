#include "lora_proto.h"
#include <string.h>

/* CRC-16/CCITT-FALSE : poly 0x1021, init 0xFFFF, sans reflexion, sans xorout */
uint16_t lp_crc16(const uint8_t *data, size_t len)
{
    uint16_t crc = 0xFFFFu;
    for (size_t i = 0; i < len; i++) {
        crc ^= (uint16_t)((uint16_t)data[i] << 8);
        for (int b = 0; b < 8; b++) {
            crc = (crc & 0x8000u) ? (uint16_t)((crc << 1) ^ 0x1021u) : (uint16_t)(crc << 1);
        }
    }
    return crc;
}

void lp_init(lp_frame_t *f, uint8_t type, uint8_t seq, uint8_t src, uint8_t dst)
{
    memset(f, 0, sizeof(*f));
    f->type = type;
    f->seq  = seq;
    f->src  = src;
    f->dst  = dst;
}

size_t lp_encode(const lp_frame_t *f, uint8_t *buf, size_t cap)
{
    if (f->len > LP_MAX_PAYLOAD) return 0;
    size_t total = LP_HEADER_LEN + f->len + LP_CRC_LEN;
    if (cap < total) return 0;

    buf[0] = LP_SYNC;
    buf[1] = (uint8_t)((LP_VERSION << 4) | (f->type & 0x0Fu));
    buf[2] = f->seq;
    buf[3] = (uint8_t)(((f->src & 0x0Fu) << 4) | (f->dst & 0x0Fu));
    buf[4] = f->len;
    if (f->len) memcpy(&buf[LP_HEADER_LEN], f->payload, f->len);

    uint16_t crc = lp_crc16(buf, LP_HEADER_LEN + f->len);
    buf[LP_HEADER_LEN + f->len]     = (uint8_t)(crc & 0xFFu);
    buf[LP_HEADER_LEN + f->len + 1] = (uint8_t)(crc >> 8);
    return total;
}

lp_status_t lp_decode(const uint8_t *buf, size_t len, lp_frame_t *out)
{
    if (len < LP_HEADER_LEN + LP_CRC_LEN) return LP_ERR_SHORT;
    if (buf[0] != LP_SYNC) return LP_ERR_SYNC;
    if ((buf[1] >> 4) != LP_VERSION) return LP_ERR_VERSION;

    uint8_t plen = buf[4];
    if (plen > LP_MAX_PAYLOAD) return LP_ERR_LEN;
    if (len < (size_t)LP_HEADER_LEN + plen + LP_CRC_LEN) return LP_ERR_SHORT;

    uint16_t rx  = (uint16_t)(buf[LP_HEADER_LEN + plen] | ((uint16_t)buf[LP_HEADER_LEN + plen + 1] << 8));
    uint16_t calc = lp_crc16(buf, LP_HEADER_LEN + plen);
    if (rx != calc) return LP_ERR_CRC;

    out->type = buf[1] & 0x0Fu;
    out->seq  = buf[2];
    out->src  = buf[3] >> 4;
    out->dst  = buf[3] & 0x0Fu;
    out->len  = plen;
    memset(out->payload, 0, sizeof(out->payload));
    if (plen) memcpy(out->payload, &buf[LP_HEADER_LEN], plen);
    return LP_OK;
}

/* ---- petites aides little-endian (indépendantes de l'alignement et de l'endianness de la machine) ---- */
static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

#define LEN_HEARTBEAT 2u
#define LEN_ALERT     19u
#define LEN_ACK       4u
#define LEN_AUTH      15u
#define LEN_PLAN_ACK  8u
#define LEN_ABORT     2u

void lp_pack_heartbeat(lp_frame_t *f, const lp_heartbeat_t *p)
{
    f->payload[0] = p->state;
    f->payload[1] = p->battery_pct;
    f->len = LEN_HEARTBEAT;
}

int lp_unpack_heartbeat(const lp_frame_t *f, lp_heartbeat_t *p)
{
    if (f->len != LEN_HEARTBEAT) return -1;
    p->state = f->payload[0];
    p->battery_pct = f->payload[1];
    return 0;
}

void lp_pack_alert(lp_frame_t *f, const lp_alert_t *p)
{
    uint8_t *d = f->payload;
    put16(&d[0], p->alert_id);
    put32(&d[2], (uint32_t)p->lat_e7);
    put32(&d[6], (uint32_t)p->lon_e7);
    put16(&d[10], (uint16_t)p->alt_dm);
    d[12] = p->confidence;
    d[13] = p->klass;
    put32(&d[14], p->timestamp_s);
    d[18] = p->err_radius_m;
    f->len = LEN_ALERT;
}

int lp_unpack_alert(const lp_frame_t *f, lp_alert_t *p)
{
    if (f->len != LEN_ALERT) return -1;
    const uint8_t *d = f->payload;
    p->alert_id    = get16(&d[0]);
    p->lat_e7      = (int32_t)get32(&d[2]);
    p->lon_e7      = (int32_t)get32(&d[6]);
    p->alt_dm      = (int16_t)get16(&d[10]);
    p->confidence  = d[12];
    p->klass       = d[13];
    p->timestamp_s = get32(&d[14]);
    p->err_radius_m = d[18];
    return 0;
}

void lp_pack_ack(lp_frame_t *f, const lp_ack_t *p)
{
    f->payload[0] = p->acked_seq;
    f->payload[1] = p->acked_type;
    put16(&f->payload[2], p->alert_id);
    f->len = LEN_ACK;
}

int lp_unpack_ack(const lp_frame_t *f, lp_ack_t *p)
{
    if (f->len != LEN_ACK) return -1;
    p->acked_seq  = f->payload[0];
    p->acked_type = f->payload[1];
    p->alert_id   = get16(&f->payload[2]);
    return 0;
}

void lp_pack_auth(lp_frame_t *f, const lp_auth_t *p)
{
    put16(&f->payload[0], p->plan_id);
    f->payload[2] = p->authorize;
    put32(&f->payload[3], p->nonce);
    memcpy(&f->payload[7], p->tag, 8);
    f->len = LEN_AUTH;
}

int lp_unpack_auth(const lp_frame_t *f, lp_auth_t *p)
{
    if (f->len != LEN_AUTH) return -1;
    p->plan_id   = get16(&f->payload[0]);
    p->authorize = f->payload[2];
    p->nonce     = get32(&f->payload[3]);
    memcpy(p->tag, &f->payload[7], 8);
    return 0;
}

void lp_pack_plan_ack(lp_frame_t *f, const lp_plan_ack_t *p)
{
    put16(&f->payload[0], p->plan_id);
    put16(&f->payload[2], p->mask);
    put32(&f->payload[4], p->nonce);
    f->len = LEN_PLAN_ACK;
}

int lp_unpack_plan_ack(const lp_frame_t *f, lp_plan_ack_t *p)
{
    if (f->len != LEN_PLAN_ACK) return -1;
    p->plan_id = get16(&f->payload[0]);
    p->mask    = get16(&f->payload[2]);
    p->nonce   = get32(&f->payload[4]);
    return 0;
}

void lp_pack_abort(lp_frame_t *f, const lp_abort_t *p)
{
    put16(&f->payload[0], p->alert_id);
    f->len = LEN_ABORT;
}

int lp_unpack_abort(const lp_frame_t *f, lp_abort_t *p)
{
    if (f->len != LEN_ABORT) return -1;
    p->alert_id = get16(&f->payload[0]);
    return 0;
}

int lp_pack_datagram(lp_frame_t *f, uint16_t payload_type, const uint8_t *data, size_t dlen)
{
    if (dlen > LP_MAX_DATAGRAM) return -1;
    f->payload[0] = (uint8_t)payload_type;
    f->payload[1] = (uint8_t)(payload_type >> 8);
    if (dlen) memcpy(&f->payload[2], data, dlen);
    f->len = (uint8_t)(2u + dlen);
    return 0;
}

int lp_unpack_datagram(const lp_frame_t *f, uint16_t *payload_type, const uint8_t **data)
{
    if (f->len < 2u || f->len > LP_MAX_PAYLOAD) return -1;
    *payload_type = (uint16_t)(f->payload[0] | ((uint16_t)f->payload[1] << 8));
    *data = &f->payload[2];
    return (int)(f->len - 2u);
}
