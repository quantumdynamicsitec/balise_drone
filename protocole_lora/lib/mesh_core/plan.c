#include "plan.h"
#include <string.h>
#include "hmac_sha256.h"

#define ITEM_LEN 11u
#define FRAG_HDR 5u

static void put16(uint8_t *p, uint16_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); }
static void put32(uint8_t *p, uint32_t v) { p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24); }
static uint16_t get16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t get32(const uint8_t *p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

static uint8_t plan_frag_count_for(uint8_t n) { return (uint8_t)((n + PLAN_ITEMS_PER_FRAG - 1) / PLAN_ITEMS_PER_FRAG); }

static void put_item(uint8_t *d, const plan_item_t *it)
{
    d[0] = it->kind;
    put32(&d[1], (uint32_t)it->lat_e7);
    put32(&d[5], (uint32_t)it->lon_e7);
    put16(&d[9], (uint16_t)it->alt_dm);
}

static void get_item(const uint8_t *d, plan_item_t *it)
{
    it->kind   = d[0];
    it->lat_e7 = (int32_t)get32(&d[1]);
    it->lon_e7 = (int32_t)get32(&d[5]);
    it->alt_dm = (int16_t)get16(&d[9]);
}

int plan_validate(const plan_t *p)
{
    if (p->plan_id == 0 || p->plan_id == 0xFFFF) return -1;
    if (p->n < 2 || p->n > PLAN_MAX_ITEMS) return -2;
    int rel = 0, imp = 0;
    for (uint8_t i = 0; i < p->n; i++) {
        const plan_item_t *it = &p->items[i];
        if (it->kind > PLAN_IMPACT) return -3;
        if (it->kind == PLAN_RELEASE) rel++;
        if (it->kind == PLAN_IMPACT) imp++;
        if (it->lat_e7 < -900000000 || it->lat_e7 > 900000000) return -5;
        if (it->lon_e7 < -1800000000 || it->lon_e7 > 1800000000) return -5;
    }
    if (rel != 1 || imp != 1) return -4;
    return 0;
}

void plan_hash(const plan_t *p, uint8_t out[8])
{
    uint8_t buf[3 + PLAN_MAX_ITEMS * ITEM_LEN];
    size_t n = 0;
    put16(&buf[n], p->plan_id); n += 2;
    buf[n++] = p->n;
    for (uint8_t i = 0; i < p->n; i++) { put_item(&buf[n], &p->items[i]); n += ITEM_LEN; }
    uint8_t d[32];
    sha256(buf, n, d);
    memcpy(out, d, 8);
}

uint8_t plan_frag_count(const plan_t *p)
{
    return (uint8_t)((p->n + PLAN_ITEMS_PER_FRAG - 1) / PLAN_ITEMS_PER_FRAG);
}

void plan_pack_frag(lp_frame_t *f, const plan_t *p, uint8_t idx)
{
    f->type = LP_T_PLAN_FRAG;
    uint8_t first = (uint8_t)(idx * PLAN_ITEMS_PER_FRAG);
    uint8_t count = (uint8_t)(p->n - first);
    if (count > PLAN_ITEMS_PER_FRAG) count = PLAN_ITEMS_PER_FRAG;
    put16(&f->payload[0], p->plan_id);
    f->payload[2] = idx;
    f->payload[3] = plan_frag_count(p);
    f->payload[4] = p->n;
    for (uint8_t i = 0; i < count; i++) put_item(&f->payload[FRAG_HDR + i * ITEM_LEN], &p->items[first + i]);
    f->len = (uint8_t)(FRAG_HDR + count * ITEM_LEN);
}

uint16_t plan_full_mask(uint8_t total) { return (uint16_t)((1u << total) - 1u); }

void plan_rx_reset(plan_rx_t *r) { memset(r, 0, sizeof(*r)); }

int plan_rx_complete(const plan_rx_t *r)
{
    return r->active && r->mask == plan_full_mask(r->total);
}

int plan_rx_add(plan_rx_t *r, const lp_frame_t *f)
{
    if (f->type != LP_T_PLAN_FRAG || f->len < FRAG_HDR) return -1;
    uint16_t id = get16(&f->payload[0]);
    uint8_t idx = f->payload[2], total = f->payload[3], n = f->payload[4];
    if (total < 1 || total > PLAN_MAX_FRAGS || n < 1 || n > PLAN_MAX_ITEMS || idx >= total) return -1;
    if (plan_frag_count_for(n) != total) return -1;
    uint8_t first = (uint8_t)(idx * PLAN_ITEMS_PER_FRAG);
    if (first >= n) return -1;
    uint8_t count = (uint8_t)(n - first);
    if (count > PLAN_ITEMS_PER_FRAG) count = PLAN_ITEMS_PER_FRAG;
    if (f->len != FRAG_HDR + count * ITEM_LEN) return -1;

    if (!r->active || r->plan.plan_id != id) {
        plan_rx_reset(r);
        r->active = 1;
        r->plan.plan_id = id;
        r->plan.n = n;
        r->total = total;
    } else if (r->plan.n != n || r->total != total) {
        return -1;
    }

    int was_complete = plan_rx_complete(r);
    for (uint8_t i = 0; i < count; i++) get_item(&f->payload[FRAG_HDR + i * ITEM_LEN], &r->plan.items[first + i]);
    r->mask = (uint16_t)(r->mask | (1u << idx));
    return (!was_complete && plan_rx_complete(r)) ? 1 : 0;
}
