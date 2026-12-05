#include "fc_direct.h"
#include <string.h>

static uint16_t crc16(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) {
        crc ^= (uint16_t)((uint16_t)d[i] << 8);
        for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
static void put64(uint8_t *p, uint64_t v) { mav_put32(p, (uint32_t)v); mav_put32(p + 4, (uint32_t)(v >> 32)); }

static uint64_t now_us(const fc_direct_t *f) { return f->unix_us_at_sync + (uint64_t)(uint32_t)(f->now_ms - f->ms_at_sync) * 1000ull; }

/* PLAN_REPORT (50 octets) vers le SCOUT. Refus : points clés à zéro. */
static void send_report(fc_direct_t *f, const drop_plan_t *p, uint8_t accepted, uint8_t reason)
{
    uint8_t r[50]; memset(r, 0, sizeof(r));
    mav_put32(r, p->plan_id); mav_put32(r + 4, p->target_id);
    put64(r + 8, f->clock_ok ? now_us(f) : 0);
    r[16] = accepted; r[17] = reason;
    if (accepted) {
        mav_put16(r + 18, p->cap_cdeg); mav_put16(r + 20, 0); mav_put16(r + 22, p->agl_cm);
        unsigned last = p->n_points - 1u;
        mav_put32(r + 24, (uint32_t)p->pts[2 * (last - 1)]); mav_put32(r + 28, (uint32_t)p->pts[2 * (last - 1) + 1]);   /* entrée de la finale */
        mav_put32(r + 32, (uint32_t)p->largage_lat);        mav_put32(r + 36, (uint32_t)p->largage_lon);
        mav_put32(r + 40, (uint32_t)p->pts[2 * last]);      mav_put32(r + 44, (uint32_t)p->pts[2 * last + 1]);              /* sortie */
    }
    mav_put16(r + 48, crc16(r, 48));
    uint8_t dst = 0;
    if (tunnel_policy_tx(f->br->mesh->id, f->br->mesh->mode, TUN_PLAN_REPORT, r, sizeof(r), &dst) != 0) return;
    if (mesh_send_datagram(f->br->mesh, dst, TUN_PLAN_REPORT, r, sizeof(r)) == 0) f->reports_sent++;
}

static uint8_t reason_of(int refusal)
{
    switch (refusal) {
    case DP_REFUSE_PROPOSAL: return RP_PAS_UN_ORDRE;
    case DP_REFUSE_REPLAY:   return RP_REJOUE;
    case DP_REFUSE_EXPIRED:  return RP_PERIME;
    case DP_REFUSE_FUTURE:
    case DP_REFUSE_NO_CLOCK: return RP_FUTUR;
    default:                 return RP_PLAN_IMPOSSIBLE;       /* zone, hauteur, mission refusée par l'autopilote */
    }
}

static void on_deliver(void *hctx, uint8_t src, uint16_t pt, const uint8_t *data, uint8_t dlen)
{
    fc_direct_t *f = (fc_direct_t *)hctx;
    (void)src;
    if (pt != TUN_DROP_PLAN) return;          /* FIRE_TARGET et annulations : rien à faire sans calculateur (voir limites dans l'en-tête) */
    drop_plan_t dp;
    int r = drop_plan_decode(data, dlen, &dp);
    if (r != 0) { f->orders_refused++; f->last_refusal = r; return; }          /* trame abîmée : ignorée, pas de compte rendu */
    if (f->have_pending && dp.plan_id == f->pending.plan_id) return;           /* réémission de l'ordre en cours : l'autopilote a déjà la mission */
    if (f->lim.have_last && dp.plan_id == f->lim.last_plan_id) {               /* réémission d'un ordre déjà traité : même réponse */
        send_report(f, &dp, 1, RP_ACCEPTE);
        return;
    }
    r = drop_plan_accept(&dp, &f->lim, f->clock_ok, now_us(f));
    if (r == 0 && f->mc.state == MC_UPLOADING) { send_report(f, &dp, 0, RP_DEJA_ENGAGE); return; }
    if (r != 0) { f->orders_refused++; f->last_refusal = r; send_report(f, &dp, 0, reason_of(r)); return; }
    plan_t pl;
    if (drop_plan_to_plan(&dp, &pl) != 0 || mc_start(&f->mc, &pl, f->now_ms) != 0) {
        f->orders_refused++; f->last_refusal = -20; send_report(f, &dp, 0, RP_PLAN_IMPOSSIBLE); return;
    }
    f->pending = dp; f->have_pending = 1; f->orders_started++;
}

static void on_fc_msg(void *hctx, const mav_msg_t *m)
{
    fc_direct_t *f = (fc_direct_t *)hctx;
    if (m->msgid == MAVMSG_SYSTEM_TIME && m->sysid == f->mc.fc_sysid) {
        uint64_t u = (uint64_t)mav_get32(m->payload) | ((uint64_t)mav_get32(m->payload + 4) << 32);
        if (u > 1577836800000000ull) {                       /* après le 1er janvier 2020 : c'est bien un temps UTC, pas un temps depuis le démarrage */
            f->unix_us_at_sync = u; f->ms_at_sync = f->now_ms; f->clock_ok = 1;
        }
        return;
    }
    mc_state_t before = f->mc.state;
    mc_on_msg(&f->mc, m, f->now_ms);
    if (f->have_pending && before == MC_UPLOADING) {
        if (f->mc.state == MC_DONE) { f->lim.have_last = 1; f->lim.last_plan_id = f->pending.plan_id; send_report(f, &f->pending, 1, RP_ACCEPTE); f->have_pending = 0; }
        else if (f->mc.state == MC_FAILED) { send_report(f, &f->pending, 0, RP_PLAN_IMPOSSIBLE); f->have_pending = 0; }
    }
}

void fc_direct_init(fc_direct_t *f, tunnel_bridge_t *br, uint8_t fc_sysid, uint8_t servo_channel,
                    uint16_t pwm_open, uint16_t pwm_closed, uint8_t start_auto)
{
    memset(f, 0, sizeof(*f));
    f->br = br;
    mc_init(&f->mc, fc_sysid, servo_channel, pwm_open, pwm_closed, start_auto, br->uart_write, br->uctx);
    br->on_deliver = on_deliver;
    br->on_fc_msg = on_fc_msg;
    br->hctx = f;
    br->no_peer_heartbeat = 1;
}

void fc_direct_set_zone(fc_direct_t *f, int32_t lat_e7, int32_t lon_e7, uint32_t radius_m, uint16_t agl_max_cm)
{
    f->lim.zone_set = radius_m > 0; f->lim.zone_lat_e7 = lat_e7; f->lim.zone_lon_e7 = lon_e7;
    f->lim.zone_radius_m = radius_m; f->lim.agl_max_cm = agl_max_cm;
}

void fc_direct_tick(fc_direct_t *f, uint32_t now_ms)
{
    f->now_ms = now_ms;
    mission_client_t *c = &f->mc;
    mc_state_t before = c->state;
    mc_tick(c, now_ms);
    if (f->have_pending && before == MC_UPLOADING && c->state == MC_FAILED) { send_report(f, &f->pending, 0, RP_PLAN_IMPOSSIBLE); f->have_pending = 0; }
}
