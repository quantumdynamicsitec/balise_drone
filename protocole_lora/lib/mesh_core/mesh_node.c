#include "mesh_node.h"
#include <string.h>
#include "hmac_sha256.h"

/* ---------- aides ---------- */

static uint32_t now_of(const mesh_node_t *n) { return n->io.now_ms(n->io.ctx); }

static void emit(mesh_node_t *n, mesh_event_t ev, uint8_t arg, uint16_t plan_id)
{
    if (n->io.event) n->io.event(n->io.ctx, ev, arg, plan_id);
}

static int send(mesh_node_t *n, lp_frame_t *f)
{
    f->seq = n->seq;
    f->src = n->id;
    if (!n->io.tx(n->io.ctx, f)) return 0;
    n->seq++;
    return 1;
}

static void send_ack(mesh_node_t *n, uint8_t dst, uint8_t acked_seq, uint8_t acked_type, uint16_t id)
{
    lp_frame_t f; lp_init(&f, LP_T_ACK, 0, n->id, dst);
    lp_ack_t a = { acked_seq, acked_type, id };
    lp_pack_ack(&f, &a);
    send(n, &f);
}

static void send_plan_ack(mesh_node_t *n, uint8_t dst, uint16_t plan_id, uint16_t mask, uint32_t nonce)
{
    lp_frame_t f; lp_init(&f, LP_T_PLAN_ACK, 0, n->id, dst);
    lp_plan_ack_t a = { plan_id, mask, nonce };
    lp_pack_plan_ack(&f, &a);
    send(n, &f);
}

static uint32_t nonzero_rand(mesh_node_t *n)
{
    uint32_t r;
    do { r = n->io.rand32(n->io.ctx); } while (r == 0);
    return r;
}

void mesh_auth_tag(const uint8_t *key, size_t klen, uint16_t plan_id, uint8_t authorize,
                   uint32_t nonce, const uint8_t plan_hash[8], uint8_t tag[8])
{
    uint8_t m[5 + 2 + 1 + 4 + 8], d[32];
    memcpy(m, "AUTH1", 5);
    m[5] = (uint8_t)plan_id; m[6] = (uint8_t)(plan_id >> 8);
    m[7] = authorize;
    m[8] = (uint8_t)nonce; m[9] = (uint8_t)(nonce >> 8); m[10] = (uint8_t)(nonce >> 16); m[11] = (uint8_t)(nonce >> 24);
    memcpy(&m[12], plan_hash, 8);
    hmac_sha256(key, klen, m, sizeof(m), d);
    memcpy(tag, d, 8);
}

/* ---------- initialisation ---------- */

void mesh_init(mesh_node_t *n, uint8_t id, const uint8_t *key, size_t klen, const mesh_io_t *io)
{
    memset(n, 0, sizeof(*n));
    n->id = id;
    n->klen = klen > sizeof(n->key) ? sizeof(n->key) : klen;
    memcpy(n->key, key, n->klen);
    n->io = *io;
    n->state = MESH_ST_IDLE;
    relay_cache_init(&n->cache);
    plan_rx_reset(&n->rx);
    n->last_hb_sent = now_of(n) - MESH_HB_MS;
}

void mesh_set_mode(mesh_node_t *n, uint8_t mode) { n->mode = mode; }

void mesh_mission_done(mesh_node_t *n)
{
    n->authorized = 0; n->nonce = 0; n->consumed_nonce = 0;
    plan_rx_reset(&n->rx);
    n->rx_reported = 0;
    n->state = MESH_ST_IDLE;
}

int mesh_send_datagram(mesh_node_t *n, uint8_t dst, uint16_t payload_type, const uint8_t *data, size_t dlen)
{
    lp_frame_t f; lp_init(&f, LP_T_TUNNEL, 0, n->id, dst);
    if (lp_pack_datagram(&f, payload_type, data, dlen) != 0) return -1;
    return send(n, &f) ? 0 : -3;
}

int mesh_peer_up(const mesh_node_t *n, uint8_t peer) { return peer < 4 ? n->link_up[peer] : 0; }
uint8_t mesh_state(const mesh_node_t *n) { return n->state; }

/* ---------- envoi de plans ---------- */

static int start_tx(mesh_node_t *n, const plan_t *p, uint8_t dst, int want_auth, uint8_t auth_value)
{
    if (plan_validate(p) != 0) return -1;
    if (n->tx.stage != 0) return -2;
    memset(&n->tx, 0, sizeof(n->tx));
    n->tx.plan = *p;
    n->tx.dst = dst;
    n->tx.stage = 1;
    n->tx.want_auth = (uint8_t)want_auth;
    n->tx.auth_value = auth_value;
    n->tx.last_ms = now_of(n) - MESH_RETRY_MS;   /* premier envoi au prochain tick */
    n->state = MESH_ST_SENDING;
    return 0;
}

int mesh_submit_plan(mesh_node_t *n, const plan_t *p)
{
    if (n->mode == MESH_MODE_AUTO) return start_tx(n, p, LP_NODE_DROPPER, 1, 1);
    return start_tx(n, p, LP_NODE_GROUND, 0, 0);
}

int mesh_validate_plan(mesh_node_t *n, const plan_t *p, int authorize)
{
    if (n->mode == MESH_MODE_AUTO) return -4;
    if (!authorize) {
        n->rx_reported = 0;
        plan_rx_reset(&n->rx);
        n->state = MESH_ST_IDLE;
        return mesh_abort(n, p->plan_id);
    }
    return start_tx(n, p, LP_NODE_DROPPER, 1, 1);
}

int mesh_abort(mesh_node_t *n, uint16_t plan_id)
{
    if (n->mode == MESH_MODE_AUTO && n->id != LP_NODE_DETECTOR) return -4;
    if (n->tx.stage && (plan_id == 0xFFFF || plan_id == n->tx.plan.plan_id)) n->tx.stage = 0;
    lp_frame_t f; lp_init(&f, LP_T_ABORT, 0, n->id, LP_NODE_BCAST);
    lp_abort_t a = { plan_id };
    lp_pack_abort(&f, &a);
    return send(n, &f) ? 0 : -3;
}

static void tx_tick(mesh_node_t *n, uint32_t now)
{
    mesh_tx_t *t = &n->tx;
    if (t->stage == 0) return;
    if ((uint32_t)(now - t->last_ms) < MESH_RETRY_MS) return;

    if (t->tries >= MESH_MAX_TRIES) {
        uint16_t id = t->plan.plan_id;
        int auth_stage = (t->stage == 2);
        t->stage = 0;
        n->state = MESH_ST_IDLE;
        emit(n, auth_stage ? MESH_EV_AUTH_FAILED : MESH_EV_PLAN_FAILED, 0, id);
        return;
    }

    if (t->stage == 1) {
        uint8_t total = plan_frag_count(&t->plan);
        int sent_any = 0, refused = 0;
        for (uint8_t i = 0; i < total; i++) {
            if (t->acked & (1u << i)) continue;
            lp_frame_t f; lp_init(&f, LP_T_PLAN_FRAG, 0, n->id, t->dst);
            plan_pack_frag(&f, &t->plan, i);
            if (send(n, &f)) sent_any = 1; else { refused = 1; break; }
        }
        if (sent_any || !refused) { t->tries++; t->last_ms = now; }   /* tout refusé par la limite d'émission : on réessaie sans compter */
    } else {
        uint8_t h[8], tag[8];
        plan_hash(&t->plan, h);
        mesh_auth_tag(n->key, n->klen, t->plan.plan_id, t->auth_value, t->nonce, h, tag);
        lp_frame_t f; lp_init(&f, LP_T_AUTH, 0, n->id, t->dst);
        lp_auth_t a; a.plan_id = t->plan.plan_id; a.authorize = t->auth_value; a.nonce = t->nonce; memcpy(a.tag, tag, 8);
        lp_pack_auth(&f, &a);
        if (send(n, &f)) { t->tries++; t->last_ms = now; }
    }
}

/* ---------- réception ---------- */

static void on_plan_frag(mesh_node_t *n, const lp_frame_t *f, uint32_t now)
{
    if (n->id == LP_NODE_DETECTOR) return;
    if (n->mode == MESH_MODE_AUTO) {
        if (n->id != LP_NODE_DROPPER || f->src != LP_NODE_DETECTOR) return;
        /* mission autorisée en cours : on n'accepte pas un autre plan avant mesh_mission_done() */
        if (n->authorized && n->rx.active && f->payload[0] + (f->payload[1] << 8) != n->authorized_plan) return;
    } else {
        if (n->id == LP_NODE_GROUND && f->src != LP_NODE_DETECTOR) return;
        if (n->id == LP_NODE_DROPPER && f->src != LP_NODE_GROUND) return;
    }

    int was_active = n->rx.active;
    uint16_t before = n->rx.plan.plan_id;
    int r = plan_rx_add(&n->rx, f);
    if (r < 0) return;

    if (!was_active || before != n->rx.plan.plan_id) {      /* nouveau plan : on oublie l'état de l'ancien */
        n->rx_reported = 0; n->nonce = 0; n->authorized = 0; n->consumed_nonce = 0;
    }

    if (r == 1) {                                            /* vient d'être complété */
        if (plan_validate(&n->rx.plan) != 0) { plan_rx_reset(&n->rx); return; }
        if (n->id == LP_NODE_DROPPER) { n->nonce = nonzero_rand(n); n->rx_done_ms = now; }
        n->state = MESH_ST_REVIEW;
        if (!n->rx_reported) {
            n->rx_reported = 1;
            if (n->io.plan_received) n->io.plan_received(n->io.ctx, &n->rx.plan);
        }
    }
    uint32_t nonce = (n->id == LP_NODE_DROPPER && plan_rx_complete(&n->rx)) ? n->nonce : 0;
    send_plan_ack(n, f->src, n->rx.plan.plan_id, n->rx.mask, nonce);
}

static void on_plan_ack(mesh_node_t *n, const lp_frame_t *f)
{
    lp_plan_ack_t a;
    mesh_tx_t *t = &n->tx;
    if (lp_unpack_plan_ack(f, &a) != 0) return;
    if (t->stage != 1 || a.plan_id != t->plan.plan_id || f->src != t->dst) return;

    t->acked = (uint16_t)(t->acked | a.mask);
    if (a.nonce) t->nonce = a.nonce;
    uint16_t full = plan_full_mask(plan_frag_count(&t->plan));
    if ((t->acked & full) != full) return;
    if (t->want_auth && t->nonce == 0) return;

    emit(n, MESH_EV_PLAN_DELIVERED, 0, t->plan.plan_id);
    if (t->want_auth) {
        t->stage = 2; t->tries = 0; t->last_ms = now_of(n) - MESH_RETRY_MS;
    } else {
        t->stage = 0;
        n->state = MESH_ST_IDLE;
    }
}

static void on_ack(mesh_node_t *n, const lp_frame_t *f)
{
    lp_ack_t a;
    mesh_tx_t *t = &n->tx;
    if (lp_unpack_ack(f, &a) != 0) return;
    if (t->stage == 2 && a.acked_type == LP_T_AUTH && a.alert_id == t->plan.plan_id && f->src == t->dst) {
        t->stage = 0;
        n->state = MESH_ST_IDLE;
        emit(n, MESH_EV_AUTH_DELIVERED, 0, a.alert_id);
    }
}

static void on_auth(mesh_node_t *n, const lp_frame_t *f, uint32_t now)
{
    lp_auth_t a;
    (void)now;
    if (n->id != LP_NODE_DROPPER) return;
    if (lp_unpack_auth(f, &a) != 0) return;
    /* Seule la source prévue par le mode peut autoriser : le détecteur en AUTO, la station sol sinon. */
    if (f->src != (n->mode == MESH_MODE_AUTO ? LP_NODE_DETECTOR : LP_NODE_GROUND)) {
        emit(n, MESH_EV_AUTH_REJECTED, 4, a.plan_id);
        return;
    }

    int pending = n->rx.active && plan_rx_complete(&n->rx) && n->rx.plan.plan_id == a.plan_id;
    uint8_t h[8], expect[8];

    /* Copie de la même autorisation déjà acceptée (l'accusé s'est perdu) : on ré-acquitte, sans rien relancer. */
    if (pending && n->nonce == 0 && n->consumed_nonce != 0 && a.nonce == n->consumed_nonce) {
        plan_hash(&n->rx.plan, h);
        mesh_auth_tag(n->key, n->klen, a.plan_id, a.authorize, a.nonce, h, expect);
        if (ct_equal(expect, a.tag, 8)) send_ack(n, f->src, f->seq, LP_T_AUTH, a.plan_id);
        return;
    }
    if (!pending || n->nonce == 0) { emit(n, MESH_EV_AUTH_REJECTED, 1, a.plan_id); return; }
    if (a.nonce != n->nonce)       { emit(n, MESH_EV_AUTH_REJECTED, 2, a.plan_id); return; }

    plan_hash(&n->rx.plan, h);
    mesh_auth_tag(n->key, n->klen, a.plan_id, a.authorize, a.nonce, h, expect);
    if (!ct_equal(expect, a.tag, 8)) { emit(n, MESH_EV_AUTH_REJECTED, 3, a.plan_id); return; }

    n->consumed_nonce = n->nonce;
    n->nonce = 0;                                   /* usage unique */
    send_ack(n, f->src, f->seq, LP_T_AUTH, a.plan_id);

    if (a.authorize == 1) {
        n->authorized = 1;
        n->authorized_plan = a.plan_id;
        n->state = MESH_ST_AUTHORIZED;
        emit(n, MESH_EV_AUTHORIZED, 0, a.plan_id);
        if (n->io.drop_authorized) n->io.drop_authorized(n->io.ctx, &n->rx.plan);
    } else {
        plan_rx_reset(&n->rx);
        n->rx_reported = 0;
        n->state = MESH_ST_IDLE;
        emit(n, MESH_EV_ABORTED, 0, a.plan_id);
    }
}

static void on_abort(mesh_node_t *n, const lp_frame_t *f)
{
    lp_abort_t a;
    if (lp_unpack_abort(f, &a) != 0) return;
    if (n->mode == MESH_MODE_AUTO && f->src != LP_NODE_DETECTOR) return;   /* en AUTO, seul le détecteur peut annuler */
    if (n->mode == MESH_MODE_AUTO && n->id == LP_NODE_GROUND) {
        if (n->obs.active && (a.alert_id == 0xFFFF || a.alert_id == n->obs.plan.plan_id)) {
            plan_rx_reset(&n->obs); n->obs_reported = 0; n->obs_auth_seen = 0;
            emit(n, MESH_EV_ABORTED, 0, a.alert_id);
        }
        return;
    }
    int match_rx = n->rx.active && (a.alert_id == 0xFFFF || a.alert_id == n->rx.plan.plan_id);
    int match_tx = n->tx.stage && (a.alert_id == 0xFFFF || a.alert_id == n->tx.plan.plan_id);
    if (!match_rx && !match_tx) return;
    if (match_rx) { plan_rx_reset(&n->rx); n->rx_reported = 0; n->nonce = 0; n->authorized = 0; n->consumed_nonce = 0; }
    if (match_tx) n->tx.stage = 0;
    n->state = MESH_ST_IDLE;
    emit(n, MESH_EV_ABORTED, 0, a.alert_id);
}

/* Mode AUTO, station sol : écoute passive des échanges entre détecteur et largueur, pour l'affichage seulement. */
static void snoop(mesh_node_t *n, const lp_frame_t *f)
{
    if (f->type == LP_T_PLAN_FRAG && f->src == LP_NODE_DETECTOR && f->dst == LP_NODE_DROPPER) {
        int was_active = n->obs.active;
        uint16_t before = n->obs.plan.plan_id;
        int r = plan_rx_add(&n->obs, f);
        if (r < 0) return;
        if (!was_active || before != n->obs.plan.plan_id) { n->obs_reported = 0; n->obs_auth_seen = 0; }
        if (r == 1 && plan_validate(&n->obs.plan) == 0 && !n->obs_reported) {
            n->obs_reported = 1;
            if (n->io.plan_received) n->io.plan_received(n->io.ctx, &n->obs.plan);
        }
    } else if (f->type == LP_T_ACK && f->src == LP_NODE_DROPPER && f->dst == LP_NODE_DETECTOR) {
        lp_ack_t a;
        if (lp_unpack_ack(f, &a) != 0) return;
        if (a.acked_type == LP_T_AUTH && n->obs.active && plan_rx_complete(&n->obs) &&
            a.alert_id == n->obs.plan.plan_id && !n->obs_auth_seen) {
            n->obs_auth_seen = 1;
            emit(n, MESH_EV_AUTH_DELIVERED, 0, a.alert_id);    /* le largueur a accepté l'autorisation du détecteur */
        }
    }
}

static void queue_relay(mesh_node_t *n, const lp_frame_t *f, uint32_t now)
{
    for (int i = 0; i < MESH_RELAY_Q; i++) {
        if (!n->relay[i].used) {
            n->relay[i].f = *f;
            n->relay[i].due = now + 20u + (n->io.rand32(n->io.ctx) % 60u);   /* décalage aléatoire contre les collisions */
            n->relay[i].used = 1;
            return;
        }
    }
}

void mesh_rx(mesh_node_t *n, const lp_frame_t *f)
{
    uint32_t now = now_of(n);
    if (f->src == n->id || f->src > 3) return;

    if (f->type == LP_T_HEARTBEAT) {
        n->hb_last[f->src] = now;
        n->hb_seen[f->src] = 1;
        return;
    }
    if (relay_cache_seen(&n->cache, f->src, f->seq, now)) return;   /* déjà vue par un autre chemin */

    if (f->dst != n->id) queue_relay(n, f, now);
    if (f->type == LP_T_TUNNEL) {
        uint16_t pt; const uint8_t *d; int dl = lp_unpack_datagram(f, &pt, &d);
        int mine = (f->dst == n->id || f->dst == LP_NODE_BCAST);
        if (dl >= 0 && n->io.datagram && (mine || n->id == LP_NODE_GROUND))
            n->io.datagram(n->io.ctx, f->src, f->dst, pt, d, (uint8_t)dl);
        return;
    }
    if (f->dst != n->id && f->dst != LP_NODE_BCAST) {
        if (n->mode == MESH_MODE_AUTO && n->id == LP_NODE_GROUND) snoop(n, f);
        return;
    }

    switch (f->type) {
    case LP_T_PLAN_FRAG: on_plan_frag(n, f, now); break;
    case LP_T_PLAN_ACK:  on_plan_ack(n, f); break;
    case LP_T_ACK:       on_ack(n, f); break;
    case LP_T_AUTH:      on_auth(n, f, now); break;
    case LP_T_ABORT:     on_abort(n, f); break;
    default: break;
    }
}

/* ---------- horloge ---------- */

void mesh_tick(mesh_node_t *n)
{
    uint32_t now = now_of(n);

    if ((uint32_t)(now - n->last_hb_sent) >= MESH_HB_MS) {
        lp_frame_t f; lp_init(&f, LP_T_HEARTBEAT, 0, n->id, LP_NODE_BCAST);
        lp_heartbeat_t h = { n->state, 255 };
        lp_pack_heartbeat(&f, &h);
        if (send(n, &f)) n->last_hb_sent = now;
    }

    for (uint8_t p = 1; p <= 3; p++) {
        if (p == n->id) continue;
        uint8_t up = n->hb_seen[p] && (uint32_t)(now - n->hb_last[p]) < MESH_LINK_TIMEOUT_MS;
        if (up != n->link_up[p]) {
            n->link_up[p] = up;
            emit(n, up ? MESH_EV_LINK_UP : MESH_EV_LINK_DOWN, p, 0);
        }
    }

    for (int i = 0; i < MESH_RELAY_Q; i++) {
        if (n->relay[i].used && (int32_t)(now - n->relay[i].due) >= 0) {
            if (n->io.tx(n->io.ctx, &n->relay[i].f)) n->relay[i].used = 0;
        }
    }

    tx_tick(n, now);

    if (n->id == LP_NODE_DROPPER && n->rx.active && plan_rx_complete(&n->rx) && !n->authorized &&
        n->nonce != 0 && (uint32_t)(now - n->rx_done_ms) > MESH_AUTH_VALID_MS) {
        uint16_t id = n->rx.plan.plan_id;
        plan_rx_reset(&n->rx);
        n->rx_reported = 0; n->nonce = 0;
        n->state = MESH_ST_IDLE;
        emit(n, MESH_EV_EXPIRED, 0, id);
    }
}
