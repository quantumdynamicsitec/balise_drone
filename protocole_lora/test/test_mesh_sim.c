/*
 * Simulation du réseau complet sur PC : trois nœuds (détecteur, largueur, sol) qui utilisent le même
 * code que le firmware, reliés par une radio simulée (pertes aléatoires, topologie réglable),
 * plus un attaquant qui peut écouter, injecter, modifier ou supprimer des trames.
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "mesh_node.h"

#define N_NODES 3
#define AIR_MAX 2048
#define SNIFF_MAX 4096

static int failures = 0;
#define CHECK(c, m) do { if (!(c)) { printf("ECHEC : %s (ligne %d)\n", m, __LINE__); failures++; } } while (0)

static const uint8_t KEY[32]   = { 'k','e','y','-','m','e','s','h',0,1,2,3,4,5,6,7,8,9,10,11,12,13,14,15,16,17,18,19,20,21,22,23 };
static const uint8_t KEY_ATK[32] = { 'a','t','t','a','c','k','e','r',9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9,9 };

typedef struct { int used, to; uint32_t at; uint8_t b[LP_MAX_FRAME]; size_t len; } air_t;
typedef struct { int from; uint8_t b[LP_MAX_FRAME]; size_t len; } sniff_t;

typedef struct sim sim_t;
typedef struct { sim_t *s; int idx; } ctx_t;

struct sim {
    uint32_t now, rng;
    int reach[N_NODES][N_NODES];
    int loss_pct;
    mesh_node_t node[N_NODES];
    ctx_t ctx[N_NODES];
    uint32_t nrng[N_NODES];
    air_t air[AIR_MAX];
    sniff_t sniff[SNIFF_MAX]; int n_sniff;
    int (*mutate)(int from, int to, uint8_t *b, size_t *len);
    int ev[N_NODES][16]; int ev_arg[N_NODES][16];
    int plan_rx_count[N_NODES];
    plan_t plan_rx_last[N_NODES];
    int drop_count; plan_t drop_plan;
    int total_tx, tx_frag_to_dropper;
    uint8_t atk_seq;
};

static uint32_t xs(uint32_t *s) { uint32_t x = *s ? *s : 1; x ^= x << 13; x ^= x >> 17; x ^= x << 5; *s = x; return x; }

static int io_tx(void *c, const lp_frame_t *f)
{
    ctx_t *x = (ctx_t *)c; sim_t *s = x->s;
    uint8_t b[LP_MAX_FRAME];
    size_t len = lp_encode(f, b, sizeof(b));
    s->total_tx++;
    if (f->type == LP_T_PLAN_FRAG && f->dst == LP_NODE_DROPPER && f->src == LP_NODE_GROUND) s->tx_frag_to_dropper++;
    if (s->n_sniff < SNIFF_MAX) { s->sniff[s->n_sniff].from = x->idx; memcpy(s->sniff[s->n_sniff].b, b, len); s->sniff[s->n_sniff].len = len; s->n_sniff++; }
    for (int j = 0; j < N_NODES; j++) {
        if (j == x->idx || !s->reach[x->idx][j]) continue;
        if ((int)(xs(&s->rng) % 100) < s->loss_pct) continue;
        uint8_t bb[LP_MAX_FRAME]; size_t l = len; memcpy(bb, b, len);
        if (s->mutate && !s->mutate(x->idx, j, bb, &l)) continue;
        for (int k = 0; k < AIR_MAX; k++) if (!s->air[k].used) {
            s->air[k].used = 1; s->air[k].to = j; s->air[k].at = s->now + 5; memcpy(s->air[k].b, bb, l); s->air[k].len = l; break;
        }
    }
    return 1;
}
static uint32_t io_now(void *c) { return ((ctx_t *)c)->s->now; }
static uint32_t io_rand(void *c) { ctx_t *x = (ctx_t *)c; return xs(&x->s->nrng[x->idx]); }
static void io_event(void *c, mesh_event_t ev, uint8_t arg, uint16_t id) { ctx_t *x = (ctx_t *)c; (void)id; x->s->ev[x->idx][ev]++; x->s->ev_arg[x->idx][ev] = arg; }
static void io_plan_rx(void *c, const plan_t *p) { ctx_t *x = (ctx_t *)c; x->s->plan_rx_count[x->idx]++; x->s->plan_rx_last[x->idx] = *p; }
static void io_drop(void *c, const plan_t *p) { ctx_t *x = (ctx_t *)c; x->s->drop_count++; x->s->drop_plan = *p; }

enum { DET = 0, DRP = 1, GND = 2 };

static uint8_t g_mode = MESH_MODE_VALIDATED;   /* mode donné aux trois nœuds par sim_init */

static void sim_init(sim_t *s, int loss_pct, uint32_t seed, int ground_hears_dropper)
{
    memset(s, 0, sizeof(*s));
    s->rng = seed * 2654435761u + 1; s->loss_pct = loss_pct; s->atk_seq = 250;
    for (int i = 0; i < N_NODES; i++) for (int j = 0; j < N_NODES; j++) s->reach[i][j] = (i != j);
    if (!ground_hears_dropper) { s->reach[GND][DRP] = 0; s->reach[DRP][GND] = 0; }
    for (int i = 0; i < N_NODES; i++) {
        s->ctx[i].s = s; s->ctx[i].idx = i; s->nrng[i] = seed * 40503u + (uint32_t)i * 7919u + 3;
        mesh_io_t io = { io_tx, io_now, io_rand, io_event, io_plan_rx, io_drop, &s->ctx[i], NULL };
        mesh_init(&s->node[i], (uint8_t)(i + 1), KEY, sizeof(KEY), &io);
        mesh_set_mode(&s->node[i], g_mode);
    }
}

static void sim_run(sim_t *s, uint32_t ms)
{
    for (uint32_t t = 0; t < ms; t++) {
        s->now++;
        for (int k = 0; k < AIR_MAX; k++) if (s->air[k].used && s->air[k].at <= s->now) {
            lp_frame_t f;
            if (lp_decode(s->air[k].b, s->air[k].len, &f) == LP_OK) mesh_rx(&s->node[s->air[k].to], &f);
            s->air[k].used = 0;
        }
        for (int i = 0; i < N_NODES; i++) mesh_tick(&s->node[i]);
    }
}

#define RUN_UNTIL(s, cond, max_ms) do { uint32_t _t = 0; while (!(cond) && _t < (max_ms)) { sim_run((s), 10); _t += 10; } } while (0)

static plan_t sample_plan(uint16_t id)
{
    plan_t p; memset(&p, 0, sizeof(p));
    p.plan_id = id; p.n = 5;
    p.items[0] = (plan_item_t){ PLAN_WAYPOINT, 488100000, 21100000, 800 };
    p.items[1] = (plan_item_t){ PLAN_WAYPOINT, 488120000, 21110000, 800 };
    p.items[2] = (plan_item_t){ PLAN_RELEASE,  488140000, 21120000, 300 };
    p.items[3] = (plan_item_t){ PLAN_WAYPOINT, 488160000, 21130000, 800 };
    p.items[4] = (plan_item_t){ PLAN_IMPACT,   488150000, 21125000, 0 };
    return p;
}

static int plans_equal(const plan_t *a, const plan_t *b)
{
    return a->plan_id == b->plan_id && a->n == b->n && memcmp(a->items, b->items, a->n * sizeof(plan_item_t)) == 0;
}

/* Parcours complet : proposition -> relecture -> validation -> autorisation. Renvoie 1 si le largueur est autorisé. */
static int full_flow(sim_t *s, plan_t *edited, uint32_t max_each_ms)
{
    plan_t p = sample_plan(1);
    CHECK(mesh_submit_plan(&s->node[DET], &p) == 0, "soumission acceptee");
    RUN_UNTIL(s, s->plan_rx_count[GND] >= 1, max_each_ms);
    if (s->plan_rx_count[GND] < 1) return 0;
    *edited = s->plan_rx_last[GND];
    edited->items[0].alt_dm += 50;                         /* le pompier corrige une altitude */
    CHECK(mesh_validate_plan(&s->node[GND], edited, 1) == 0, "validation acceptee");
    RUN_UNTIL(s, s->drop_count >= 1, max_each_ms);
    return s->drop_count >= 1;
}

static void inject(sim_t *s, int from_id, int to_idx, lp_frame_t *f)
{
    f->src = (uint8_t)from_id; f->seq = s->atk_seq--;
    uint8_t b[LP_MAX_FRAME]; size_t n = lp_encode(f, b, sizeof(b));
    for (int k = 0; k < AIR_MAX; k++) if (!s->air[k].used) { s->air[k].used = 1; s->air[k].to = to_idx; s->air[k].at = s->now + 5; memcpy(s->air[k].b, b, n); s->air[k].len = n; break; }
    if (s->n_sniff < SNIFF_MAX) { s->sniff[s->n_sniff].from = -1; memcpy(s->sniff[s->n_sniff].b, b, n); s->sniff[s->n_sniff].len = n; s->n_sniff++; }
}

/* Dernier PLAN_ACK du largueur avec un nonce, écouté par l'attaquant */
static int sniff_nonce(sim_t *s, uint16_t plan_id, uint32_t *nonce)
{
    for (int i = s->n_sniff - 1; i >= 0; i--) {
        lp_frame_t f; lp_plan_ack_t a;
        if (s->sniff[i].from == DRP && lp_decode(s->sniff[i].b, s->sniff[i].len, &f) == LP_OK && f.type == LP_T_PLAN_ACK &&
            lp_unpack_plan_ack(&f, &a) == 0 && a.plan_id == plan_id && a.nonce) { *nonce = a.nonce; return 1; }
    }
    return 0;
}

static void spoof_plan_to_dropper(sim_t *s, const plan_t *p)
{
    for (uint8_t i = 0; i < plan_frag_count(p); i++) {
        lp_frame_t f; lp_init(&f, 0, 0, LP_NODE_GROUND, LP_NODE_DROPPER); plan_pack_frag(&f, p, i);
        inject(s, LP_NODE_GROUND, DRP, &f);
    }
}

/* ---------------- scénarios ---------------- */

static void test_happy_path(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 1, 1);
    plan_t edited;
    sim_run(s, 100);
    CHECK(s->drop_count == 0 && s->plan_rx_count[DRP] == 0, "rien n'est autorise avant la validation");
    int ok = full_flow(s, &edited, 5000);
    CHECK(ok, "parcours complet sans perte");
    CHECK(plans_equal(&s->drop_plan, &edited), "le largueur execute exactement le plan valide par l'operateur");
    CHECK(s->ev[DET][MESH_EV_PLAN_DELIVERED] == 1 && s->plan_rx_count[GND] == 1, "plan livre au sol une seule fois");
    RUN_UNTIL(s, s->ev[GND][MESH_EV_AUTH_DELIVERED] == 1, 3000);
    CHECK(s->ev[GND][MESH_EV_AUTH_DELIVERED] == 1, "sol informe de l'autorisation recue");
    CHECK(s->drop_count == 1 && s->ev[DRP][MESH_EV_AUTHORIZED] == 1, "autorisation prise en compte une seule fois");
    sim_run(s, 6000);
    CHECK(mesh_peer_up(&s->node[GND], 1) && mesh_peer_up(&s->node[GND], 2) && mesh_peer_up(&s->node[DET], 2), "liens annonces par les heartbeats");
    CHECK(s->total_tx < 400, "pas de tempete de relais");
    free(s);
}

static void test_lossy(void)
{
    int fails = 0, once = 0;
    for (uint32_t seed = 1; seed <= 40; seed++) {
        sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 25, seed, 1);
        plan_t e;
        if (!full_flow(s, &e, 60000)) fails++;
        else {
            RUN_UNTIL(s, s->ev[GND][MESH_EV_AUTH_DELIVERED] >= 1, 20000);
            sim_run(s, 3000);
            if (s->drop_count == 1 && s->plan_rx_count[GND] == 1 && s->plan_rx_count[DRP] == 1) once++;
        }
        free(s);
    }
    printf("  pertes 25 %% : %d/40 parcours reussis, %d sans doublon d'execution\n", 40 - fails, once);
    CHECK(fails == 0, "parcours complet avec 25 % de pertes sur 40 graines");
    CHECK(once == 40 - fails, "jamais de double execution malgre les retransmissions");
}

static void test_line_topology(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 10, 7, 0);   /* le sol n'entend pas le largueur directement */
    plan_t e;
    CHECK(full_flow(s, &e, 60000), "parcours complet avec relais par le detecteur");
    CHECK(plans_equal(&s->drop_plan, &e), "plan identique apres relais");
    free(s);
}

static void test_forged_auth(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 3, 1);
    plan_t p = sample_plan(5);
    spoof_plan_to_dropper(s, &p);
    sim_run(s, 300);
    uint32_t nonce = 0;
    CHECK(sniff_nonce(s, 5, &nonce), "l'attaquant lit le nonce (il est public)");
    uint8_t h[8], tag[8]; plan_hash(&p, h);
    mesh_auth_tag(KEY_ATK, 32, 5, 1, nonce, h, tag);          /* mauvaise cle */
    lp_frame_t f; lp_init(&f, LP_T_AUTH, 0, LP_NODE_GROUND, LP_NODE_DROPPER);
    lp_auth_t a = { 5, 1, nonce, { 0 } }; memcpy(a.tag, tag, 8); lp_pack_auth(&f, &a);
    inject(s, LP_NODE_GROUND, DRP, &f);
    sim_run(s, 300);
    CHECK(s->drop_count == 0 && s->ev[DRP][MESH_EV_AUTHORIZED] == 0, "fausse signature : pas de largage");
    CHECK(s->ev[DRP][MESH_EV_AUTH_REJECTED] == 1 && s->ev_arg[DRP][MESH_EV_AUTH_REJECTED] == 3, "rejet signale (signature)");

    lp_init(&f, LP_T_AUTH, 0, LP_NODE_GROUND, LP_NODE_DROPPER);
    a.nonce = nonce + 1; mesh_auth_tag(KEY, 32, 5, 1, a.nonce, h, a.tag); lp_pack_auth(&f, &a);
    inject(s, LP_NODE_GROUND, DRP, &f);
    sim_run(s, 300);
    CHECK(s->drop_count == 0 && s->ev_arg[DRP][MESH_EV_AUTH_REJECTED] == 2, "mauvais nonce : rejet");

    lp_init(&f, LP_T_AUTH, 0, LP_NODE_GROUND, LP_NODE_DROPPER);
    lp_auth_t b = { 99, 1, nonce, { 0 } }; lp_pack_auth(&f, &b);   /* plan inconnu */
    inject(s, LP_NODE_GROUND, DRP, &f);
    sim_run(s, 300);
    CHECK(s->drop_count == 0 && s->ev_arg[DRP][MESH_EV_AUTH_REJECTED] == 1, "autorisation pour un plan inconnu : rejet");
    free(s);
}

static void test_replay(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 4, 1);
    plan_t e;
    CHECK(full_flow(s, &e, 5000), "session legitime");
    sim_run(s, 1000);
    CHECK(s->drop_count == 1, "une execution");

    lp_frame_t auth; int found = 0;
    for (int i = 0; i < s->n_sniff && !found; i++) {
        lp_frame_t f;
        if (lp_decode(s->sniff[i].b, s->sniff[i].len, &f) == LP_OK && f.type == LP_T_AUTH) { auth = f; found = 1; }
    }
    CHECK(found, "l'attaquant a enregistre l'autorisation");

    /* copie immediate : ne relance rien */
    lp_frame_t again = auth; inject(s, LP_NODE_GROUND, DRP, &again);
    sim_run(s, 300);
    CHECK(s->drop_count == 1, "copie de l'autorisation dans la meme session : pas de second largage");

    /* nouvelle session pour le meme plan : annulation puis plan rejoue, nouveau nonce */
    lp_frame_t ab; lp_init(&ab, LP_T_ABORT, 0, LP_NODE_GROUND, LP_NODE_DROPPER);
    lp_abort_t ax = { 0xFFFF }; lp_pack_abort(&ab, &ax); inject(s, LP_NODE_GROUND, DRP, &ab);
    sim_run(s, 300);
    spoof_plan_to_dropper(s, &e);
    sim_run(s, 300);
    again = auth; inject(s, LP_NODE_GROUND, DRP, &again);
    sim_run(s, 300);
    CHECK(s->drop_count == 1, "rejeu dans une nouvelle session : pas de largage");
    CHECK(s->ev[DRP][MESH_EV_AUTH_REJECTED] >= 1 && s->ev_arg[DRP][MESH_EV_AUTH_REJECTED] == 2, "rejeu rejete pour nonce perime");
    free(s);
}

static int mutate_frag(int from, int to, uint8_t *b, size_t *len)
{
    if (from != GND || to != DRP) return 1;
    lp_frame_t f;
    if (lp_decode(b, *len, &f) != LP_OK || f.type != LP_T_PLAN_FRAG || f.payload[2] != 1) return 1;
    f.payload[5 + 1 + 4 + 0] ^= 0x01;   /* un bit de la longitude du premier point du fragment 1 */
    f.payload[5 + 1] ^= 0x40;           /* un bit de la latitude du premier point du fragment 1 (le point de largage) */
    *len = lp_encode(&f, b, LP_MAX_FRAME);   /* l'attaquant recalcule le CRC */
    return 1;
}

static void test_tampered_plan(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 5, 1);
    s->mutate = mutate_frag;
    plan_t p = sample_plan(1), e;
    mesh_submit_plan(&s->node[DET], &p);
    RUN_UNTIL(s, s->plan_rx_count[GND] >= 1, 5000);
    e = s->plan_rx_last[GND];
    mesh_validate_plan(&s->node[GND], &e, 1);
    RUN_UNTIL(s, s->ev[GND][MESH_EV_AUTH_FAILED] >= 1, 30000);
    CHECK(s->plan_rx_count[DRP] == 1, "le largueur a bien recu un plan (altere)");
    CHECK(!plans_equal(&s->plan_rx_last[DRP], &e), "le plan recu par le largueur differe de celui valide");
    CHECK(s->drop_count == 0 && s->ev[DRP][MESH_EV_AUTHORIZED] == 0, "plan altere : jamais de largage");
    CHECK(s->ev[DRP][MESH_EV_AUTH_REJECTED] >= 1 && s->ev_arg[DRP][MESH_EV_AUTH_REJECTED] == 3, "signature invalide pour le contenu recu");
    CHECK(s->ev[GND][MESH_EV_AUTH_FAILED] == 1, "le sol est informe de l'echec");
    free(s);
}

static int drop_auth(int from, int to, uint8_t *b, size_t *len)
{
    (void)from; (void)to; (void)len;
    return (b[1] & 0x0F) != LP_T_AUTH;     /* supprime toutes les autorisations */
}

static void test_no_auth_no_drop(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 6, 1);
    s->mutate = drop_auth;
    plan_t p = sample_plan(1), e;
    mesh_submit_plan(&s->node[DET], &p);
    RUN_UNTIL(s, s->plan_rx_count[GND] >= 1, 5000);
    e = s->plan_rx_last[GND];
    mesh_validate_plan(&s->node[GND], &e, 1);
    sim_run(s, 60000);
    CHECK(s->plan_rx_count[DRP] == 1 && s->drop_count == 0, "plan recu mais sans autorisation : aucun largage");
    CHECK(s->ev[GND][MESH_EV_AUTH_FAILED] == 1, "le sol constate l'echec de l'autorisation");
    sim_run(s, 70000);
    CHECK(s->ev[DRP][MESH_EV_EXPIRED] == 1 && s->drop_count == 0, "plan abandonne apres 120 s sans autorisation");
    CHECK(mesh_state(&s->node[DRP]) == MESH_ST_IDLE, "largueur revenu au repos");
    free(s);
}

static void test_operator_rejects(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 8, 1);
    plan_t p = sample_plan(1);
    mesh_submit_plan(&s->node[DET], &p);
    RUN_UNTIL(s, s->plan_rx_count[GND] >= 1, 5000);
    CHECK(mesh_validate_plan(&s->node[GND], &s->plan_rx_last[GND], 0) == 0, "rejet par l'operateur");
    sim_run(s, 5000);
    CHECK(s->tx_frag_to_dropper == 0 && s->plan_rx_count[DRP] == 0 && s->drop_count == 0, "rien n'est envoye au largueur apres un rejet");
    CHECK(mesh_state(&s->node[GND]) == MESH_ST_IDLE, "sol revenu au repos");
    free(s);
}

static void test_busy_and_invalid(void)
{
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 9, 1);
    plan_t p = sample_plan(1), bad = sample_plan(2);
    CHECK(mesh_submit_plan(&s->node[DET], &p) == 0, "premier plan");
    CHECK(mesh_submit_plan(&s->node[DET], &bad) == -2, "second plan refuse tant que le premier est en cours");
    bad.items[2].kind = PLAN_WAYPOINT;
    sim_run(s, 5000);
    CHECK(mesh_submit_plan(&s->node[DET], &bad) == -1, "plan invalide refuse");
    free(s);
}

/* ---------------- mode automatique ---------------- */

static void test_auto_happy(void)
{
    g_mode = MESH_MODE_AUTO;
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 11, 1);
    plan_t p = sample_plan(1);
    sim_run(s, 100);
    CHECK(mesh_submit_plan(&s->node[DET], &p) == 0, "AUTO : soumission acceptee");
    RUN_UNTIL(s, s->drop_count >= 1, 5000);
    CHECK(s->drop_count == 1 && plans_equal(&s->drop_plan, &p), "AUTO : le largueur execute le plan du detecteur, sans intervention du sol");
    RUN_UNTIL(s, s->ev[GND][MESH_EV_AUTH_DELIVERED] >= 1, 3000);
    CHECK(s->plan_rx_count[GND] == 1 && plans_equal(&s->plan_rx_last[GND], &p), "AUTO : le sol voit le plan (ecoute seule)");
    CHECK(s->ev[GND][MESH_EV_AUTH_DELIVERED] == 1, "AUTO : le sol voit que le largage est autorise");
    CHECK(s->ev[DET][MESH_EV_PLAN_DELIVERED] == 1 && s->ev[DET][MESH_EV_AUTH_DELIVERED] == 1, "AUTO : le detecteur est informe");
    CHECK(mesh_validate_plan(&s->node[GND], &p, 1) == -4, "AUTO : le sol ne peut pas valider");
    CHECK(mesh_abort(&s->node[GND], 0xFFFF) == -4, "AUTO : le sol ne peut pas annuler");
    CHECK(mesh_state(&s->node[DRP]) == MESH_ST_AUTHORIZED, "AUTO : largueur autorise");
    g_mode = MESH_MODE_VALIDATED;
    free(s);
}

static void test_auto_lossy(void)
{
    g_mode = MESH_MODE_AUTO;
    int fails = 0, once = 0, seen = 0;
    for (uint32_t seed = 1; seed <= 30; seed++) {
        sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 25, seed, 1);
        plan_t p = sample_plan(1);
        mesh_submit_plan(&s->node[DET], &p);
        RUN_UNTIL(s, s->drop_count >= 1, 60000);
        if (s->drop_count < 1) fails++;
        else {
            sim_run(s, 15000);
            if (s->drop_count == 1 && s->plan_rx_count[DRP] == 1) once++;
            if (s->plan_rx_count[GND] <= 1) seen++;
        }
        free(s);
    }
    printf("  AUTO, pertes 25 %% : %d/30 reussis, %d sans doublon\n", 30 - fails, once);
    CHECK(fails == 0, "AUTO : parcours complet avec 25 % de pertes");
    CHECK(once == 30 - fails, "AUTO : jamais de double execution");
    CHECK(seen == 30 - fails, "AUTO : le sol n'est pas notifie en double");
    g_mode = MESH_MODE_VALIDATED;
}

static void test_auto_ground_cannot_influence(void)
{
    g_mode = MESH_MODE_AUTO;
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 12, 1);
    s->mutate = drop_auth;                       /* l'autorisation du detecteur n'arrive jamais */
    plan_t p = sample_plan(1);
    mesh_submit_plan(&s->node[DET], &p);
    RUN_UNTIL(s, s->plan_rx_count[DRP] >= 1, 5000);
    sim_run(s, 300);
    uint32_t nonce = 0;
    CHECK(sniff_nonce(s, 1, &nonce), "AUTO : nonce du largueur ecoute");

    /* Le sol connait la cle : il signe correctement, mais ce n'est pas sa place. */
    uint8_t h[8]; plan_hash(&p, h);
    lp_frame_t f; lp_init(&f, LP_T_AUTH, 0, LP_NODE_GROUND, LP_NODE_DROPPER);
    lp_auth_t a = { 1, 1, nonce, { 0 } }; mesh_auth_tag(KEY, 32, 1, 1, nonce, h, a.tag); lp_pack_auth(&f, &a);
    inject(s, LP_NODE_GROUND, DRP, &f);
    sim_run(s, 300);
    CHECK(s->drop_count == 0 && s->ev[DRP][MESH_EV_AUTHORIZED] == 0, "AUTO : autorisation venant du sol refusee, meme bien signee");
    CHECK(s->ev_arg[DRP][MESH_EV_AUTH_REJECTED] == 4, "AUTO : rejet pour mauvaise source");

    lp_frame_t ab; lp_init(&ab, LP_T_ABORT, 0, LP_NODE_GROUND, LP_NODE_BCAST);
    lp_abort_t ax = { 0xFFFF }; lp_pack_abort(&ab, &ax);
    inject(s, LP_NODE_GROUND, DRP, &ab);
    sim_run(s, 300);
    CHECK(s->ev[DRP][MESH_EV_ABORTED] == 0 && mesh_state(&s->node[DRP]) == MESH_ST_REVIEW, "AUTO : annulation venant du sol ignoree");

    lp_init(&ab, LP_T_ABORT, 0, LP_NODE_DETECTOR, LP_NODE_BCAST);
    lp_pack_abort(&ab, &ax);
    inject(s, LP_NODE_DETECTOR, DRP, &ab);
    sim_run(s, 300);
    CHECK(s->ev[DRP][MESH_EV_ABORTED] == 1 && mesh_state(&s->node[DRP]) == MESH_ST_IDLE, "AUTO : annulation du detecteur acceptee");
    g_mode = MESH_MODE_VALIDATED;
    free(s);
}

static void test_auto_forged_and_busy(void)
{
    g_mode = MESH_MODE_AUTO;
    sim_t *s = calloc(1, sizeof(*s)); sim_init(s, 0, 13, 1);
    /* faux plan injecte par le "sol" : ignore */
    plan_t evil = sample_plan(9);
    spoof_plan_to_dropper(s, &evil);
    sim_run(s, 500);
    CHECK(s->plan_rx_count[DRP] == 0, "AUTO : plan venant du sol ignore par le largueur");

    plan_t p = sample_plan(1);
    mesh_submit_plan(&s->node[DET], &p);
    RUN_UNTIL(s, s->drop_count >= 1, 5000);
    CHECK(s->drop_count == 1, "AUTO : premiere mission");

    plan_t q = sample_plan(2);
    q.items[2].lat_e7 += 1000;
    sim_run(s, 3000);
    CHECK(mesh_submit_plan(&s->node[DET], &q) == 0, "AUTO : second plan soumis pendant la mission");
    RUN_UNTIL(s, s->ev[DET][MESH_EV_PLAN_FAILED] >= 1, 30000);
    CHECK(s->ev[DET][MESH_EV_PLAN_FAILED] == 1 && s->plan_rx_count[DRP] == 1 && s->drop_count == 1, "AUTO : second plan ignore tant que la mission n'est pas terminee");

    mesh_mission_done(&s->node[DRP]);
    CHECK(mesh_state(&s->node[DRP]) == MESH_ST_IDLE, "AUTO : largueur libere");
    CHECK(mesh_submit_plan(&s->node[DET], &q) == 0, "AUTO : plan resoumis");
    RUN_UNTIL(s, s->drop_count >= 2, 8000);
    CHECK(s->drop_count == 2 && plans_equal(&s->drop_plan, &q), "AUTO : seconde mission executee apres liberation");
    g_mode = MESH_MODE_VALIDATED;
    free(s);
}

int main(void)
{
    test_happy_path();
    test_lossy();
    test_line_topology();
    test_forged_auth();
    test_replay();
    test_tampered_plan();
    test_no_auth_no_drop();
    test_operator_rejects();
    test_busy_and_invalid();
    test_auto_happy();
    test_auto_lossy();
    test_auto_ground_cannot_influence();
    test_auto_forged_and_busy();
    if (failures == 0) printf("Tests simulation reseau : OK.\n");
    else printf("%d echec(s).\n", failures);
    return failures ? 1 : 0;
}
