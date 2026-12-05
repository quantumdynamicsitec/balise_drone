/*
 * Banc de simulation du pont TUNNEL : trois nœuds maillés (1 détecteur/SCOUT, 2 largueur/TANKER, 3 sol), chacun avec
 * son pont UART. Canal radio avec pertes et délai ; la liaison directe détecteur <-> largueur peut être coupée pour
 * forcer le passage par le relais de la station sol. Temps virtuel, 1 ms par pas. Header seul, inclus par les tests.
 */
#ifndef TUNNEL_SIM_H
#define TUNNEL_SIM_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "lora_proto.h"
#include "mesh_node.h"
#include "tunnel_bridge.h"

#if defined(__GNUC__)
#define SIM_UNUSED __attribute__((unused))
#else
#define SIM_UNUSED
#endif

#define SIM_Q 512
#define SIM_UART_BUF 16384

typedef struct { int used, to; uint32_t at; uint8_t b[LP_MAX_FRAME]; size_t len; } simair_t;
struct sim;
typedef struct { struct sim *s; int id; } simctx_t;

typedef struct sim {
    mesh_node_t mesh[4];
    tunnel_bridge_t br[4];
    simctx_t ctx[4];
    int present[4];
    uint8_t uart_out[4][SIM_UART_BUF];
    size_t uart_n[4];
    simair_t air[SIM_Q];
    uint32_t now, rng;
    int loss_pct, cut_direct;
    uint32_t frames_sent;
    uint8_t key[32];
} sim_t;

static uint32_t sim_rand(sim_t *s) { s->rng ^= s->rng << 13; s->rng ^= s->rng >> 17; s->rng ^= s->rng << 5; return s->rng; }

static int sim_tx(void *c, const lp_frame_t *f)
{
    simctx_t *x = (simctx_t *)c; sim_t *s = x->s;
    uint8_t b[LP_MAX_FRAME]; size_t n = lp_encode(f, b, sizeof(b));
    if (!n) return 0;
    s->frames_sent++;
    for (int j = 1; j <= 3; j++) {
        if (j == x->id || !s->present[j]) continue;
        if (s->cut_direct && ((x->id == 1 && j == 2) || (x->id == 2 && j == 1))) continue;
        if ((int)(sim_rand(s) % 100) < s->loss_pct) continue;
        for (int k = 0; k < SIM_Q; k++) if (!s->air[k].used) {
            s->air[k].used = 1; s->air[k].to = j; s->air[k].at = s->now + 5 + sim_rand(s) % 15;
            memcpy(s->air[k].b, b, n); s->air[k].len = n; break;
        }
    }
    return 1;
}
static uint32_t sim_now(void *c) { return ((simctx_t *)c)->s->now; }
static uint32_t sim_rnd(void *c) { return sim_rand(((simctx_t *)c)->s); }
static void sim_event(void *c, mesh_event_t e, uint8_t a, uint16_t p) { (void)c; (void)e; (void)a; (void)p; }
static void sim_datagram(void *c, uint8_t src, uint8_t dst, uint16_t pt, const uint8_t *d, uint8_t dl)
{
    simctx_t *x = (simctx_t *)c;
    tunnel_bridge_on_datagram(&x->s->br[x->id], src, dst, pt, d, dl);
}
static void sim_uart_write(void *c, const uint8_t *b, size_t n)
{
    simctx_t *x = (simctx_t *)c; sim_t *s = x->s;
    if (s->uart_n[x->id] + n <= SIM_UART_BUF) { memcpy(&s->uart_out[x->id][s->uart_n[x->id]], b, n); s->uart_n[x->id] += n; }
}

static void sim_init(sim_t *s, uint8_t mode, int with_ground, uint32_t seed)
{
    memset(s, 0, sizeof(*s));
    s->rng = seed ? seed : 1u;
    for (int i = 0; i < 32; i++) s->key[i] = (uint8_t)(i * 7 + 1);
    for (int i = 1; i <= 3; i++) {
        s->present[i] = (i != 3) || with_ground;
        s->ctx[i].s = s; s->ctx[i].id = i;
        mesh_io_t io = { sim_tx, sim_now, sim_rnd, sim_event, NULL, NULL, &s->ctx[i], sim_datagram };
        mesh_init(&s->mesh[i], (uint8_t)i, s->key, 32, &io);
        mesh_set_mode(&s->mesh[i], mode);
        tunnel_bridge_init(&s->br[i], &s->mesh[i], sim_uart_write, &s->ctx[i]);
    }
    s->br[3].forward_to_ground_uart = 1;
}

static void sim_step(sim_t *s)
{
    s->now++;
    for (int k = 0; k < SIM_Q; k++) {
        if (s->air[k].used && (int32_t)(s->now - s->air[k].at) >= 0) {
            lp_frame_t f;
            if (lp_decode(s->air[k].b, s->air[k].len, &f) == LP_OK) mesh_rx(&s->mesh[s->air[k].to], &f);
            s->air[k].used = 0;
        }
    }
    for (int i = 1; i <= 3; i++) {
        if (!s->present[i]) continue;
        mesh_tick(&s->mesh[i]);
        tunnel_bridge_tick(&s->br[i], s->now);
    }
}
SIM_UNUSED static void sim_run(sim_t *s, uint32_t ms) { while (ms--) sim_step(s); }
SIM_UNUSED static void sim_uart_feed(sim_t *s, int node, const uint8_t *b, size_t n)
{
    for (size_t i = 0; i < n; i++) tunnel_bridge_uart_byte(&s->br[node], b[i]);
}

/* Découpe ce qu'un nœud a écrit sur son UART en messages MAVLink v2 valides. Renvoie le nombre de messages. */
typedef struct { uint32_t msgid; uint8_t sysid, compid; uint8_t len; uint8_t payload[MAV_MAX_PAYLOAD]; } simmsg_t;
SIM_UNUSED static int sim_uart_msgs(sim_t *s, int node, simmsg_t *out, int cap)
{
    mav_parser_t p; mav_parser_init(&p); mav_msg_t m; int n = 0;
    for (size_t i = 0; i < s->uart_n[node]; i++)
        if (mav_parse_byte(&p, s->uart_out[node][i], &m) && n < cap) {
            out[n].msgid = m.msgid; out[n].sysid = m.sysid; out[n].compid = m.compid; out[n].len = m.len;
            memcpy(out[n].payload, m.payload, sizeof(m.payload)); n++;
        }
    return n;
}

#endif
