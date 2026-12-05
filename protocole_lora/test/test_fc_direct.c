/* Largueur sans calculateur (lot L5) : DROP_PLAN du SCOUT -> radio maillée simulée -> carte du drone 2 (fc_direct)
 * -> faux autopilote (protocole de mission MAVLink) -> PLAN_REPORT de retour au SCOUT. */
#include <assert.h>
#include "tunnel_sim.h"
#include "fc_direct.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("ECHEC ligne %d : %s\n", __LINE__, #c); g_fail++; } } while (0)

#define LAT0 488100000
#define LON0 21100000
#define UNIX0 1790000000000000ull

static uint16_t crc16(const uint8_t *d, size_t n)
{
    uint16_t crc = 0xFFFF;
    for (size_t i = 0; i < n; i++) { crc ^= (uint16_t)((uint16_t)d[i] << 8); for (int k = 0; k < 8; k++) crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1); }
    return crc;
}
static void p32(uint8_t *p, uint32_t v) { mav_put32(p, v); }
static void build_plan(uint8_t *d, uint32_t id, uint64_t t_us, uint16_t validite, uint8_t etat, uint16_t agl_cm, int32_t dlat)
{
    memset(d, 0, 114);
    p32(d, id); p32(d + 4, 3); p32(d + 8, (uint32_t)t_us); p32(d + 12, (uint32_t)(t_us >> 32));
    mav_put16(d + 16, validite); d[18] = etat; d[19] = 4;
    mav_put16(d + 20, 9550); mav_put16(d + 22, agl_cm); mav_put16(d + 24, 1500);
    p32(d + 32, (uint32_t)(LAT0 + 4000 + dlat)); p32(d + 36, (uint32_t)(LON0 + 3000));
    p32(d + 40, (uint32_t)(LAT0 + 3000 + dlat)); p32(d + 44, (uint32_t)(LON0 + 2000));
    for (int i = 0; i < 4; i++) { p32(d + 48 + 8 * i, (uint32_t)(LAT0 + 1000 * i + dlat)); p32(d + 52 + 8 * i, (uint32_t)(LON0 + 1000 * i)); }
    mav_put16(d + 112, crc16(d, 112));
}

static size_t mk_tunnel(uint8_t *out, uint8_t sysid, uint16_t pt, const uint8_t *data, size_t dlen)
{
    uint8_t pl[133]; memset(pl, 0, sizeof(pl));
    mav_put16(pl, pt); pl[4] = (uint8_t)dlen; memcpy(&pl[5], data, dlen);
    static uint8_t seq; return mav_encode(MAVMSG_TUNNEL, pl, 133, seq++, sysid, 191, out);
}

typedef struct { sim_t s; fc_direct_t fd; mav_parser_t par; size_t cursor; int count_seen, last_item, acks_sent, items_seen, mission_ok; int fc_alive, fc_accepts; } rig_t;

static void fc_send(rig_t *r, uint32_t id, const uint8_t *pl, uint8_t len)
{
    uint8_t out[MAV_MAX_FRAME]; static uint8_t seq;
    size_t n = mav_encode(id, pl, len, seq++, 2, 1, out);
    sim_uart_feed(&r->s, 2, out, n);
}
static void fc_system_time(rig_t *r)
{
    uint8_t pl[12] = { 0 };
    uint64_t u = UNIX0 + (uint64_t)r->s.now * 1000ull;
    mav_put32(pl, (uint32_t)u); mav_put32(pl + 4, (uint32_t)(u >> 32)); mav_put32(pl + 8, r->s.now);
    fc_send(r, MAVMSG_SYSTEM_TIME, pl, sizeof(pl));
}
/* le faux ArduPilot : lit ce que la carte écrit sur son UART et répond comme le protocole de mission */
static void fc_pump(rig_t *r)
{
    mav_msg_t m;
    while (r->cursor < r->s.uart_n[2]) {
        uint8_t c = r->s.uart_out[2][r->cursor++];
        if (!mav_parse_byte(&r->par, c, &m)) continue;
        uint8_t pl[5] = { 0 };
        if (m.msgid == MAVMSG_MISSION_COUNT) {
            r->count_seen++; r->items_seen = 0;
            if (r->fc_alive) { mav_put16(pl, 0); pl[2] = 191; pl[3] = 2; fc_send(r, MAVMSG_MISSION_REQUEST_INT, pl, 5); }
        } else if (m.msgid == MAVMSG_MISSION_ITEM_INT) {
            r->items_seen++;
            uint16_t seq = mav_get16(m.payload + 28), total = (uint16_t)(r->fd.mc.n);
            if (!r->fc_alive) continue;
            if (seq + 1 < total) { mav_put16(pl, (uint16_t)(seq + 1)); pl[2] = 191; pl[3] = 2; fc_send(r, MAVMSG_MISSION_REQUEST_INT, pl, 5); }
            else { uint8_t ack[4] = { 191, 2, (uint8_t)(r->fc_accepts ? 0 : 1), 0 }; fc_send(r, MAVMSG_MISSION_ACK, ack, 4); r->acks_sent++; r->mission_ok = r->fc_accepts; }
        }
    }
}
static void rig_run(rig_t *r, uint32_t ms)
{
    while (ms--) { sim_step(&r->s); fc_direct_tick(&r->fd, r->s.now); fc_pump(r); if (r->s.now % 1000 == 0) fc_system_time(r); }
}
static void rig_init(rig_t *r, int with_clock, uint32_t seed)
{
    memset(r, 0, sizeof(*r));
    sim_init(&r->s, MESH_MODE_AUTO, 1, seed);
    fc_direct_init(&r->fd, &r->s.br[2], 2, 5, 1900, 1100, 0);
    fc_direct_set_zone(&r->fd, LAT0, LON0, 300, 3000);
    mav_parser_init(&r->par);
    r->fc_alive = 1; r->fc_accepts = 1;
    (void)with_clock;
}
static void send_plan(rig_t *r, const uint8_t *plan)
{
    uint8_t f[MAV_MAX_FRAME]; size_t n = mk_tunnel(f, 1, TUN_DROP_PLAN, plan, 114);
    sim_uart_feed(&r->s, 1, f, n);
}
/* dernier PLAN_REPORT reçu sur l'UART du SCOUT : accepté, raison, CRC valide */
static int last_report(rig_t *r, int *accepted, int *reason)
{
    static simmsg_t m[64]; int n = sim_uart_msgs(&r->s, 1, m, 64), found = 0;
    for (int i = 0; i < n; i++) {
        if (m[i].msgid != MAVMSG_TUNNEL || mav_get16(m[i].payload) != TUN_PLAN_REPORT) continue;
        const uint8_t *d = &m[i].payload[5];
        if (m[i].payload[4] != 50 || crc16(d, 48) != mav_get16(d + 48)) continue;
        *accepted = d[16]; *reason = d[17]; found++;
    }
    return found;
}

int main(void)
{
    static rig_t r;
    uint8_t plan[114]; int acc = -1, rai = -1;

    /* 1. ordre valide : mission envoyée, acceptée, compte rendu accepté, aucun heartbeat ni TUNNEL vers l'autopilote */
    rig_init(&r, 1, 11);
    rig_run(&r, 4000);
    build_plan(plan, 7, UNIX0 + 4000ull * 1000ull, 30, DP_ETAT_ORDRE_AUTO, 2000, 0);
    r.s.uart_n[1] = 0; send_plan(&r, plan);
    rig_run(&r, 3000);
    CHECK(r.count_seen == 1);
    CHECK(r.fd.mc.state == MC_DONE && r.mission_ok);
    CHECK(r.fd.mc.n == 9);                                                     /* départ, 3 points, largage, servo, sortie, servo, RTL */
    CHECK(last_report(&r, &acc, &rai) == 1 && acc == 1 && rai == RP_ACCEPTE);
    { static simmsg_t m[128]; int n = sim_uart_msgs(&r.s, 2, m, 128); int bad = 0;
      for (int i = 0; i < n; i++) if (m[i].msgid == MAVMSG_HEARTBEAT || m[i].msgid == MAVMSG_TUNNEL) bad++;
      CHECK(bad == 0); }

    /* 2. réémission du même ordre : même réponse, mission non renvoyée */
    int c0 = r.count_seen; r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 2500);
    CHECK(r.count_seen == c0);
    CHECK(last_report(&r, &acc, &rai) >= 1 && acc == 1 && rai == RP_ACCEPTE);

    /* 3. ordre plus ancien (rejoué) refusé avec la raison REJOUE */
    build_plan(plan, 5, UNIX0 + 5000ull * 1000ull, 30, DP_ETAT_ORDRE_AUTO, 2000, 0);
    c0 = r.count_seen; r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 2500);
    CHECK(r.count_seen == c0);
    CHECK(last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_REJOUE);

    /* 4. ordre périmé */
    rig_init(&r, 1, 12); rig_run(&r, 4000);
    build_plan(plan, 8, UNIX0 + 100ull * 1000ull, 30, DP_ETAT_ORDRE_AUTO, 2000, 0);     /* calculé à t=0,1 s, valable 30 s, reçu à t=4 s... */
    rig_run(&r, 40000);                                                                   /* ...mais envoyé 44 s plus tard */
    r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 2500);
    CHECK(r.count_seen == 0 && last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_PERIME);

    /* 5. hors zone, trop haut */
    rig_init(&r, 1, 13); rig_run(&r, 4000);
    build_plan(plan, 9, UNIX0 + 4000ull * 1000ull, 30, DP_ETAT_ORDRE_AUTO, 2000, 40000);   /* environ 445 m au nord du centre : hors du rayon de 300 m */
    r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 2500);
    CHECK(r.count_seen == 0 && last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_PLAN_IMPOSSIBLE);
    rig_init(&r, 1, 14); rig_run(&r, 4000);
    build_plan(plan, 10, UNIX0 + 4000ull * 1000ull, 30, DP_ETAT_ORDRE_AUTO, 3100, 0);
    r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 2500);
    CHECK(r.count_seen == 0 && last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_PLAN_IMPOSSIBLE);

    /* 6. pas d'heure commune (l'autopilote n'envoie pas de temps UTC) : refus FUTUR */
    rig_init(&r, 0, 15);
    { uint32_t ms = 4000; while (ms--) { sim_step(&r.s); fc_direct_tick(&r.fd, r.s.now); fc_pump(&r); } }
    build_plan(plan, 11, UNIX0 + 4000ull * 1000ull, 30, DP_ETAT_ORDRE_AUTO, 2000, 0);
    r.s.uart_n[1] = 0; send_plan(&r, plan);
    { uint32_t ms = 2500; while (ms--) { sim_step(&r.s); fc_direct_tick(&r.fd, r.s.now); fc_pump(&r); } }
    CHECK(r.count_seen == 0 && last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_FUTUR);

    /* 7. l'autopilote ne répond pas : COUNT renvoyé 3 fois puis abandon, compte rendu négatif */
    rig_init(&r, 1, 16); r.fc_alive = 0; rig_run(&r, 4000);
    build_plan(plan, 12, UNIX0 + 4000ull * 1000ull, 60, DP_ETAT_ORDRE_AUTO, 2000, 0);
    r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 8000);
    CHECK(r.count_seen == 1 + MC_MAX_RETRIES);
    CHECK(r.fd.mc.state == MC_FAILED);
    CHECK(last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_PLAN_IMPOSSIBLE);

    /* 8. l'autopilote refuse la mission : compte rendu négatif */
    rig_init(&r, 1, 17); r.fc_accepts = 0; rig_run(&r, 4000);
    build_plan(plan, 13, UNIX0 + 4000ull * 1000ull, 60, DP_ETAT_ORDRE_AUTO, 2000, 0);
    r.s.uart_n[1] = 0; send_plan(&r, plan); rig_run(&r, 3000);
    CHECK(r.fd.mc.state == MC_FAILED && last_report(&r, &acc, &rai) >= 1 && acc == 0 && rai == RP_PLAN_IMPOSSIBLE);

    if (g_fail) { printf("test_fc_direct : %d ECHEC(S)\n", g_fail); return 1; }
    printf("test_fc_direct : OK\n");
    return 0;
}
