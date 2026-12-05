/* Pont MAVLink TUNNEL : politique d'émission/réception, acheminement bout en bout sur le réseau maillé simulé,
 * pertes avec réémission applicative, relais par la station sol, heartbeat du pair. */
#include <assert.h>
#include "tunnel_sim.h"

static int g_fail;
#define CHECK(c) do { if (!(c)) { printf("ECHEC ligne %d : %s\n", __LINE__, #c); g_fail++; } } while (0)

/* trame MAVLink v2 TUNNEL comme l'écrit pymavlink : sysid d'émission, payload_type, données */
static size_t mk_tunnel(uint8_t *out, uint8_t sysid, uint16_t pt, const uint8_t *data, size_t dlen)
{
    uint8_t pl[133]; memset(pl, 0, sizeof(pl));
    mav_put16(pl, pt); pl[4] = (uint8_t)dlen; memcpy(&pl[5], data, dlen);
    static uint8_t seq; return mav_encode(MAVMSG_TUNNEL, pl, 133, seq++, sysid, 191, out);
}
static void make_plan(uint8_t *d, uint8_t etat) { memset(d, 0, 114); d[0] = 7; d[18] = etat; d[19] = 5; for (int i = 20; i < 112; i++) d[i] = (uint8_t)i; d[112] = 0x12; d[113] = 0x34; }
static void make_dec(uint8_t *d, uint8_t dec) { memset(d, 0, 19); d[0] = 7; d[16] = dec; }

static int count_tunnel(sim_t *s, int node, uint16_t pt, simmsg_t *last)
{
    static simmsg_t m[64]; int n = sim_uart_msgs(s, node, m, 64), c = 0;
    for (int i = 0; i < n; i++)
        if (m[i].msgid == MAVMSG_TUNNEL && mav_get16(m[i].payload) == pt) { c++; if (last) *last = m[i]; }
    return c;
}

static void test_contract_sizes(void)
{
    CHECK(tunnel_payload_size(TUN_FIRE_TARGET) == 34);
    CHECK(tunnel_payload_size(TUN_TARGET_ACK) == 10);
    CHECK(tunnel_payload_size(TUN_DROP_INTENT) == 26);
    CHECK(tunnel_payload_size(TUN_DROP_REPORT) == 26);
    CHECK(tunnel_payload_size(TUN_PLAN_REPORT) == 50);
    CHECK(tunnel_payload_size(TUN_DROP_PLAN) == 114);
    CHECK(tunnel_payload_size(TUN_PLAN_DECISION) == 19);
    CHECK(tunnel_payload_size(32772) == 0 && tunnel_payload_size(32773) == 0);   /* retirés, gelés */
    CHECK(tunnel_payload_size(0) == 0 && tunnel_payload_size(40000) == 0);
}

static void test_policy(void)
{
    uint8_t plan_o[114], plan_p[114], dec_v[19], dec_a[19], buf[114], dst = 0;
    make_plan(plan_o, 3); make_plan(plan_p, TUN_ETAT_PROPOSE); make_dec(dec_v, 1); make_dec(dec_a, 2);
    memset(buf, 0, sizeof(buf));

    /* émission */
    CHECK(tunnel_policy_tx(1, MESH_MODE_AUTO, TUN_DROP_PLAN, plan_o, 114, &dst) == 0 && dst == LP_NODE_DROPPER);
    CHECK(tunnel_policy_tx(1, MESH_MODE_VALIDATED, TUN_DROP_PLAN, plan_p, 114, &dst) == 0 && dst == LP_NODE_GROUND);
    CHECK(tunnel_policy_tx(2, MESH_MODE_AUTO, TUN_DROP_PLAN, plan_o, 114, &dst) == TUN_ERR_ROLE);   /* le cargo n'émet pas de plan */
    CHECK(tunnel_policy_tx(3, MESH_MODE_VALIDATED, TUN_DROP_PLAN, plan_o, 114, &dst) == TUN_ERR_ROLE);
    CHECK(tunnel_policy_tx(1, MESH_MODE_AUTO, TUN_DROP_PLAN, plan_o, 113, &dst) == TUN_ERR_SIZE);
    CHECK(tunnel_policy_tx(1, MESH_MODE_AUTO, 32772, buf, 19, &dst) == TUN_ERR_TYPE);
    CHECK(tunnel_policy_tx(1, MESH_MODE_AUTO, TUN_FIRE_TARGET, buf, 34, &dst) == 0 && dst == LP_NODE_DROPPER);
    CHECK(tunnel_policy_tx(2, MESH_MODE_AUTO, TUN_FIRE_TARGET, buf, 34, &dst) == TUN_ERR_ROLE);
    CHECK(tunnel_policy_tx(2, MESH_MODE_AUTO, TUN_DROP_REPORT, buf, 26, &dst) == 0 && dst == LP_NODE_DETECTOR);
    CHECK(tunnel_policy_tx(2, MESH_MODE_AUTO, TUN_PLAN_REPORT, buf, 50, &dst) == 0 && dst == LP_NODE_DETECTOR);
    CHECK(tunnel_policy_tx(1, MESH_MODE_AUTO, TUN_PLAN_REPORT, buf, 50, &dst) == 0 && dst == LP_NODE_GROUND);
    /* décisions : le sol ne peut rien en mode automatique ; le SCOUT ne relaie qu'une annulation */
    CHECK(tunnel_policy_tx(3, MESH_MODE_AUTO, TUN_PLAN_DECISION, dec_v, 19, &dst) == TUN_ERR_MODE);
    CHECK(tunnel_policy_tx(3, MESH_MODE_AUTO, TUN_PLAN_DECISION, dec_a, 19, &dst) == TUN_ERR_MODE);
    CHECK(tunnel_policy_tx(3, MESH_MODE_VALIDATED, TUN_PLAN_DECISION, dec_v, 19, &dst) == 0 && dst == LP_NODE_DETECTOR);
    CHECK(tunnel_policy_tx(1, MESH_MODE_VALIDATED, TUN_PLAN_DECISION, dec_a, 19, &dst) == 0 && dst == LP_NODE_DROPPER);
    CHECK(tunnel_policy_tx(1, MESH_MODE_VALIDATED, TUN_PLAN_DECISION, dec_v, 19, &dst) == TUN_ERR_DECISION);
    make_dec(buf, 9); CHECK(tunnel_policy_tx(3, MESH_MODE_VALIDATED, TUN_PLAN_DECISION, buf, 19, &dst) == TUN_ERR_DECISION);

    /* réception */
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 1, TUN_DROP_PLAN, plan_o, 114) == 0);
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 1, TUN_DROP_PLAN, plan_p, 114) == TUN_ERR_PROPOSAL);   /* proposition jamais exécutée */
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 3, TUN_DROP_PLAN, plan_o, 114) == TUN_ERR_SOURCE);     /* le TANKER n'écoute que le SCOUT */
    CHECK(tunnel_policy_rx(2, MESH_MODE_VALIDATED, 3, TUN_PLAN_DECISION, dec_a, 19) == TUN_ERR_SOURCE);
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 1, TUN_PLAN_DECISION, dec_a, 19) == 0);
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 1, TUN_PLAN_DECISION, dec_v, 19) == TUN_ERR_DECISION);
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 1, TUN_FIRE_TARGET, buf, 34) == 0);
    CHECK(tunnel_policy_rx(2, MESH_MODE_AUTO, 1, 32773, buf, 19) == TUN_ERR_TYPE);
    CHECK(tunnel_policy_rx(1, MESH_MODE_AUTO, 2, TUN_DROP_REPORT, buf, 26) == 0);
    CHECK(tunnel_policy_rx(1, MESH_MODE_AUTO, 2, TUN_DROP_PLAN, plan_o, 114) == TUN_ERR_ROLE);
    CHECK(tunnel_policy_rx(1, MESH_MODE_AUTO, 3, TUN_PLAN_DECISION, dec_v, 19) == TUN_ERR_MODE);
    CHECK(tunnel_policy_rx(1, MESH_MODE_VALIDATED, 3, TUN_PLAN_DECISION, dec_v, 19) == 0);
    CHECK(tunnel_policy_rx(1, MESH_MODE_VALIDATED, 3, TUN_DROP_REPORT, buf, 26) == TUN_ERR_SOURCE);
    CHECK(tunnel_policy_rx(1, MESH_MODE_VALIDATED, 2, TUN_PLAN_DECISION, dec_v, 19) == TUN_ERR_ROLE);
    CHECK(tunnel_policy_rx(3, MESH_MODE_AUTO, 1, TUN_DROP_PLAN, plan_o, 114) == 0);                  /* observation */
    CHECK(tunnel_policy_rx(3, MESH_MODE_AUTO, 2, TUN_DROP_PLAN, plan_o, 114) == TUN_ERR_ROLE);        /* un cargo n'a pas à émettre un plan */
}

static void test_end_to_end_ideal(void)
{
    static sim_t s; sim_init(&s, MESH_MODE_AUTO, 1, 7);
    uint8_t plan[114], frame[MAV_MAX_FRAME]; make_plan(plan, 3);
    sim_run(&s, 2500);                                       /* les liens montent */

    /* heartbeat du pair vers chaque compagnon, avec le sysid du pair */
    static simmsg_t m[64]; int n = sim_uart_msgs(&s, 1, m, 64), hb1 = 0, hb2 = 0;
    for (int i = 0; i < n; i++) if (m[i].msgid == MAVMSG_HEARTBEAT) { hb1++; CHECK(m[i].sysid == 2); }
    n = sim_uart_msgs(&s, 2, m, 64);
    for (int i = 0; i < n; i++) if (m[i].msgid == MAVMSG_HEARTBEAT) { hb2++; CHECK(m[i].sysid == 1); }
    CHECK(hb1 >= 1 && hb1 <= 3 && hb2 >= 1 && hb2 <= 3);
    s.uart_n[1] = s.uart_n[2] = s.uart_n[3] = 0;

    size_t fl = mk_tunnel(frame, 1, TUN_DROP_PLAN, plan, 114);
    sim_uart_feed(&s, 1, frame, fl);
    sim_run(&s, 300);
    simmsg_t got; memset(&got, 0, sizeof(got));
    CHECK(count_tunnel(&s, 2, TUN_DROP_PLAN, &got) == 1);
    CHECK(got.sysid == 1 && got.payload[4] == 114 && memcmp(&got.payload[5], plan, 114) == 0);
    CHECK(s.br[1].st.tx_ok == 1 && s.br[2].st.rx_delivered == 1);
    /* le sol l'a vu passer (copie d'affichage, sysid du SCOUT) mais n'a rien envoyé à personne */
    CHECK(count_tunnel(&s, 3, TUN_DROP_PLAN, &got) == 1 && got.sysid == 1);
    CHECK(s.br[3].st.tx_ok == 0);

    /* retour : compte rendu du cargo */
    uint8_t rep[50]; memset(rep, 0, 50); rep[0] = 7; rep[16] = 1;
    s.uart_n[1] = s.uart_n[2] = s.uart_n[3] = 0;
    fl = mk_tunnel(frame, 2, TUN_PLAN_REPORT, rep, 50);
    sim_uart_feed(&s, 2, frame, fl); sim_run(&s, 300);
    CHECK(count_tunnel(&s, 1, TUN_PLAN_REPORT, &got) == 1 && got.sysid == 2 && memcmp(&got.payload[5], rep, 50) == 0);
}

static void test_ground_cannot_act_in_auto(void)
{
    static sim_t s; sim_init(&s, MESH_MODE_AUTO, 1, 9);
    uint8_t dec[19], frame[MAV_MAX_FRAME]; make_dec(dec, 2);
    sim_run(&s, 2500); s.uart_n[1] = s.uart_n[2] = s.uart_n[3] = 0;
    size_t fl = mk_tunnel(frame, 255, TUN_PLAN_DECISION, dec, 19);
    sim_uart_feed(&s, 3, frame, fl); sim_run(&s, 300);
    CHECK(s.br[3].st.tx_refused == 1 && s.br[3].st.last_refusal == TUN_ERR_MODE);
    CHECK(count_tunnel(&s, 1, TUN_PLAN_DECISION, NULL) == 0 && count_tunnel(&s, 2, TUN_PLAN_DECISION, NULL) == 0);

    /* même résultat si un faux émetteur radio se fait passer pour la station sol : le détecteur refuse en mode AUTO */
    uint8_t d2[19]; make_dec(d2, 1);
    CHECK(mesh_send_datagram(&s.mesh[3], LP_NODE_DETECTOR, TUN_PLAN_DECISION, d2, 19) == 0);   /* contourne le pont du sol */
    sim_run(&s, 300);
    CHECK(count_tunnel(&s, 1, TUN_PLAN_DECISION, NULL) == 0 && s.br[1].st.rx_refused == 1 && s.br[1].st.last_refusal == TUN_ERR_MODE);

    /* un datagramme dont le payload_type est retiré n'arrive jamais au compagnon */
    uint8_t junk[19]; memset(junk, 0, 19);
    CHECK(mesh_send_datagram(&s.mesh[1], LP_NODE_DROPPER, 32772, junk, 19) == 0);
    sim_run(&s, 300);
    CHECK(count_tunnel(&s, 2, 32772, NULL) == 0 && s.br[2].st.rx_refused == 1);
}

static void test_validated_decision_path(void)
{
    static sim_t s; sim_init(&s, MESH_MODE_VALIDATED, 1, 11);
    uint8_t dec[19], frame[MAV_MAX_FRAME]; make_dec(dec, 1);
    sim_run(&s, 2500); s.uart_n[1] = s.uart_n[2] = s.uart_n[3] = 0;
    size_t fl = mk_tunnel(frame, 255, TUN_PLAN_DECISION, dec, 19);
    sim_uart_feed(&s, 3, frame, fl); sim_run(&s, 300);
    simmsg_t got;
    CHECK(count_tunnel(&s, 1, TUN_PLAN_DECISION, &got) == 1 && got.sysid == 255 && memcmp(&got.payload[5], dec, 19) == 0);
    CHECK(count_tunnel(&s, 2, TUN_PLAN_DECISION, NULL) == 0);    /* le cargo ne reçoit jamais un "valider" */
    /* proposition du SCOUT : part au sol, pas au cargo */
    uint8_t plan[114]; make_plan(plan, TUN_ETAT_PROPOSE); s.uart_n[1] = s.uart_n[2] = s.uart_n[3] = 0;
    fl = mk_tunnel(frame, 1, TUN_DROP_PLAN, plan, 114);
    sim_uart_feed(&s, 1, frame, fl); sim_run(&s, 300);
    CHECK(count_tunnel(&s, 2, TUN_DROP_PLAN, NULL) == 0);
}

static void test_uart_garbage_and_limits(void)
{
    static sim_t s; sim_init(&s, MESH_MODE_AUTO, 0, 13);
    uint8_t frame[MAV_MAX_FRAME], plan[114]; make_plan(plan, 3);
    sim_run(&s, 2500);
    /* un HEARTBEAT du compagnon : ignoré, compté */
    uint8_t hb[9] = { 0 }; size_t fl = mav_encode(MAVMSG_HEARTBEAT, hb, 9, 0, 1, 191, frame);
    sim_uart_feed(&s, 1, frame, fl);
    CHECK(s.br[1].st.uart_other == 1 && s.br[1].st.tx_ok == 0);
    /* payload_length > 128 */
    uint8_t pl[133]; memset(pl, 0, 133); mav_put16(pl, TUN_DROP_PLAN); pl[4] = 200;
    fl = mav_encode(MAVMSG_TUNNEL, pl, 133, 0, 1, 191, frame); sim_uart_feed(&s, 1, frame, fl);
    CHECK(s.br[1].st.tx_refused == 1);
    /* octets de bruit puis trame valide : la trame passe */
    for (int i = 0; i < 300; i++) tunnel_bridge_uart_byte(&s.br[1], (uint8_t)(i * 31));
    fl = mk_tunnel(frame, 1, TUN_DROP_PLAN, plan, 114); sim_uart_feed(&s, 1, frame, fl);
    sim_run(&s, 300);
    CHECK(count_tunnel(&s, 2, TUN_DROP_PLAN, NULL) == 1);
    /* trame corrompue (un bit) : rejetée par le CRC MAVLink, rien ne part */
    s.uart_n[2] = 0; fl = mk_tunnel(frame, 1, TUN_DROP_PLAN, plan, 114); frame[40] ^= 0x04;
    uint32_t before = s.br[1].st.tx_ok; sim_uart_feed(&s, 1, frame, fl); sim_run(&s, 300);
    CHECK(s.br[1].st.tx_ok == before && count_tunnel(&s, 2, TUN_DROP_PLAN, NULL) == 0);
    /* taille d'une trame TUNNEL écrite vers le compagnon : 10 + 133 + 2 */
    fl = mk_tunnel(frame, 1, TUN_DROP_PLAN, plan, 114); sim_uart_feed(&s, 1, frame, fl); sim_run(&s, 300);
    CHECK(fl == 145);
}

static void test_link_loss_ends_heartbeat(void)
{
    static sim_t s; sim_init(&s, MESH_MODE_AUTO, 0, 17);
    sim_run(&s, 3000);
    static simmsg_t m[64]; s.uart_n[2] = 0; sim_run(&s, 2000);
    int n = sim_uart_msgs(&s, 2, m, 64); CHECK(n >= 1);
    s.present[1] = 0;                                      /* le SCOUT disparaît (hors de portée, panne) */
    sim_run(&s, 6000); s.uart_n[2] = 0; sim_run(&s, 3000);
    CHECK(sim_uart_msgs(&s, 2, m, 64) == 0);               /* plus de heartbeat : le compagnon voit la coupure */
    s.present[1] = 1; s.mesh[1].hb_seen[2] = 0;
    sim_run(&s, 3000);
    CHECK(sim_uart_msgs(&s, 2, m, 64) >= 1);               /* il revient avec le lien */
}

/* Perte radio : l'application réémet toutes les 2 s, 10 fois au plus (docs/07 du dépôt) ; avec 30 % de pertes par saut
   et 100 graines, l'ordre doit toujours finir par arriver. Deuxième série : liaison directe coupée, relais par le sol. */
static int deliver_with_retries(uint32_t seed, int loss, int cut, int *tries_out)
{
    static sim_t s; sim_init(&s, MESH_MODE_AUTO, 1, seed);
    s.loss_pct = loss; s.cut_direct = cut;
    uint8_t plan[114], frame[MAV_MAX_FRAME]; make_plan(plan, 3);
    sim_run(&s, 4000);
    for (int t = 1; t <= 10; t++) {
        size_t fl = mk_tunnel(frame, 1, TUN_DROP_PLAN, plan, 114);
        sim_uart_feed(&s, 1, frame, fl);
        sim_run(&s, 2000);
        if (count_tunnel(&s, 2, TUN_DROP_PLAN, NULL) > 0) { *tries_out = t; return 1; }
    }
    *tries_out = 10; return 0;
}

static void test_loss_and_relay(void)
{
    int ok = 0, tot_tries = 0, worst = 0;
    for (uint32_t seed = 1; seed <= 100; seed++) { int t; ok += deliver_with_retries(seed, 30, 0, &t); tot_tries += t; if (t > worst) worst = t; }
    printf("  30 %% de pertes par saut : %d/100 ordres livrés, %.2f envois en moyenne, au pire %d\n", ok, tot_tries / 100.0, worst);
    CHECK(ok == 100);
    ok = 0; tot_tries = 0; worst = 0;
    for (uint32_t seed = 1; seed <= 100; seed++) { int t; ok += deliver_with_retries(seed, 30, 1, &t); tot_tries += t; if (t > worst) worst = t; }
    printf("  liaison directe coupée, 30 %% de pertes, relais par le sol : %d/100 livrés, %.2f envois en moyenne, au pire %d\n", ok, tot_tries / 100.0, worst);
    CHECK(ok == 100);
}

int main(void)
{
    test_contract_sizes();
    test_policy();
    test_end_to_end_ideal();
    test_ground_cannot_act_in_auto();
    test_validated_decision_path();
    test_uart_garbage_and_limits();
    test_link_loss_ends_heartbeat();
    test_loss_and_relay();
    if (g_fail) { printf("test_tunnel : %d ECHEC(S)\n", g_fail); return 1; }
    printf("test_tunnel : OK\n");
    return 0;
}
