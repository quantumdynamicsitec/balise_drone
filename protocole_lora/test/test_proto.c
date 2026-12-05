/* Tests de la bibliothèque de trame. Compilation : voir test/run_tests.sh */
#include <stdio.h>
#include <string.h>
#include "lora_proto.h"

static int failures = 0;
#define CHECK(cond, msg) do { if (!(cond)) { printf("ECHEC : %s (ligne %d)\n", msg, __LINE__); failures++; } } while (0)

static void test_crc_vector(void)
{
    /* Valeur de référence publiée pour CRC-16/CCITT-FALSE sur "123456789" */
    CHECK(lp_crc16((const uint8_t *)"123456789", 9) == 0x29B1, "vecteur CRC");
}

static void test_alert_roundtrip(void)
{
    lp_alert_t a = { 4242, 488160000, 21200000, 1250, 87, 2, 1788000000u, 40 };
    lp_frame_t f; lp_init(&f, LP_T_ALERT, 7, LP_NODE_DETECTOR, LP_NODE_DROPPER);
    lp_pack_alert(&f, &a);
    uint8_t buf[LP_MAX_FRAME];
    size_t n = lp_encode(&f, buf, sizeof(buf));
    CHECK(n == 26, "longueur d'une trame ALERT = 26 octets");

    lp_frame_t g; CHECK(lp_decode(buf, n, &g) == LP_OK, "decode ALERT");
    CHECK(g.type == LP_T_ALERT && g.seq == 7 && g.src == LP_NODE_DETECTOR && g.dst == LP_NODE_DROPPER, "en-tete");
    lp_alert_t b; CHECK(lp_unpack_alert(&g, &b) == 0, "unpack ALERT");
    CHECK(memcmp(&a, &b, sizeof(a)) == 0 || (a.alert_id == b.alert_id && a.lat_e7 == b.lat_e7 &&
          a.lon_e7 == b.lon_e7 && a.alt_dm == b.alt_dm && a.confidence == b.confidence &&
          a.klass == b.klass && a.timestamp_s == b.timestamp_s && a.err_radius_m == b.err_radius_m), "champs ALERT identiques");
}

static void test_negative_values(void)
{
    /* Hémisphère sud / ouest, altitude sous le niveau de la mer */
    lp_alert_t a = { 1, -338688000, -581000000, -120, 100, 0, 0, 255 };
    lp_frame_t f; lp_init(&f, LP_T_ALERT, 0, 1, 2); lp_pack_alert(&f, &a);
    uint8_t buf[LP_MAX_FRAME]; size_t n = lp_encode(&f, buf, sizeof(buf));
    lp_frame_t g; lp_alert_t b;
    CHECK(lp_decode(buf, n, &g) == LP_OK && lp_unpack_alert(&g, &b) == 0, "decode valeurs negatives");
    CHECK(b.lat_e7 == a.lat_e7 && b.lon_e7 == a.lon_e7 && b.alt_dm == a.alt_dm, "signes conserves");
}

static void test_other_types(void)
{
    uint8_t buf[LP_MAX_FRAME]; lp_frame_t f, g; size_t n;

    lp_heartbeat_t h = { 2, 76 }, h2;
    lp_init(&f, LP_T_HEARTBEAT, 200, 2, 15); lp_pack_heartbeat(&f, &h);
    n = lp_encode(&f, buf, sizeof(buf));
    CHECK(n == 9, "HEARTBEAT = 9 octets");
    CHECK(lp_decode(buf, n, &g) == LP_OK && lp_unpack_heartbeat(&g, &h2) == 0 && h2.state == 2 && h2.battery_pct == 76, "heartbeat");

    lp_ack_t k = { 7, LP_T_ALERT, 4242 }, k2;
    lp_init(&f, LP_T_ACK, 1, 2, 1); lp_pack_ack(&f, &k);
    n = lp_encode(&f, buf, sizeof(buf));
    CHECK(lp_decode(buf, n, &g) == LP_OK && lp_unpack_ack(&g, &k2) == 0 &&
          k2.acked_seq == 7 && k2.acked_type == LP_T_ALERT && k2.alert_id == 4242, "ack");

    lp_auth_t u = { 4242, 1, 0xDEADBEEFu, { 1, 2, 3, 4, 5, 6, 7, 8 } }, u2;
    lp_init(&f, LP_T_AUTH, 5, 3, 2); lp_pack_auth(&f, &u);
    n = lp_encode(&f, buf, sizeof(buf));
    CHECK(n == 22, "AUTH = 22 octets");
    CHECK(lp_decode(buf, n, &g) == LP_OK && lp_unpack_auth(&g, &u2) == 0 && u2.plan_id == 4242 && u2.authorize == 1 &&
          u2.nonce == 0xDEADBEEFu && memcmp(u.tag, u2.tag, 8) == 0, "auth");

    lp_plan_ack_t pa = { 77, 0x0035, 0x01020304u }, pa2;
    lp_init(&f, LP_T_PLAN_ACK, 6, 2, 3); lp_pack_plan_ack(&f, &pa);
    n = lp_encode(&f, buf, sizeof(buf));
    CHECK(n == 15, "PLAN_ACK = 15 octets");
    CHECK(lp_decode(buf, n, &g) == LP_OK && lp_unpack_plan_ack(&g, &pa2) == 0 &&
          pa2.plan_id == 77 && pa2.mask == 0x0035 && pa2.nonce == 0x01020304u, "plan_ack");

    lp_abort_t x = { 0xFFFF }, x2;
    lp_init(&f, LP_T_ABORT, 9, 3, 15); lp_pack_abort(&f, &x);
    n = lp_encode(&f, buf, sizeof(buf));
    CHECK(lp_decode(buf, n, &g) == LP_OK && lp_unpack_abort(&g, &x2) == 0 && x2.alert_id == 0xFFFF, "abort");
}

static void test_corruption_detected(void)
{
    /* Inverser chaque bit de chaque octet : la trame ne doit jamais être acceptée telle quelle
       avec un contenu différent. Tout bit inversé doit produire une erreur. */
    lp_alert_t a = { 99, 488160000, 21200000, 300, 50, 1, 123456u, 10 };
    lp_frame_t f; lp_init(&f, LP_T_ALERT, 3, 1, 2); lp_pack_alert(&f, &a);
    uint8_t buf[LP_MAX_FRAME]; size_t n = lp_encode(&f, buf, sizeof(buf));
    int undetected = 0;
    for (size_t i = 0; i < n; i++) {
        for (int bit = 0; bit < 8; bit++) {
            uint8_t copy[LP_MAX_FRAME]; memcpy(copy, buf, n);
            copy[i] ^= (uint8_t)(1u << bit);
            lp_frame_t g;
            if (lp_decode(copy, n, &g) == LP_OK) undetected++;
        }
    }
    CHECK(undetected == 0, "toute inversion d'un seul bit est detectee");
}

static void test_malformed(void)
{
    uint8_t buf[LP_MAX_FRAME]; lp_frame_t f, g;
    lp_init(&f, LP_T_HEARTBEAT, 0, 1, 2); lp_heartbeat_t h = { 0, 0 }; lp_pack_heartbeat(&f, &h);
    size_t n = lp_encode(&f, buf, sizeof(buf));

    CHECK(lp_decode(buf, 3, &g) == LP_ERR_SHORT, "trame trop courte");
    CHECK(lp_decode(buf, n - 1, &g) == LP_ERR_SHORT, "trame tronquee");

    uint8_t bad[LP_MAX_FRAME]; memcpy(bad, buf, n);
    bad[0] = 0x5A; CHECK(lp_decode(bad, n, &g) == LP_ERR_SYNC, "mauvais sync");

    memcpy(bad, buf, n); bad[1] = (uint8_t)((2u << 4) | LP_T_HEARTBEAT);
    CHECK(lp_decode(bad, n, &g) == LP_ERR_VERSION, "mauvaise version");

    memcpy(bad, buf, n); bad[4] = (uint8_t)(LP_MAX_PAYLOAD + 1);
    CHECK(lp_decode(bad, n, &g) == LP_ERR_LEN, "LEN trop grand");

    uint8_t small[4];
    CHECK(lp_encode(&f, small, sizeof(small)) == 0, "buffer de sortie trop petit");

    lp_frame_t big; lp_init(&big, LP_T_ALERT, 0, 1, 2); big.len = LP_MAX_PAYLOAD + 1;
    CHECK(lp_encode(&big, buf, sizeof(buf)) == 0, "len > max refuse a l'encodage");

    /* unpack avec une mauvaise longueur */
    lp_frame_t w; lp_init(&w, LP_T_ALERT, 0, 1, 2); w.len = 5;
    lp_alert_t a; CHECK(lp_unpack_alert(&w, &a) == -1, "unpack ALERT avec len incorrect");
}

int main(void)
{
    test_crc_vector();
    test_alert_roundtrip();
    test_negative_values();
    test_other_types();
    test_corruption_detected();
    test_malformed();
    if (failures == 0) printf("Tous les tests passent.\n");
    else printf("%d echec(s).\n", failures);
    return failures ? 1 : 0;
}
