#include <stdio.h>
#include <string.h>
#include "plan.h"
#include "relay_cache.h"

static int failures = 0;
#define CHECK(c, m) do { if (!(c)) { printf("ECHEC : %s (ligne %d)\n", m, __LINE__); failures++; } } while (0)

static plan_t sample(uint16_t id)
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

static void test_validate(void)
{
    plan_t p = sample(10);
    CHECK(plan_validate(&p) == 0, "plan valide");
    p.plan_id = 0; CHECK(plan_validate(&p) == -1, "id 0 refuse");
    p = sample(0xFFFF); CHECK(plan_validate(&p) == -1, "id 0xFFFF refuse");
    p = sample(10); p.n = 1; CHECK(plan_validate(&p) == -2, "un seul point refuse");
    p = sample(10); p.n = 13; CHECK(plan_validate(&p) == -2, "13 points refuse");
    p = sample(10); p.items[1].kind = 9; CHECK(plan_validate(&p) == -3, "genre inconnu");
    p = sample(10); p.items[1].kind = PLAN_RELEASE; CHECK(plan_validate(&p) == -4, "deux largages refuses");
    p = sample(10); p.items[4].kind = PLAN_WAYPOINT; CHECK(plan_validate(&p) == -4, "pas d'impact refuse");
    p = sample(10); p.items[0].lat_e7 = 910000000; CHECK(plan_validate(&p) == -5, "latitude hors limites");
}

static void test_hash(void)
{
    plan_t a = sample(10), b = sample(10), c = sample(10);
    uint8_t ha[8], hb[8], hc[8];
    plan_hash(&a, ha); plan_hash(&b, hb);
    CHECK(memcmp(ha, hb, 8) == 0, "meme plan, meme empreinte");
    c.items[2].lat_e7 += 1;   /* un seul bit de coordonnee different */
    plan_hash(&c, hc);
    CHECK(memcmp(ha, hc, 8) != 0, "un point modifie change l'empreinte");
    c = sample(11); plan_hash(&c, hc);
    CHECK(memcmp(ha, hc, 8) != 0, "autre identifiant, autre empreinte");
}

static void test_fragments(void)
{
    plan_t p = sample(42);
    CHECK(plan_frag_count(&p) == 3, "5 points = 3 fragments");
    plan_rx_t rx; plan_rx_reset(&rx);
    lp_frame_t f; uint8_t buf[LP_MAX_FRAME], order[3] = { 2, 0, 1 };
    int completed = 0;
    for (int k = 0; k < 3; k++) {
        lp_init(&f, 0, (uint8_t)k, 1, 3);
        plan_pack_frag(&f, &p, order[k]);
        size_t n = lp_encode(&f, buf, sizeof(buf));
        lp_frame_t g; CHECK(lp_decode(buf, n, &g) == LP_OK, "fragment decodable");
        int r = plan_rx_add(&rx, &g);
        CHECK(r >= 0, "fragment accepte");
        completed += (r == 1);
        if (k < 2) CHECK(!plan_rx_complete(&rx), "pas encore complet");
    }
    CHECK(completed == 1 && plan_rx_complete(&rx), "complete exactement une fois");
    CHECK(rx.plan.plan_id == 42 && rx.plan.n == 5 && memcmp(rx.plan.items, p.items, 5 * sizeof(plan_item_t)) == 0, "plan reconstitue identique");

    /* doublon apres completion : 0, toujours complet */
    lp_init(&f, 0, 9, 1, 3); plan_pack_frag(&f, &p, 1);
    CHECK(plan_rx_add(&rx, &f) == 0 && plan_rx_complete(&rx), "doublon ignore");

    /* nouveau plan : on repart de zero */
    plan_t q = sample(43);
    lp_init(&f, 0, 10, 1, 3); plan_pack_frag(&f, &q, 0);
    CHECK(plan_rx_add(&rx, &f) == 0 && !plan_rx_complete(&rx) && rx.plan.plan_id == 43, "nouveau plan remplace l'ancien");
    CHECK(plan_full_mask(3) == 0x7 && plan_full_mask(6) == 0x3F, "masque plein");
}

static void test_fragments_invalid(void)
{
    plan_t p = sample(42);
    plan_rx_t rx; plan_rx_reset(&rx);
    lp_frame_t f;
    lp_init(&f, 0, 0, 1, 3); plan_pack_frag(&f, &p, 0);

    lp_frame_t bad = f; bad.payload[2] = 7;                   CHECK(plan_rx_add(&rx, &bad) == -1, "idx hors limites");
    bad = f; bad.payload[3] = 2;                               CHECK(plan_rx_add(&rx, &bad) == -1, "total incoherent avec n");
    bad = f; bad.payload[4] = 13;                              CHECK(plan_rx_add(&rx, &bad) == -1, "n trop grand");
    bad = f; bad.len = 10;                                     CHECK(plan_rx_add(&rx, &bad) == -1, "longueur incoherente");
    bad = f; bad.type = LP_T_ACK;                              CHECK(plan_rx_add(&rx, &bad) == -1, "mauvais type");
    CHECK(plan_rx_add(&rx, &f) == 0, "fragment valide accepte apres les refus");
    bad = f; bad.payload[4] = 6; bad.payload[3] = 3; bad.len = 27;  /* meme id, n different */
    CHECK(plan_rx_add(&rx, &bad) == -1, "meme plan mais n different refuse");
}

static void test_relay_cache(void)
{
    relay_cache_t c; relay_cache_init(&c);
    CHECK(relay_cache_seen(&c, 1, 5, 1000) == 0, "premiere fois");
    CHECK(relay_cache_seen(&c, 1, 5, 1100) == 1, "deuxieme fois");
    CHECK(relay_cache_seen(&c, 2, 5, 1100) == 0, "autre source");
    CHECK(relay_cache_seen(&c, 1, 5, 1000 + RELAY_CACHE_TTL_MS + 1) == 0, "entree expiree : meme numero accepte de nouveau");
    for (int i = 0; i < RELAY_CACHE_SIZE; i++) relay_cache_seen(&c, 3, (uint8_t)i, 20000);
    CHECK(relay_cache_seen(&c, 2, 5, 20001) == 0, "entree ancienne oubliee apres 16 nouvelles");
}

int main(void)
{
    test_validate(); test_hash(); test_fragments(); test_fragments_invalid(); test_relay_cache();
    if (failures == 0) printf("Tests plan et relais : OK.\n");
    return failures ? 1 : 0;
}
