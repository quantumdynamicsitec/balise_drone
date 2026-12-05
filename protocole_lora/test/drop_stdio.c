/*
 * Banc d'essai du décodeur de DROP_PLAN et du client de mission, pour test_drop_repo.py.
 * Entrée : une ligne  <hex du DROP_PLAN> <now_us> <clock_ok> <rayon_zone_m> <lat_zone_e7> <lon_zone_e7> <dernier_id|-1>
 * Sortie : DECODE <code>, ACCEPT <code>, PLAN ... puis les trames MAVLink envoyées au contrôleur de vol, en hexadécimal,
 * après avoir répondu comme le ferait ArduPilot (REQUEST_INT pour chaque élément puis ACK accepté).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "drop_plan.h"
#include "mission_client.h"

static void wr(void *ctx, const uint8_t *b, size_t n)
{
    (void)ctx;
    printf("FRAME ");
    for (size_t i = 0; i < n; i++) printf("%02x", b[i]);
    printf("\n");
}

int main(void)
{
    char line[1024];
    if (!fgets(line, sizeof(line), stdin)) return 1;
    char hex[512]; unsigned long long now_us; int clock_ok; unsigned long radius; long lat, lon, last;
    if (sscanf(line, "%511s %llu %d %lu %ld %ld %ld", hex, &now_us, &clock_ok, &radius, &lat, &lon, &last) != 7) return 2;
    uint8_t raw[256]; size_t n = strlen(hex) / 2;
    for (size_t i = 0; i < n && i < sizeof(raw); i++) { unsigned v; sscanf(hex + 2 * i, "%2x", &v); raw[i] = (uint8_t)v; }

    drop_plan_t dp;
    int r = drop_plan_decode(raw, n, &dp);
    printf("DECODE %d\n", r);
    if (r) return 0;
    dp_limits_t lim; memset(&lim, 0, sizeof(lim));
    lim.zone_set = radius > 0; lim.zone_lat_e7 = (int32_t)lat; lim.zone_lon_e7 = (int32_t)lon; lim.zone_radius_m = (uint32_t)radius;
    lim.agl_max_cm = 3000;
    if (last >= 0) { lim.have_last = 1; lim.last_plan_id = (uint32_t)last; }
    r = drop_plan_accept(&dp, &lim, (uint8_t)clock_ok, now_us);
    printf("ACCEPT %d\n", r);
    if (r) return 0;
    plan_t p;
    r = drop_plan_to_plan(&dp, &p);
    printf("PLAN %d %u %u\n", r, (unsigned)p.plan_id, (unsigned)p.n);
    if (r) return 0;
    mission_client_t c;
    mc_init(&c, 2, 5, 1900, 1100, 0, wr, NULL);
    mc_start(&c, &p, 0);
    for (uint8_t i = 0; i < c.n; i++) {                       /* l'autopilote redemande chaque élément */
        mav_msg_t m; memset(&m, 0, sizeof(m));
        m.msgid = MAVMSG_MISSION_REQUEST_INT; m.sysid = 2; m.compid = 1; m.len = 5;
        mav_put16(m.payload, i); m.payload[2] = 191; m.payload[3] = 2;
        mc_on_msg(&c, &m, 10u + i);
    }
    mav_msg_t ack; memset(&ack, 0, sizeof(ack));
    ack.msgid = MAVMSG_MISSION_ACK; ack.sysid = 2; ack.compid = 1; ack.len = 3; ack.payload[2] = 0;
    mc_on_msg(&c, &ack, 100);
    printf("STATE %d ITEMS %u\n", (int)c.state, (unsigned)c.n);
    return 0;
}
