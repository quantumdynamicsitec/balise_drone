/*
 * Banc d'essai : le serveur MAVLink relié à stdin/stdout, pour le piloter avec pymavlink
 * (voir test_mav_pymavlink.py). Les événements vers la logique du réseau sortent sur stderr.
 *   mav_stdio [--plan]     --plan : charge un plan d'exemple comme proposition en attente
 *   variable MAV_BUSY=1    : plan_from_gcs refuse (simule un réseau occupé)
 *   variable MAV_RO=1      : lecture seule (mode automatique)
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>
#include <unistd.h>
#include <sys/select.h>
#include "mav_server.h"

static uint32_t now_ms(void *c) { (void)c; struct timespec t; clock_gettime(CLOCK_MONOTONIC, &t); return (uint32_t)(t.tv_sec * 1000u + t.tv_nsec / 1000000u); }
static void out(void *c, const uint8_t *b, size_t n) { (void)c; fwrite(b, 1, n, stdout); fflush(stdout); }
static int busy = 0;

static int from_gcs(void *c, const plan_t *p)
{
    (void)c;
    fprintf(stderr, "PLAN_FROM_GCS %u %u", p->plan_id, p->n);
    for (uint8_t i = 0; i < p->n; i++) fprintf(stderr, " %u:%d:%d:%d", p->items[i].kind, p->items[i].lat_e7, p->items[i].lon_e7, p->items[i].alt_dm);
    fprintf(stderr, "\n");
    return busy ? 1 : 0;
}
static void rejected(void *c, uint16_t id) { (void)c; fprintf(stderr, "PLAN_REJECTED %u\n", id); }

int main(int argc, char **argv)
{
    busy = getenv("MAV_BUSY") != NULL;
    mav_server_io_t io = { out, now_ms, from_gcs, rejected, NULL };
    mav_server_t s;
    mav_server_init(&s, 3, 1, &io);
    if (getenv("MAV_RO")) mav_server_set_read_only(&s, 1);
    if (argc > 1 && !strcmp(argv[1], "--plan")) {
        plan_t p; memset(&p, 0, sizeof(p)); p.plan_id = 1; p.n = 5;
        p.items[0] = (plan_item_t){ PLAN_WAYPOINT, 488100000, 21100000, 800 };
        p.items[1] = (plan_item_t){ PLAN_WAYPOINT, 488120000, 21110000, 800 };
        p.items[2] = (plan_item_t){ PLAN_RELEASE,  488140000, 21120000, 300 };
        p.items[3] = (plan_item_t){ PLAN_WAYPOINT, 488160000, 21130000, 800 };
        p.items[4] = (plan_item_t){ PLAN_IMPACT,   488150000, 21125000, 0 };
        mav_server_set_plan(&s, &p);
    }
    for (;;) {
        fd_set fds; FD_ZERO(&fds); FD_SET(0, &fds);
        struct timeval tv = { 0, 5000 };
        if (select(1, &fds, NULL, NULL, &tv) > 0) {
            uint8_t buf[512]; ssize_t n = read(0, buf, sizeof(buf));
            if (n <= 0) break;
            mav_server_feed(&s, buf, (size_t)n);
        }
        mav_server_tick(&s);
    }
    return 0;
}
