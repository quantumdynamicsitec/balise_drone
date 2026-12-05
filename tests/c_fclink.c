/* Banc de test du decodeur HEARTBEAT : lit des commandes sur l'entree standard.
 *   F <hex>            nouvelle analyse, octets envoyes un a un ; sortie : ok ... | rejected | none
 *   S <sysid>          fixe le systeme attendu (0 : tous) pour les analyses suivantes
 *   U <base_mode> <ms> met a jour l'etat avec un battement arme ou non
 *   Q <ms>             sortie : alive=<0|1> armed=<0|1>
 *   Z                  remet a zero l'analyseur et l'etat de position (lot 4)
 *   G <hex> <ms>       donne les octets a l'analyseur persistant, a l'instant ms (position et etat GPS)
 *   R <ms>             sortie : pos none | pos lat= lon= spd= crs= alt= rel= vz=                          */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../firmware/src/fc_link.h"

int main(void) {
    char line[1200];
    unsigned sys_exp = 0;
    fc_state_t st; fc_state_init(&st);
    fc_parser_t gp; fc_init(&gp, 0); fc_pos_state_t ps; fc_pos_init(&ps);
    while (fgets(line, sizeof line, stdin)) {
        if (line[0] == 'S') { sys_exp = (unsigned)atoi(line + 2); continue; }
        if (line[0] == 'U') {
            unsigned bm; long ms; fc_heartbeat_t h; memset(&h, 0, sizeof h);
            if (sscanf(line + 2, "%u %ld", &bm, &ms) == 2) { h.base_mode = (uint8_t)bm; fc_state_update(&st, &h, ms); }
            continue;
        }
        if (line[0] == 'Z') { fc_init(&gp, (uint8_t)sys_exp); fc_pos_init(&ps); continue; }
        if (line[0] == 'G') {
            char hex[1200]; long ms = 0;
            if (sscanf(line + 2, "%1199s %ld", hex, &ms) == 2) {
                fc_heartbeat_t hh; gp.sysid_expected = (uint8_t)sys_exp;
                for (const char *q = hex; q[0] && q[1]; q += 2) {
                    char b[3] = {q[0], q[1], 0};
                    fc_feed(&gp, (uint8_t)strtoul(b, NULL, 16), &hh);
                    fc_pos_update(&ps, &gp, ms);
                }
            }
            continue;
        }
        if (line[0] == 'R') {
            fc_fix_t f; long ms = atol(line + 2);
            if (fc_pos_get(&ps, ms, &f)) printf("pos lat=%.7f lon=%.7f spd=%.3f crs=%.2f alt=%.3f rel=%.3f vz=%.3f\n", f.lat, f.lon, f.speed_ms, f.course_deg, f.alt_msl_m, f.rel_alt_m, f.vz_up_ms);
            else printf("pos none\n");
            continue;
        }
        if (line[0] == 'Q') { long ms = atol(line + 2); printf("alive=%d armed=%d\n", fc_link_alive(&st, ms), fc_armed_now(&st, ms)); continue; }
        if (line[0] != 'F') continue;
        fc_parser_t p; fc_init(&p, (uint8_t)sys_exp);
        const char *s = line + 2; int result = 0; fc_heartbeat_t h; memset(&h, 0, sizeof h); int n_ok = 0;
        while (s[0] && s[1] && s[0] != '\n' && s[1] != '\n') {
            char b[3] = {s[0], s[1], 0}; s += 2;
            int r = fc_feed(&p, (uint8_t)strtoul(b, NULL, 16), &h);
            if (r == 1) { n_ok++; result = 1; } else if (r == -1 && result == 0) result = -1;
        }
        if (result == 1) printf("ok n=%d sys=%u comp=%u type=%u ap=%u base=%u status=%u custom=%lu armed=%d\n", n_ok, h.sysid, h.compid, h.type, h.autopilot,
                                h.base_mode, h.system_status, (unsigned long)h.custom_mode, fc_is_armed(&h));
        else if (result == -1) printf("rejected\n");
        else printf("none crc=%u dropped=%u\n", p.crc_errors, p.dropped);
    }
    return 0;
}
