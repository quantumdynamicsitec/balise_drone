/* Banc de reference C : lit des commandes sur stdin, ecrit le resultat (hex) sur stdout.
 *  beacon <id> <lat> <lon> <alt> <h> <tlat> <tlon> <speed> <course> <seq> <ts_us> <mac hex 12>
 *  flight <t_ms> <lat> <lon> <speed> <height> <vz>    (instance unique, parametres par defaut)
 *  id <manuf> <model> <serial>
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "../firmware/src/fr_frame.h"
#include "../firmware/src/flight.h"
#include "../firmware/src/nmea.h"
#include "../firmware/src/emit_gate.h"
#include "../firmware/include/config_validate.h"
#include <math.h>
#include "../firmware/src/pbkdf2.h"
#include "../firmware/src/access.h"
#include "../firmware/src/ubx.h"
#include "../firmware/src/odid.h"

int main(void) {
    char cmd[16];
    gate_t gt; gate_init(&gt);
    flight_t fl; flight_init(&fl, 3000, 30.0, 3.0, 5.0, 1.0, 30);
    while (scanf("%15s", cmd) == 1) {
        if (!strcmp(cmd, "beacon")) {
            fr_state_t s; char mach[16]; unsigned seq; unsigned long long ts;
            if (scanf("%30s %lf %lf %d %d %lf %lf %d %d %u %llu %12s", s.id, &s.lat, &s.lon, &s.alt_m, &s.height_m,
                      &s.to_lat, &s.to_lon, &s.speed_ms, &s.course_deg, &seq, &ts, mach) != 12) return 2;
            uint8_t mac[6]; for (int i = 0; i < 6; i++) { unsigned v; sscanf(mach + 2 * i, "%2x", &v); mac[i] = (uint8_t)v; }
            uint8_t buf[FR_MAX_FRAME];
            int n = fr_build_beacon(buf, sizeof buf, mac, (uint16_t)seq, ts, &s);
            if (n < 0) { printf("ERR %d\n", n); continue; }
            for (int i = 0; i < n; i++) printf("%02x", buf[i]);
            printf("\n");
        } else if (!strcmp(cmd, "flight")) {
            long long t; double lat, lon, sp, h, vz;
            if (scanf("%lld %lf %lf %lf %lf %lf", &t, &lat, &lon, &sp, &h, &vz) != 6) return 2;
            printf("%d\n", flight_update(&fl, t, lat, lon, sp, h, vz));
        } else if (!strcmp(cmd, "nmea")) {
            char line[256]; nmea_t r;
            if (scanf(" %255[^\n]", line) != 1) return 2;
            if (nmea_parse(line, &r)) { printf("NONE\n"); continue; }
            printf("%c %d %d %d %d", r.type, r.quality, r.sats, r.fix, r.valid);
            double v[8] = {r.lat, r.lon, r.speed_ms, r.course, r.alt_msl, r.geoid, r.hdop, r.pdop};
            for (int i = 0; i < 8; i++) { if (isnan(v[i])) printf(" nan"); else printf(" %.9g", v[i]); }
            printf("\n");
        } else if (!strcmp(cmd, "cfg")) {
            char k[64], v[64];
            if (scanf("%63s %63s", k, v) != 2) return 2;
            printf("%d\n", cfg_validate_kv(k, v));
        } else if (!strcmp(cmd, "gate")) {   /* gate rf sim gnss hb(-1 si aucun) now want */
            int rf, sim, gnss, want; long long hb, now;
            if (scanf("%d %d %d %lld %lld %d", &rf, &sim, &gnss, &hb, &now, &want) != 6) return 2;
            gt.rf_enabled = rf; gt.sim_active = sim; gt.gnss_valid = gnss; gt.last_heartbeat_ms = hb;
            int r = gate_decide(&gt, want, now);
            printf("%d %u %u %u %u %u\n", r, gt.emitted, gt.blocked_rf, gt.blocked_session, gt.blocked_gnss, gt.blocked_sim);
        } else if (!strcmp(cmd, "pbkdf2")) {   /* pbkdf2 <pw hex> <salt hex> <iter> <dklen> */
            char pw[256], sl[256]; unsigned iter, dk;
            if (scanf("%255s %255s %u %u", pw, sl, &iter, &dk) != 4) return 2;
            uint8_t pb[128], sb[128], out[128]; size_t pn = strlen(pw) / 2, sn = strlen(sl) / 2;
            for (size_t i = 0; i < pn; i++) { unsigned v; sscanf(pw + 2 * i, "%2x", &v); pb[i] = (uint8_t)v; }
            for (size_t i = 0; i < sn; i++) { unsigned v; sscanf(sl + 2 * i, "%2x", &v); sb[i] = (uint8_t)v; }
            bal_pbkdf2_sha256(pb, pn, sb, sn, iter, out, dk);
            for (unsigned i = 0; i < dk; i++) printf("%02x", out[i]);
            printf("\n");
        } else if (!strcmp(cmd, "access")) {
            char k[64]; int adm, seal;
            if (scanf("%63s %d %d", k, &adm, &seal) != 3) return 2;
            printf("%d\n", access_check_set(k, adm, seal));
        } else if (!strcmp(cmd, "journal")) {   /* journal <n> : ajoute n entrees k0..k(n-1) puis affiche count et les 3 plus recentes */
            int n; if (scanf("%d", &n) != 1) return 2;
            journal_t j; journal_init(&j);
            for (int i = 0; i < n; i++) { char kk[24]; snprintf(kk, sizeof kk, "k%d", i); journal_add(&j, (uint32_t)(i * 10), kk, i & 1); }
            printf("%d", journal_count(&j));
            for (int i = 0; i < 3; i++) { const journal_entry_t *e = journal_get(&j, i); if (e) printf(" %s:%u:%d", e->key, e->t_ms, e->admin); else printf(" -"); }
            printf(" %d\n", journal_get(&j, journal_count(&j)) == 0);
        } else if (!strcmp(cmd, "ubx")) {      /* ubx <hex du flux> : un NAV-PVT decode par ligne */
            static char hex[20000];
            if (scanf("%19999s", hex) != 1) return 2;
            ubx_parser_t up; ubx_init(&up); ubx_pvt_t pv; int cnt = 0; size_t hn = strlen(hex) / 2;
            for (size_t i = 0; i < hn; i++) { unsigned v; sscanf(hex + 2 * i, "%2x", &v);
                if (ubx_feed(&up, (uint8_t)v, &pv)) { printf("%u %d %d %d %.7f %.7f %.3f %.3f %.3f %.3f %.5f\n", pv.itow_ms, pv.fix, pv.valid, pv.sats, pv.lat, pv.lon, pv.alt_ellipsoid_m, pv.alt_msl_m, pv.speed_ms, pv.vz_ms, pv.course); cnt++; } }
            printf("END %d\n", cnt);
        } else if (!strcmp(cmd, "odid")) {      /* odid <n> puis n paires cle valeur ; les chaines sont "s:" + hexadecimal */
            int n; if (scanf("%d", &n) != 1) return 2;
            odid_scene_t sc; odid_scene_init(&sc); int bad = 0;
            for (int i = 0; i < n; i++) {
                char key[40], val[700], dec[400]; if (scanf("%39s %699s", key, val) != 2) return 2;
                const char *v = val;
                if (odid_key_type(key) == 's') {
                    size_t hn = strlen(val) - 2;
                    if (strncmp(val, "s:", 2) || hn % 2 || hn / 2 >= sizeof dec) { bad = 1; continue; }
                    for (size_t j = 0; j < hn / 2; j++) { unsigned b; sscanf(val + 2 + 2 * j, "%2x", &b); dec[j] = (char)b; }
                    dec[hn / 2] = 0; v = dec;
                }
                if (odid_scene_set(&sc, key, v)) bad = 1;
            }
            uint8_t msgs[5][ODID_MSG_SIZE], pack[ODID_PACK_BUF], beacon[ODID_BEACON_MAX], bt[ODID_BT4_SIZE]; int pl, bl;
            if (bad || odid_build_all(&sc, msgs, pack, &pl, beacon, &bl, bt)) { printf("ERR\n"); continue; }
            for (int m = 0; m < 5; m++) { for (int i = 0; i < ODID_MSG_SIZE; i++) printf("%02x", msgs[m][i]); printf(" "); }
            for (int i = 0; i < pl; i++) printf("%02x", pack[i]);
            printf(" ");
            for (int i = 0; i < bl; i++) printf("%02x", beacon[i]);
            printf(" ");
            for (int i = 0; i < ODID_BT4_SIZE; i++) printf("%02x", bt[i]);
            printf("\n");
        } else if (!strcmp(cmd, "opack")) {      /* opack <n> <hex 25 octets> x n : message pack seul */
            int n; if (scanf("%d", &n) != 1 || n < 0 || n > 12) return 2;
            uint8_t ms[12][ODID_MSG_SIZE];
            for (int i = 0; i < n; i++) { char hx[80]; if (scanf("%79s", hx) != 1) return 2; for (int j = 0; j < ODID_MSG_SIZE; j++) { unsigned b; sscanf(hx + 2 * j, "%2x", &b); ms[i][j] = (uint8_t)b; } }
            uint8_t out[ODID_PACK_BUF]; int l = odid_enc_pack(out, sizeof out, (const uint8_t (*)[ODID_MSG_SIZE])ms, n);
            if (l < 0) printf("ERR\n"); else { for (int i = 0; i < l; i++) printf("%02x", out[i]); printf("\n"); }
        } else if (!strcmp(cmd, "opub")) {       /* opub <hex ou -> : format des 16 caracteres publics */
            char hex[200], dec[100]; if (scanf("%199s", hex) != 1) return 2;
            size_t hn = strcmp(hex, "-") ? strlen(hex) : 0;
            for (size_t j = 0; j < hn / 2 && j < 99; j++) { unsigned b; sscanf(hex + 2 * j, "%2x", &b); dec[j] = (char)b; }
            dec[hn / 2 < 99 ? hn / 2 : 99] = 0;
            printf("%d\n", odid_operator_public_valid(dec));
        } else if (!strcmp(cmd, "id")) {
            char a[64], b[64], c[64], out[FR_ID_LEN + 1];
            if (scanf("%63s %63s %63s", a, b, c) != 3) return 2;
            if (fr_build_id(out, a, b, c)) printf("ERR\n"); else printf("%s\n", out);
        }
    }
    return 0;
}
