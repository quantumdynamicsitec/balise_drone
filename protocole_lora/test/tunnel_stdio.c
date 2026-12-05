/* Banc TUNNEL piloté par stdin/stdout (utilisé par test_tunnel_repo.py).
 * Usage : tunnel_stdio <mode 0|1> <sol 0|1> [graine]
 *   U <noeud> <hex>   octets écrits par le compagnon du nœud sur son UART
 *   T <ms>            avance le temps ; répond ensuite U <noeud> <hex> pour ce que les nœuds ont écrit sur leur UART
 *   L <pct>           pertes radio, en %      X <0|1>   coupe (1) ou rétablit (0) la liaison directe 1<->2
 *   ?                 statistiques : S <noeud> tx_ok tx_refused tx_busy rx_delivered rx_refused autres dernier_refus
 *   Q                 quitte
 * Chaque commande répond par une ligne "OK" en dernier. */
#include "tunnel_sim.h"

static int hexval(int c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10 : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; }

int main(int argc, char **argv)
{
    static sim_t s;
    int mode = argc > 1 ? atoi(argv[1]) : 1, ground = argc > 2 ? atoi(argv[2]) : 1;
    sim_init(&s, (uint8_t)mode, ground, argc > 3 ? (uint32_t)atoi(argv[3]) : 12345u);
    static char line[8192];
    while (fgets(line, sizeof(line), stdin)) {
        if (line[0] == 'Q') break;
        if (line[0] == 'U') {
            int node = 0, off = 0; sscanf(line + 1, " %d %n", &node, &off);
            static uint8_t buf[4096]; size_t n = 0; const char *h = line + 1 + off;
            while (hexval(h[0]) >= 0 && hexval(h[1]) >= 0 && n < sizeof(buf)) { buf[n++] = (uint8_t)(hexval(h[0]) * 16 + hexval(h[1])); h += 2; }
            if (node >= 1 && node <= 3) sim_uart_feed(&s, node, buf, n);
        } else if (line[0] == 'T') {
            sim_run(&s, (uint32_t)atoi(line + 1));
            for (int i = 1; i <= 3; i++) if (s.uart_n[i]) {
                printf("U %d ", i);
                for (size_t k = 0; k < s.uart_n[i]; k++) printf("%02x", s.uart_out[i][k]);
                printf("\n"); s.uart_n[i] = 0;
            }
        } else if (line[0] == 'L') s.loss_pct = atoi(line + 1);
        else if (line[0] == 'X') s.cut_direct = atoi(line + 1);
        else if (line[0] == '?') {
            for (int i = 1; i <= 3; i++) {
                const tunnel_stats_t *t = &s.br[i].st;
                printf("S %d %u %u %u %u %u %u %d\n", i, t->tx_ok, t->tx_refused, t->tx_radio_busy, t->rx_delivered, t->rx_refused, t->uart_other, t->last_refusal);
            }
        }
        printf("OK\n"); fflush(stdout);
    }
    return 0;
}
