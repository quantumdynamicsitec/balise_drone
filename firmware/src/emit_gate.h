/* Autorisation d'emission et compteurs d'inhibition (test T6). Aucune dependance materielle. */
#ifndef EMIT_GATE_H
#define EMIT_GATE_H
#include <stdint.h>
#define GATE_SESSION_TIMEOUT_MS 5000u

typedef struct {
    int rf_enabled, sim_active, gnss_valid;
    int64_t last_heartbeat_ms;                 /* -1 : aucune session */
    uint32_t emitted, blocked_rf, blocked_session, blocked_gnss, blocked_sim;
} gate_t;

void gate_init(gate_t *g);
void gate_heartbeat(gate_t *g, int64_t now_ms);
int gate_session_active(const gate_t *g, int64_t now_ms);
/* want_emit = la regle de cadence demande une trame. Retourne 1 si l'emission est autorisee. */
int gate_decide(gate_t *g, int want_emit, int64_t now_ms);
#endif
