#include "emit_gate.h"

void gate_init(gate_t *g) {
    g->rf_enabled = 0; g->sim_active = 0; g->gnss_valid = 0; g->last_heartbeat_ms = -1;
    g->emitted = g->blocked_rf = g->blocked_session = g->blocked_gnss = g->blocked_sim = 0;
}
void gate_heartbeat(gate_t *g, int64_t now_ms) { g->last_heartbeat_ms = now_ms; }
int gate_session_active(const gate_t *g, int64_t now_ms) {
    return g->last_heartbeat_ms >= 0 && now_ms - g->last_heartbeat_ms < (int64_t)GATE_SESSION_TIMEOUT_MS;
}
int gate_decide(gate_t *g, int want_emit, int64_t now_ms) {
    if (!want_emit) return 0;
    if (g->sim_active) { g->blocked_sim++; return 0; }
    if (!g->rf_enabled) { g->blocked_rf++; return 0; }
    if (gate_session_active(g, now_ms)) { g->blocked_session++; return 0; }
    if (!g->gnss_valid) { g->blocked_gnss++; return 0; }
    g->emitted++;
    return 1;
}
