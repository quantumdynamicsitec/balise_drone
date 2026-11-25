#include "access.h"
#include <string.h>

int access_check_set(const char *key, int admin, int sealed) {
    static const char *const ADMIN_ONLY[] = {"wifi_channel", "tx_power_dbm", "period_ms", "distance_m"};
    static const char *const IDENT[] = {"fr_manufacturer", "fr_model", "fr_serial"};
    static const char *const USER[] = {"trigger", "takeoff_speed_ms", "takeoff_height_m", "landing_hold_s"};
    for (unsigned i = 0; i < sizeof ADMIN_ONLY / sizeof *ADMIN_ONLY; i++) if (!strcmp(key, ADMIN_ONLY[i])) return admin ? ACC_OK : ACC_NEED_ADMIN;
    for (unsigned i = 0; i < sizeof IDENT / sizeof *IDENT; i++) if (!strcmp(key, IDENT[i])) return (sealed && !admin) ? ACC_NEED_ADMIN : ACC_OK;
    for (unsigned i = 0; i < sizeof USER / sizeof *USER; i++) if (!strcmp(key, USER[i])) return ACC_OK;
    return ACC_UNKNOWN;                       /* rf_enabled et tout champ inconnu : jamais par set_config */
}

void journal_init(journal_t *j) { memset(j, 0, sizeof *j); }
void journal_add(journal_t *j, uint32_t t_ms, const char *key, int admin) {
    journal_entry_t *e = &j->e[j->total % JOURNAL_MAX];
    e->t_ms = t_ms; e->admin = admin ? 1 : 0;
    strncpy(e->key, key, sizeof e->key - 1); e->key[sizeof e->key - 1] = 0;
    j->total++;
}
int journal_count(const journal_t *j) { return j->total < JOURNAL_MAX ? (int)j->total : JOURNAL_MAX; }
const journal_entry_t *journal_get(const journal_t *j, int i) {
    if (i < 0 || i >= journal_count(j)) return 0;
    return &j->e[(j->total - 1 - (uint32_t)i) % JOURNAL_MAX];
}
int cfg_migration_needed(int stored, int current) { return stored == current ? 0 : (stored < current ? 1 : -1); }
