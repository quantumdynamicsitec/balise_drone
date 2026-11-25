/* Fichier genere par tools/gen_config.py : ne pas modifier. */
#ifndef CONFIG_VALIDATE_H
#define CONFIG_VALIDATE_H
#include <stdlib.h>
#include <string.h>

static inline int cfg_alnum_up(const char *s, size_t lo, size_t hi) {
    size_t n = strlen(s);
    if (n < lo || n > hi) return 0;
    for (size_t i = 0; i < n; i++) if (!((s[i] >= 'A' && s[i] <= 'Z') || (s[i] >= '0' && s[i] <= '9'))) return 0;
    return 1;
}

static inline int cfg_parse_long(const char *s, long *out) {
    char *e; if (!*s) return 0; *out = strtol(s, &e, 10); return *e == 0;
}

/* 0 = valide, -1 = champ inconnu, -2 = valeur invalide. */
static inline int cfg_validate_kv(const char *k, const char *v) {
    long n;
    if (!strcmp(k, "rf_enabled")) {
        return (!strcmp(v, "true") || !strcmp(v, "false")) ? 0 : -2;
    }
    if (!strcmp(k, "fr_manufacturer")) {
        return cfg_alnum_up(v, 3, 3) ? 0 : -2;
    }
    if (!strcmp(k, "fr_model")) {
        return cfg_alnum_up(v, 3, 3) ? 0 : -2;
    }
    if (!strcmp(k, "fr_serial")) {
        return cfg_alnum_up(v, 1, 24) ? 0 : -2;
    }
    if (!strcmp(k, "wifi_channel")) {
        return (cfg_parse_long(v, &n) && n >= 1 && n <= 13) ? 0 : -2;
    }
    if (!strcmp(k, "tx_power_dbm")) {
        return (cfg_parse_long(v, &n) && n >= 2 && n <= 20) ? 0 : -2;
    }
    if (!strcmp(k, "trigger")) {
        return (!strcmp(v, "takeoff") || !strcmp(v, "fix")) ? 0 : -2;
    }
    if (!strcmp(k, "period_ms")) {
        return (cfg_parse_long(v, &n) && n >= 500 && n <= 3000) ? 0 : -2;
    }
    if (!strcmp(k, "distance_m")) {
        return (cfg_parse_long(v, &n) && n >= 5 && n <= 30) ? 0 : -2;
    }
    if (!strcmp(k, "takeoff_speed_ms")) {
        return (cfg_parse_long(v, &n) && n >= 1 && n <= 20) ? 0 : -2;
    }
    if (!strcmp(k, "takeoff_height_m")) {
        return (cfg_parse_long(v, &n) && n >= 1 && n <= 100) ? 0 : -2;
    }
    if (!strcmp(k, "landing_hold_s")) {
        return (cfg_parse_long(v, &n) && n >= 5 && n <= 300) ? 0 : -2;
    }
    return -1;
}

#endif
