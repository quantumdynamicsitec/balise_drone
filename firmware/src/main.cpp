// Micrologiciel de la balise (lot 1) pour ESP32 : GNSS NMEA, regle 3 s / 30 m, emission reglementaire GATEE.
// Securite : l'emission ne part que si rf_enabled est vrai (faux par defaut, NVS), hors session de configuration
// et hors simulation. rf_enabled ne se change que par la commande enable_rf avec confirmation explicite.
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_wifi.h>
#include <esp_timer.h>
#include "config_gen.h"
#include "config_validate.h"
extern "C" {
#include "fr_frame.h"
#include "flight.h"
#include "nmea.h"
#include "emit_gate.h"
#include "pbkdf2.h"
#include "access.h"
#include "ubx.h"
#include "odid.h"
#include "fc_link.h"
}

static const char *FW_VERSION = "0.4";
static const int GNSS_RX = 16, GNSS_TX = 17, LED_PIN = 2;
static Preferences prefs;
static gate_t gate;
static flight_t fl;
static HardwareSerial GnssSerial(2);

#ifdef FC_LINK
// Lot 3 (option, -DFC_LINK) : ecoute du HEARTBEAT MAVLink du controleur de vol, en RECEPTION SEULE. L'etat « arme » n'est
// qu'une information de diagnostic (status) : il ne change AUCUNE decision d'emission, qui reste fondee sur le GNSS (decollage
// a l'arrete du 27/12/2019) et sur rf_enabled. TX1 est affecte a un GPIO libre non cable ; jamais GPIO9/10 (memoire flash).
static const int FC_RX = 25, FC_TX_UNUSED = 26;
static HardwareSerial FcSerial(1);
static fc_parser_t fcp;
static fc_state_t fcs;
static fc_pos_state_t fps;
static bool pos_from_fc = false;   // lot 4 : la position utilisee vient du controleur de vol (GNSS propre absent ou sans fix)
static void fc_poll(int64_t now) {
    while (FcSerial.available()) {
        fc_heartbeat_t h;
        if (fc_feed(&fcp, (uint8_t)FcSerial.read(), &h) == 1) fc_state_update(&fcs, &h, now);
        fc_pos_update(&fps, &fcp, now);
    }
}
static String fc_json(int64_t now) {
    char b[96]; snprintf(b, sizeof b, ",\"fc_link\":%s,\"fc_armed\":%s,\"fc_pos\":%s", fc_link_alive(&fcs, now) ? "true" : "false", fc_armed_now(&fcs, now) ? "true" : "false", pos_from_fc ? "true" : "false");
    return String(b);
}
#else
static String fc_json(int64_t) { return String(); }
#endif

struct Cfg {
    bool rf_enabled; String manuf, model, serial; int channel, tx_dbm, period_ms, distance_m, to_speed, to_height, land_hold; String trigger;
} cfg;

static journal_t journal;
static bool admin_level = false, sealed = false, have_pw = false;
static int64_t admin_since = 0;
static uint8_t pw_salt[16], pw_hash[32];
static const uint32_t PBKDF2_ITER = 10000;
static uint32_t radio_test_until = 0, sim_until = 0, seq = 0;
static bool wifi_ready = false, flying = false, have_fix = false;
// Etat de navigation (reel ou simule)
static double lat = 0, lon = 0, speed = 0, course = 0, alt_msl = 0, geoid = 0, ground_alt = NAN, to_lat = 0, to_lon = 0, last_alt = NAN;
static int64_t last_alt_t = 0; static double vz = 0;
static int64_t own_fix_ms = -100000;               // dernier fix du GNSS propre de la balise
static char fr_id[FR_ID_LEN + 1];

// ---- JSON plat minimal ----
static bool jstr(const String &l, const char *key, String &out) {
    String k = String("\"") + key + "\""; int i = l.indexOf(k); if (i < 0) return false;
    i = l.indexOf(':', i); if (i < 0) return false; i = l.indexOf('"', i); if (i < 0) return false;
    int j = l.indexOf('"', i + 1); if (j < 0) return false; out = l.substring(i + 1, j); return true;
}
static bool jnum(const String &l, const char *key, double &out) {
    String k = String("\"") + key + "\""; int i = l.indexOf(k); if (i < 0) return false;
    i = l.indexOf(':', i); if (i < 0) return false; out = l.substring(i + 1).toDouble(); return true;
}
static void put_hex(const uint8_t *b, size_t n) { for (size_t i = 0; i < n; i++) Serial.printf("%02x", b[i]); }

// ---- configuration (NVS) ----
static void load_access() {
    have_pw = prefs.getBytesLength("pw_hash") == 32 && prefs.getBytesLength("pw_salt") == 16;
    if (have_pw) { prefs.getBytes("pw_hash", pw_hash, 32); prefs.getBytes("pw_salt", pw_salt, 16); }
    sealed = prefs.getBool("sealed", false);
    if (prefs.getBytesLength("journal") == sizeof journal) prefs.getBytes("journal", &journal, sizeof journal); else journal_init(&journal);
}
static void save_journal() { prefs.putBytes("journal", &journal, sizeof journal); }
static void migrate_cfg() {
    int stored = prefs.getInt("schema", 0);
    int m = cfg_migration_needed(stored, CFG_SCHEMA_VERSION);
    if (m == 1) { prefs.putInt("schema", CFG_SCHEMA_VERSION); Serial.printf("{\"event\":\"migration\",\"from\":%d,\"to\":%d}\n", stored, CFG_SCHEMA_VERSION); }
    else if (m == -1) Serial.printf("{\"event\":\"schema_plus_recent\",\"stored\":%d}\n", stored);
}
static void load_cfg() {
    cfg.rf_enabled = prefs.getBool("rf_enabled", CFG_DEF_RF_ENABLED);
    cfg.manuf = prefs.getString("fr_manufacturer", CFG_DEF_FR_MANUFACTURER);
    cfg.model = prefs.getString("fr_model", CFG_DEF_FR_MODEL);
    cfg.serial = prefs.getString("fr_serial", CFG_DEF_FR_SERIAL);
    cfg.channel = prefs.getInt("wifi_channel", CFG_DEF_WIFI_CHANNEL);
    cfg.tx_dbm = prefs.getInt("tx_power_dbm", CFG_DEF_TX_POWER_DBM);
    cfg.period_ms = prefs.getInt("period_ms", CFG_DEF_PERIOD_MS);
    cfg.distance_m = prefs.getInt("distance_m", CFG_DEF_DISTANCE_M);
    cfg.to_speed = prefs.getInt("takeoff_speed_ms", CFG_DEF_TAKEOFF_SPEED_MS);
    cfg.to_height = prefs.getInt("takeoff_height_m", CFG_DEF_TAKEOFF_HEIGHT_M);
    cfg.land_hold = prefs.getInt("landing_hold_s", CFG_DEF_LANDING_HOLD_S);
    cfg.trigger = prefs.getString("trigger", CFG_DEF_TRIGGER);
    if (fr_build_id(fr_id, cfg.manuf.c_str(), cfg.model.c_str(), cfg.serial.c_str())) fr_id[0] = 0;
    flight_init(&fl, cfg.period_ms, cfg.distance_m, cfg.to_speed, cfg.to_height, 1.0, cfg.land_hold);
    gate.rf_enabled = cfg.rf_enabled ? 1 : 0;
}
static void cmd_get_config() {
    Serial.printf("{\"ok\":true,\"schema\":%d,\"rf_enabled\":%s,\"fr_manufacturer\":\"%s\",\"fr_model\":\"%s\",\"fr_serial\":\"%s\",\"fr_id\":\"%s\",\"wifi_channel\":%d,\"tx_power_dbm\":%d,\"trigger\":\"%s\",\"period_ms\":%d,\"distance_m\":%d,\"takeoff_speed_ms\":%d,\"takeoff_height_m\":%d,\"landing_hold_s\":%d}\n",
        CFG_SCHEMA_VERSION, cfg.rf_enabled ? "true" : "false", cfg.manuf.c_str(), cfg.model.c_str(), cfg.serial.c_str(), fr_id, cfg.channel, cfg.tx_dbm,
        cfg.trigger.c_str(), cfg.period_ms, cfg.distance_m, cfg.to_speed, cfg.to_height, cfg.land_hold);
}
static void cmd_set_config(const String &l) {
    String key, val;
    if (!jstr(l, "key", key)) { Serial.println("{\"ok\":false,\"err\":\"parametres\"}"); return; }
    if (!jstr(l, "value", val)) { double n; if (jnum(l, "value", n)) val = String((long)n); else { Serial.println("{\"ok\":false,\"err\":\"parametres\"}"); return; } }
    if (key == "rf_enabled") { Serial.println("{\"ok\":false,\"err\":\"rf_enabled : utiliser enable_rf\"}"); return; }
    int acc = access_check_set(key.c_str(), admin_level ? 1 : 0, sealed ? 1 : 0);
    if (acc == ACC_NEED_ADMIN) { Serial.println("{\"ok\":false,\"err\":\"niveau administrateur requis\"}"); return; }
    int r = cfg_validate_kv(key.c_str(), val.c_str());
    if (r) { Serial.printf("{\"ok\":false,\"err\":\"%s\"}\n", r == -1 ? "champ inconnu" : "valeur invalide"); return; }
    if (key == "fr_manufacturer" || key == "fr_model" || key == "fr_serial" || key == "trigger") prefs.putString(key.c_str(), val);
    else prefs.putInt(key.c_str(), val.toInt());
    journal_add(&journal, (uint32_t)millis(), key.c_str(), admin_level); save_journal();
    load_cfg();
    Serial.println("{\"ok\":true}");
}
static void cmd_enable_rf(const String &l) {
    String conf, on;
    if (!admin_level) { Serial.println("{\"ok\":false,\"err\":\"niveau administrateur requis\"}"); return; }
    if (!jstr(l, "confirm", conf) || conf != "EMISSION-REGLEMENTAIRE") { Serial.println("{\"ok\":false,\"err\":\"confirmation absente\"}"); return; }
    bool v = !(jstr(l, "state", on) && on == "off");
    prefs.putBool("rf_enabled", v); journal_add(&journal, (uint32_t)millis(), "rf_enabled", 1); save_journal(); load_cfg();
    Serial.printf("{\"ok\":true,\"rf_enabled\":%s}\n", cfg.rf_enabled ? "true" : "false");
}

// ---- acces administrateur ----
static void derive(const String &pw, const uint8_t *salt, uint8_t out[32]) {
    bal_pbkdf2_sha256((const uint8_t *)pw.c_str(), pw.length(), salt, 16, PBKDF2_ITER, out, 32);
}
static void cmd_set_password(const String &l) {
    String pw, old;
    if (!jstr(l, "password", pw) || pw.length() < 8 || pw.length() > 64) { Serial.println("{\"ok\":false,\"err\":\"mot de passe : 8 a 64 caracteres\"}"); return; }
    if (have_pw) {                                    // changement : session administrateur obligatoire
        if (!admin_level) { Serial.println("{\"ok\":false,\"err\":\"niveau administrateur requis\"}"); return; }
    }
    for (int i = 0; i < 16; i++) pw_salt[i] = (uint8_t)esp_random();
    derive(pw, pw_salt, pw_hash);
    prefs.putBytes("pw_salt", pw_salt, 16); prefs.putBytes("pw_hash", pw_hash, 32);
    have_pw = true; admin_level = true; admin_since = millis();
    journal_add(&journal, (uint32_t)millis(), "admin_password", 1); save_journal();
    Serial.println("{\"ok\":true,\"admin\":true}");
}
static uint8_t login_fails = 0; static int64_t login_block_until = 0;
static void cmd_login(const String &l, int64_t now) {
    String pw;
    if (!have_pw) { Serial.println("{\"ok\":false,\"err\":\"aucun mot de passe defini\"}"); return; }
    if (now < login_block_until) { Serial.println("{\"ok\":false,\"err\":\"trop d'essais, patienter\"}"); return; }
    uint8_t h[32];
    if (jstr(l, "password", pw)) derive(pw, pw_salt, h); else memset(h, 0, 32);
    if (bal_ct_equal(h, pw_hash, 32)) { admin_level = true; admin_since = now; login_fails = 0; Serial.println("{\"ok\":true,\"admin\":true}"); }
    else { if (++login_fails >= 3) { login_block_until = now + 30000; login_fails = 0; } Serial.println("{\"ok\":false,\"err\":\"mot de passe incorrect\"}"); }
}
static void cmd_seal(const String &l) {
    String st;
    if (!admin_level) { Serial.println("{\"ok\":false,\"err\":\"niveau administrateur requis\"}"); return; }
    sealed = !(jstr(l, "state", st) && st == "off");
    prefs.putBool("sealed", sealed); journal_add(&journal, (uint32_t)millis(), "sealed", 1); save_journal();
    Serial.printf("{\"ok\":true,\"sealed\":%s}\n", sealed ? "true" : "false");
}
static void cmd_factory_reset(const String &l) {
    String conf;
    if (!admin_level) { Serial.println("{\"ok\":false,\"err\":\"niveau administrateur requis\"}"); return; }
    if (!jstr(l, "confirm", conf) || conf != "REINITIALISATION") { Serial.println("{\"ok\":false,\"err\":\"confirmation absente\"}"); return; }
    prefs.clear();                                   // efface mot de passe, scellage, journal et configuration
    admin_level = false; have_pw = false; sealed = false; journal_init(&journal);
    migrate_cfg(); load_cfg();
    Serial.println("{\"ok\":true,\"reset\":true}");
}
static void cmd_journal() {
    Serial.printf("{\"ok\":true,\"count\":%d,\"entries\":[", journal_count(&journal));
    for (int i = 0; i < journal_count(&journal); i++) { const journal_entry_t *e = journal_get(&journal, i);
        Serial.printf("%s{\"t_ms\":%u,\"key\":\"%s\",\"admin\":%s}", i ? "," : "", (unsigned)e->t_ms, e->key, e->admin ? "true" : "false"); }
    Serial.println("]}");
}

// ---- radio ----
static bool wifi_start() {
    if (wifi_ready) return true;
    WiFi.mode(WIFI_STA);
    if (esp_wifi_start() != ESP_OK && WiFi.getMode() == WIFI_OFF) return false;
    esp_wifi_set_channel(cfg.channel, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_max_tx_power(cfg.tx_dbm * 4);          // unite : 0,25 dBm
    wifi_ready = true; return true;
}
static void emit_beacon() {
    if (!fr_id[0] || !wifi_start()) return;
    fr_state_t s; strncpy(s.id, fr_id, sizeof s.id);
    s.lat = lat; s.lon = lon; s.to_lat = to_lat; s.to_lon = to_lon; s.alt_m = (int)lround(alt_msl);
    s.height_m = (int)lround(isnan(ground_alt) ? 0 : alt_msl - ground_alt); s.speed_ms = (int)lround(speed); s.course_deg = (int)lround(course);
    uint8_t mac[6]; WiFi.macAddress(mac); uint8_t buf[FR_MAX_FRAME];
    int n = fr_build_beacon(buf, sizeof buf, mac, (uint16_t)(seq++ & 0xFFF), (uint64_t)esp_timer_get_time(), &s);
    if (n > 0) esp_wifi_80211_tx(WIFI_IF_STA, buf, n, false);
}

// ---- navigation et decision ----
static void navigation_step(int64_t now) {
    bool want = flight_update(&fl, now, lat, lon, speed, isnan(ground_alt) ? 0 : alt_msl - ground_alt, vz);
    if (fl.flying && !flying) { to_lat = lat; to_lon = lon; }
    flying = fl.flying != 0;
    if (!flying && !isnan(alt_msl)) ground_alt = alt_msl;       // reference de hauteur au sol
    gate.gnss_valid = have_fix ? 1 : 0;
    if (gate_decide(&gate, want, now)) emit_beacon();
}

static ubx_parser_t ubxp;
static void on_pvt(const ubx_pvt_t &p, int64_t now) {
    alt_msl = p.alt_msl_m; if (!isnan(last_alt) && now > last_alt_t) vz = p.vz_ms; last_alt = alt_msl; last_alt_t = now;
    have_fix = p.valid != 0;
    if (have_fix) { own_fix_ms = now; lat = p.lat; lon = p.lon; speed = p.speed_ms; course = p.course; navigation_step(now); }
}
static String gline;
static void gnss_poll() {
    while (GnssSerial.available()) {
        char c = (char)GnssSerial.read();
        if (!sim_until) { ubx_pvt_t pv; if (ubx_feed(&ubxp, (uint8_t)c, &pv)) on_pvt(pv, millis()); }
        if (c == '\n') {
            nmea_t r; gline.trim();
            if (!sim_until && nmea_parse(gline.c_str(), &r) == 0) {
                int64_t now = millis();
                if (r.type == 'G') { if (!isnan(r.alt_msl)) { alt_msl = r.alt_msl; geoid = isnan(r.geoid) ? 0 : r.geoid;
                    if (!isnan(last_alt) && now > last_alt_t) vz = (alt_msl - last_alt) * 1000.0 / (double)(now - last_alt_t);
                    last_alt = alt_msl; last_alt_t = now; } }
                if (r.type == 'R') {
                    have_fix = r.valid && !isnan(r.lat) && !isnan(r.lon);
                    if (have_fix) { own_fix_ms = now; lat = r.lat; lon = r.lon; speed = isnan(r.speed_ms) ? 0 : r.speed_ms; course = isnan(r.course) ? 0 : r.course; navigation_step(now); }
                }
            }
            gline = "";
        } else if (gline.length() < 120) gline += c;
    }
}

#ifdef FC_LINK
// Lot 4 : position du controleur de vol, utilisee seulement si le GNSS propre n'a pas de fix depuis plus de 2 s. Meme chemin que le GNSS
// (navigation_step), donc memes decisions : detection du decollage puis porte d'emission, qui exige toujours rf_enabled et une session close.
static void fc_position_step(int64_t now) {
    static int64_t last_step = 0;
    if (sim_until) { pos_from_fc = false; return; }
    fc_fix_t f;
    if (now - own_fix_ms > 2000 && fc_pos_get(&fps, now, &f)) {
        lat = f.lat; lon = f.lon; speed = f.speed_ms; course = f.course_deg;
        alt_msl = f.alt_msl_m; vz = f.vz_up_ms; last_alt = alt_msl; last_alt_t = now;
        have_fix = true; pos_from_fc = true;
        if (now - last_step >= 200) { last_step = now; navigation_step(now); }
    } else if (pos_from_fc) {
        pos_from_fc = false; have_fix = false;          // position du controleur perdue : plus de fix
    }
}
#endif

// ---- commandes ----
static void mac_suffix(char out[5]) { uint8_t m[6]; WiFi.macAddress(m); snprintf(out, 5, "%02X%02X", m[4], m[5]); }
static void cmd_status(int64_t now) {
    uint8_t m[6]; WiFi.macAddress(m);
    Serial.printf("{\"ok\":true,\"fw\":\"%s\",\"schema\":%d,\"rf_enabled\":%s,\"emission\":\"inhibee\",\"mac\":\"%02x:%02x:%02x:%02x:%02x:%02x\",\"chip\":\"%s\",\"flying\":%s,\"fix\":%s,\"session\":%s,\"sim\":%s,\"emitted\":%u,\"blocked_rf\":%u,\"blocked_session\":%u,\"blocked_gnss\":%u,\"blocked_sim\":%u,\"radio_test\":%s,\"admin\":%s,\"sealed\":%s,\"password_set\":%s%s}\n",
        FW_VERSION, CFG_SCHEMA_VERSION, cfg.rf_enabled ? "true" : "false", m[0], m[1], m[2], m[3], m[4], m[5], ESP.getChipModel(),
        flying ? "true" : "false", have_fix ? "true" : "false", gate_session_active(&gate, now) ? "true" : "false", sim_until ? "true" : "false",
        gate.emitted, gate.blocked_rf, gate.blocked_session, gate.blocked_gnss, gate.blocked_sim, radio_test_until ? "true" : "false", admin_level ? "true" : "false", sealed ? "true" : "false", have_pw ? "true" : "false", fc_json(now).c_str());
}
static void cmd_preview(const String &l) {
    String manuf, model, serial, macs; double la = 0, lo = 0, alt = 0, h = 0, tla = 0, tlo = 0, sp = 0, co = 0, sq = 0, ts = 0;
    if (!jstr(l, "manuf", manuf) || !jstr(l, "model", model) || !jstr(l, "serial", serial) || !jstr(l, "mac", macs) ||
        !jnum(l, "lat", la) || !jnum(l, "lon", lo) || !jnum(l, "alt", alt) || !jnum(l, "height", h) || !jnum(l, "to_lat", tla) ||
        !jnum(l, "to_lon", tlo) || !jnum(l, "speed", sp) || !jnum(l, "course", co) || !jnum(l, "seq", sq) || !jnum(l, "ts", ts) || macs.length() != 12) {
        Serial.println("{\"ok\":false,\"err\":\"parametres\"}"); return; }
    fr_state_t s;
    if (fr_build_id(s.id, manuf.c_str(), model.c_str(), serial.c_str())) { Serial.println("{\"ok\":false,\"err\":\"identifiant\"}"); return; }
    s.lat = la; s.lon = lo; s.to_lat = tla; s.to_lon = tlo; s.alt_m = (int)alt; s.height_m = (int)h; s.speed_ms = (int)sp; s.course_deg = (int)co;
    uint8_t mac[6]; for (int i = 0; i < 6; i++) mac[i] = (uint8_t)strtol(macs.substring(2 * i, 2 * i + 2).c_str(), nullptr, 16);
    uint8_t buf[FR_MAX_FRAME]; int n = fr_build_beacon(buf, sizeof buf, mac, (uint16_t)sq, (uint64_t)ts, &s);
    if (n < 0) { Serial.printf("{\"ok\":false,\"err\":\"trame\",\"code\":%d}\n", n); return; }
    Serial.print("{\"ok\":true,\"emitted\":false,\"hex\":\""); put_hex(buf, n); Serial.println("\"}");
}
static void cmd_odid_preview(const String &l) {
    // Identification europeenne : construit tous les messages a partir des champs fournis, SANS emettre ni demarrer le Wi-Fi.
    static odid_scene_t sc; odid_scene_init(&sc);
    for (const char *const *k = odid_scene_keys; *k; k++) {
        char t = odid_key_type(*k); char num[40]; String sv; double dv;
        if (t == 'n') { if (!jnum(l, *k, dv)) continue; snprintf(num, sizeof num, "%.17g", dv); if (odid_scene_set(&sc, *k, num)) { Serial.printf("{\"ok\":false,\"err\":\"valeur\",\"key\":\"%s\"}\n", *k); return; } }
        else { if (!jstr(l, *k, sv)) continue; if (odid_scene_set(&sc, *k, sv.c_str())) { Serial.printf("{\"ok\":false,\"err\":\"valeur\",\"key\":\"%s\"}\n", *k); return; } }
    }
    uint8_t msgs[5][ODID_MSG_SIZE], pack[ODID_PACK_BUF], beacon[ODID_BEACON_MAX], bt[ODID_BT4_SIZE]; int pl = 0, bl = 0;
    if (odid_build_all(&sc, msgs, pack, &pl, beacon, &bl, bt)) { Serial.println("{\"ok\":false,\"err\":\"construction\"}"); return; }
    static const char *const names[5] = {"basic", "location", "self", "system", "operator"};
    Serial.print("{\"ok\":true,\"emitted\":false");
    for (int m = 0; m < 5; m++) { Serial.printf(",\"%s\":\"", names[m]); put_hex(msgs[m], ODID_MSG_SIZE); Serial.print("\""); }
    Serial.print(",\"pack\":\""); put_hex(pack, pl); Serial.print("\",\"wifi\":\""); put_hex(beacon, bl); Serial.print("\",\"bt4\":\""); put_hex(bt, ODID_BT4_SIZE); Serial.println("\"}");
}
static void cmd_flight(const String &l) {
    double v = 0, dur = 0, hgt = 0;
    if (!jnum(l, "speed", v) || !jnum(l, "seconds", dur) || !jnum(l, "height", hgt) || dur > 600) { Serial.println("{\"ok\":false,\"err\":\"parametres\"}"); return; }
    flight_t f; flight_init(&f, CFG_DEF_PERIOD_MS, CFG_DEF_DISTANCE_M, CFG_DEF_TAKEOFF_SPEED_MS, CFG_DEF_TAKEOFF_HEIGHT_M, 1.0, CFG_DEF_LANDING_HOLD_S);
    int count = 0; double la = 48.0;
    for (int64_t t = 0; t <= (int64_t)(dur * 1000); t += 200) { la += v * 0.2 / 111194.9266; if (flight_update(&f, t, la, 2.0, v, hgt, 0.0)) count++; }
    Serial.printf("{\"ok\":true,\"emitted\":false,\"would_emit\":%d}\n", count);
}
static void cmd_sim(const String &l, int64_t now) {
    // Etat injecte ; la radio est inhibee tant que la simulation est active (60 s au plus).
    double la, lo, sp, hh;
    if (!jnum(l, "lat", la) || !jnum(l, "lon", lo) || !jnum(l, "speed", sp) || !jnum(l, "height", hh)) { Serial.println("{\"ok\":false,\"err\":\"parametres\"}"); return; }
    sim_until = (uint32_t)now + 60000; if (!sim_until) sim_until = 1;
    gate.sim_active = 1; have_fix = true; lat = la; lon = lo; speed = sp; ground_alt = 0; alt_msl = hh;
    navigation_step(now);
    Serial.println("{\"ok\":true,\"sim\":true,\"max_s\":60}");
}
static void cmd_radio_test() {
    char suf[5]; mac_suffix(suf); String ssid = String("BALISE-TEST-") + suf;
    WiFi.mode(WIFI_AP); wifi_ready = false;
    bool ok = WiFi.softAP(ssid.c_str(), nullptr, 6, 0, 1);      // reseau ouvert neutre, sans element 6A:5C:35
    radio_test_until = millis() + 30000; if (!radio_test_until) radio_test_until = 1;
    Serial.printf("{\"ok\":%s,\"radio_test\":true,\"ssid\":\"%s\",\"max_s\":30}\n", ok ? "true" : "false", ssid.c_str());
}
static void radio_test_stop() { WiFi.softAPdisconnect(true); WiFi.mode(WIFI_OFF); wifi_ready = false; radio_test_until = 0; Serial.println("{\"event\":\"radio_test_end\"}"); }

static String line;
void setup() {
    Serial.setRxBufferSize(2048);                       // les commandes de pre-visualisation depassent 256 octets
    Serial.begin(115200);
    pinMode(LED_PIN, OUTPUT);
    prefs.begin("balise", false);
    gate_init(&gate);
    migrate_cfg();
    load_access();
    load_cfg();
    ubx_init(&ubxp);
    GnssSerial.begin(9600, SERIAL_8N1, GNSS_RX, GNSS_TX);
#ifdef FC_LINK
    fc_init(&fcp, 1); fc_state_init(&fcs); fc_pos_init(&fps);
    FcSerial.begin(57600, SERIAL_8N1, FC_RX, FC_TX_UNUSED);
#endif
    WiFi.mode(WIFI_OFF);
    delay(200);
    Serial.printf("{\"event\":\"boot\",\"fw\":\"%s\"}\n", FW_VERSION);
}

void loop() {
    int64_t now = millis();
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c != '\n') { if (line.length() < 1536) line += c; continue; }
        line.trim(); String cmd;
        if (line.length() && jstr(line, "cmd", cmd)) {
            if (cmd == "hello" || cmd == "status") cmd_status(now);
            else if (cmd == "heartbeat") { gate_heartbeat(&gate, now); Serial.println("{\"ok\":true}"); }
            else if (cmd == "get_config") cmd_get_config();
            else if (cmd == "set_password") cmd_set_password(line);
            else if (cmd == "login") cmd_login(line, now);
            else if (cmd == "logout") { admin_level = false; Serial.println("{\"ok\":true}"); }
            else if (cmd == "seal") cmd_seal(line);
            else if (cmd == "journal") cmd_journal();
            else if (cmd == "factory_reset") cmd_factory_reset(line);
            else if (cmd == "set_config") cmd_set_config(line);
            else if (cmd == "enable_rf") cmd_enable_rf(line);
            else if (cmd == "preview") cmd_preview(line);
            else if (cmd == "flight_sim") cmd_flight(line);
            else if (cmd == "odid_preview") cmd_odid_preview(line);
            else if (cmd == "sim") cmd_sim(line, now);
            else if (cmd == "sim_stop") { sim_until = 0; gate.sim_active = 0; have_fix = false; Serial.println("{\"ok\":true}"); }
            else if (cmd == "radio_test") cmd_radio_test();
            else if (cmd == "radio_test_stop") radio_test_stop();
            else Serial.println("{\"ok\":false,\"err\":\"commande inconnue\"}");
        } else if (line.length()) Serial.println("{\"ok\":false,\"err\":\"ligne invalide\"}");
        line = "";
    }
    gnss_poll();
#ifdef FC_LINK
    fc_poll(now);
    fc_position_step(now);
#endif
    if (admin_level && now - admin_since > 600000 && !gate_session_active(&gate, now)) admin_level = false;   // session admin : 10 min sans battement
    if (admin_level && gate_session_active(&gate, now)) admin_since = now;
    if (sim_until && (int32_t)((uint32_t)now - sim_until) >= 0) { sim_until = 0; gate.sim_active = 0; have_fix = false; Serial.println("{\"event\":\"sim_end\"}"); }
    if (radio_test_until && (int32_t)((uint32_t)now - radio_test_until) >= 0) radio_test_stop();
    // Voyant : fixe = pret, 1 Hz = en vol (emission possible), 4 Hz = en vol et emission inhibee,
    // clignotement bref = pas de fix, double eclat = session de configuration, tres rapide = simulation / test radio.
    bool led;
    if (sim_until || radio_test_until) led = (now / 60) & 1;
    else if (gate_session_active(&gate, now)) led = ((now % 1000) < 100) || ((now % 1000) > 250 && (now % 1000) < 350);
    else if (!have_fix) led = (now % 2000) < 80;
    else if (flying) led = gate.rf_enabled ? ((now / 500) & 1) : ((now / 125) & 1);
    else led = true;
    digitalWrite(LED_PIN, led ? HIGH : LOW);
}
