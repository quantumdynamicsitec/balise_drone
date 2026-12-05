/*
 * Firmware ESP32 : un seul programme pour les trois nœuds, choisi à la compilation (voir platformio.ini).
 *
 *  Deux profils pour le détecteur et le largueur (voir config.h) :
 *   - COMPANION_TUNNEL (par défaut, contrat du dépôt Cohendrone) : le Jetson parle MAVLink TUNNEL sur Serial1 ; le pont
 *     (tunnel_bridge) les transporte tels quels par radio, avec liste blanche des types, contrôle de l'émetteur et
 *     heartbeat du pair vers le Jetson.
 *   - COMPANION_LINE : ancien profil de banc, lignes de texte.
 *
 *  ROLE_DETECTOR (drone 1) : (profil LINE) reçoit du Jetson une ligne "PLAN,..." et l'envoie
 *      par radio (au drone 2 en mode automatique, à la station sol en mode validé).
 *      Réponses vers le Jetson : DELIVERED,<id> | OK,<id> | FAIL,<id> | ERR,<raison> | LINK,<noeud>,<0|1>
 *  ROLE_DROPPER (drone 2) : reçoit le plan, vérifie l'autorisation signée, puis exécute la mission.
 *      L'exécution est pour l'instant un point d'accroche (executeMission) qui écrit la mission sur le port USB.
 *  ROLE_GROUND (station sol) : se présente à Mission Planner comme un véhicule MAVLink (port COM, 115200 bauds).
 *      Mode automatique : lecture seule. Mode validé : "Write WPs" valide le plan, "Clear" le rejette.
 *      Le port série ne porte que du MAVLink : tout message passe par STATUSTEXT. Profil TUNNEL : en plus, les échanges
 *      observés entre les drones y sont recopiés en messages TUNNEL (format "copie sol" du dépôt, sysid de l'émetteur),
 *      et une décision TUNNEL venue de Mission Planner n'est transmise qu'en mode validé.
 */
#include <Arduino.h>
#include <math.h>
#include "config.h"
#include "secrets.h"
#include "radio.h"
#include "mesh_node.h"
#include "plan_line.h"
#ifdef COMPANION_TUNNEL
  #include "tunnel_bridge.h"
  #if defined(FC_DIRECT) && defined(ROLE_DROPPER)
    #include "fc_direct.h"
  #endif
#endif

#if defined(ROLE_DETECTOR)
  #define NODE_ID LP_NODE_DETECTOR
#elif defined(ROLE_DROPPER)
  #define NODE_ID LP_NODE_DROPPER
#elif defined(ROLE_GROUND)
  #define NODE_ID LP_NODE_GROUND
  #include "mav_server.h"
#else
  #error "Definir ROLE_DETECTOR, ROLE_DROPPER ou ROLE_GROUND (voir platformio.ini)"
#endif

static mesh_node_t mesh;
#ifdef COMPANION_TUNNEL
static tunnel_bridge_t bridge;
static void ioDatagram(void *, uint8_t src, uint8_t dst, uint16_t pt, const uint8_t *d, uint8_t dl)
{
    tunnel_bridge_on_datagram(&bridge, src, dst, pt, d, dl);
}
#endif

/* ---------- services de la couche réseau ---------- */
static int      ioTx(void *, const lp_frame_t *f) { return radioSend(f) ? 1 : 0; }
static uint32_t ioNow(void *) { return millis(); }
static uint32_t ioRand(void *) { return esp_random(); }

/* ======================================================================= */
#if defined(COMPANION_TUNNEL) && !defined(ROLE_GROUND)
/* Profil TUNNEL du détecteur et du largueur : le calculateur compagnon est sur Serial1 (MAVLink uniquement) ;
   Serial (USB) reste le port de diagnostic. */
static void companionWrite(void *, const uint8_t *b, size_t n) { Serial1.write(b, n); }

static void ioEvent(void *, mesh_event_t ev, uint8_t arg, uint16_t)
{
    if (ev == MESH_EV_LINK_UP)        Serial.printf("# lien %u : etabli\n", (unsigned)arg);
    else if (ev == MESH_EV_LINK_DOWN) Serial.printf("# lien %u : perdu\n", (unsigned)arg);
}
static void ioPlanRx(void *, const plan_t *) {}
static void ioDrop(void *, const plan_t *) {}

#if defined(FC_DIRECT) && defined(ROLE_DROPPER)
static fc_direct_t fcd;
#endif

static void roleSetup()
{
    Serial1.setRxBufferSize(1024);     /* une émission LoRa bloque la boucle jusqu'à 205 ms (DROP_PLAN, SF7) : ne rien perdre pendant ce temps */
    Serial1.begin(JETSON_BAUD, SERIAL_8N1, JETSON_RX_PIN, JETSON_TX_PIN);
    tunnel_bridge_init(&bridge, &mesh, companionWrite, nullptr);
#if defined(FC_DIRECT) && defined(ROLE_DROPPER)
    fc_direct_init(&fcd, &bridge, FC_SYSID, DROP_SERVO_CHANNEL, DROP_PWM_OPEN, DROP_PWM_CLOSED, MISSION_START_AUTO);
    fc_direct_set_zone(&fcd, ZONE_LAT_E7, ZONE_LON_E7, ZONE_RADIUS_M, AGL_MAX_CM);
    Serial.printf("# FC_DIRECT : autopilote direct sur Serial1, zone %s, demarrage AUTO %s\n",
                  ZONE_RADIUS_M ? "renseignee" : "NON RENSEIGNEE (tout ordre refuse)", MISSION_START_AUTO ? "oui" : "non");
#endif
    Serial.printf("# role : %s, pont MAVLink TUNNEL sur Serial1 (RX %d, TX %d, %d bauds)\n",
                  NODE_ID == LP_NODE_DETECTOR ? "detecteur (SCOUT, sysid 1)" : "largueur (TANKER, sysid 2)",
                  JETSON_RX_PIN, JETSON_TX_PIN, JETSON_BAUD);
}
static void roleLoop()
{
    while (Serial1.available()) tunnel_bridge_uart_byte(&bridge, (uint8_t)Serial1.read());
    tunnel_bridge_tick(&bridge, millis());
#if defined(FC_DIRECT) && defined(ROLE_DROPPER)
    fc_direct_tick(&fcd, millis());
#endif
    static uint32_t lastStat = 0;
    if (millis() - lastStat >= 10000) {
        lastStat = millis();
        Serial.printf("# pont : emis %u, refuses %u, radio occupee %u | recus %u, refuses %u (dernier refus %d)\n",
                      (unsigned)bridge.st.tx_ok, (unsigned)bridge.st.tx_refused, (unsigned)bridge.st.tx_radio_busy,
                      (unsigned)bridge.st.rx_delivered, (unsigned)bridge.st.rx_refused, bridge.st.last_refusal);
    }
}
#endif

/* ======================================================================= */
#if defined(ROLE_DETECTOR)

#ifdef COMPANION_LINE
#ifdef JETSON_ON_UART1
  #define JETSON_PORT Serial1
#else
  #define JETSON_PORT Serial
#endif

static char   lineBuf[PLAN_LINE_MAX];
static size_t lineLen = 0;
static uint16_t nextPlanId;

static uint16_t newPlanId()
{
    uint16_t id = nextPlanId++;
    if (nextPlanId == 0 || nextPlanId == 0xFFFF) nextPlanId = 1;
    return id == 0 ? 1 : id;
}

static void handleLine(const char *line)
{
    if (!strcmp(line, "ABORT")) {
        if (mesh_abort(&mesh, 0xFFFF) == 0) JETSON_PORT.println("ABORT,sent");
        else JETSON_PORT.println("ERR,abort impossible");
        return;
    }
    plan_t p;
    const char *err = plan_parse_line(line, &p);
    if (err) { JETSON_PORT.print("ERR,"); JETSON_PORT.println(err); return; }
    p.plan_id = newPlanId();
    int rc = mesh_submit_plan(&mesh, &p);
    if (rc == -2) { JETSON_PORT.println("ERR,occupe"); return; }
    if (rc != 0)  { JETSON_PORT.println("ERR,plan invalide"); return; }
    Serial.printf("# plan %u en cours d'envoi (%u points)\n", (unsigned)p.plan_id, (unsigned)p.n);
}

static void pollJetson()
{
    while (JETSON_PORT.available()) {
        char c = (char)JETSON_PORT.read();
        if (c == '\r') continue;
        if (c == '\n') {
            lineBuf[lineLen] = 0;
            if (lineLen > 0) handleLine(lineBuf);
            lineLen = 0;
        } else if (lineLen < sizeof(lineBuf) - 1) {
            lineBuf[lineLen++] = c;
        } else {
            lineLen = 0;
            JETSON_PORT.println("ERR,ligne trop longue");
        }
    }
}

static void ioEvent(void *, mesh_event_t ev, uint8_t arg, uint16_t id)
{
    switch (ev) {
    case MESH_EV_PLAN_DELIVERED: JETSON_PORT.printf("DELIVERED,%u\n", (unsigned)id); break;
    case MESH_EV_AUTH_DELIVERED: JETSON_PORT.printf("OK,%u\n", (unsigned)id); break;      /* le largueur a accepté : mission lancée */
    case MESH_EV_PLAN_FAILED:
    case MESH_EV_AUTH_FAILED:    JETSON_PORT.printf("FAIL,%u\n", (unsigned)id); break;
    case MESH_EV_LINK_UP:        JETSON_PORT.printf("LINK,%u,1\n", (unsigned)arg); break;
    case MESH_EV_LINK_DOWN:      JETSON_PORT.printf("LINK,%u,0\n", (unsigned)arg); break;
    case MESH_EV_ABORTED:        JETSON_PORT.printf("ABORT,%u\n", (unsigned)id); break;
    default: break;
    }
}
static void ioPlanRx(void *, const plan_t *) {}
static void ioDrop(void *, const plan_t *) {}

static void roleSetup()
{
#ifdef JETSON_ON_UART1
    Serial1.begin(JETSON_BAUD, SERIAL_8N1, JETSON_RX_PIN, JETSON_TX_PIN);
#endif
    nextPlanId = (uint16_t)(1 + esp_random() % 60000);   /* départ aléatoire : un redémarrage ne rejoue pas d'ancien identifiant */
    Serial.println("# role : detecteur (drone 1)");
}
static void roleLoop() { pollJetson(); }
#endif /* COMPANION_LINE */

/* ======================================================================= */
#elif defined(ROLE_DROPPER)

#ifdef COMPANION_LINE
static char   cmdBuf[16];
static size_t cmdLen = 0;

/* POINT D'ACCROCHE : exécution de la mission autorisée.
 * Étape suivante : envoyer ces points à l'ArduPilot du drone 2 en MAVLink (liaison série), puis passer en AUTO.
 * Quand l'ArduPilot signale la fin de mission, appeler mesh_mission_done(&mesh). */
static void executeMission(const plan_t *p)
{
    Serial.printf("MISSION_BEGIN,%u,%u\n", (unsigned)p->plan_id, (unsigned)p->n);
    for (uint8_t i = 0; i < p->n; i++)
        Serial.printf("MISSION,%u,%u,%.7f,%.7f,%.1f\n", (unsigned)i, (unsigned)p->items[i].kind,
                      p->items[i].lat_e7 / 1e7, p->items[i].lon_e7 / 1e7, p->items[i].alt_dm / 10.0);
    Serial.println("MISSION_END");
}

static void ioEvent(void *, mesh_event_t ev, uint8_t arg, uint16_t id)
{
    switch (ev) {
    case MESH_EV_AUTHORIZED:      Serial.printf("AUTHORIZED,%u\n", (unsigned)id); break;
    case MESH_EV_AUTH_REJECTED:   Serial.printf("REJECTED,%u,%u\n", (unsigned)id, (unsigned)arg); break;
    case MESH_EV_EXPIRED:         Serial.printf("EXPIRED,%u\n", (unsigned)id); break;
    case MESH_EV_ABORTED:         Serial.printf("ABORT,%u\n", (unsigned)id); break;
    case MESH_EV_LINK_UP:         Serial.printf("LINK,%u,1\n", (unsigned)arg); break;
    case MESH_EV_LINK_DOWN:       Serial.printf("LINK,%u,0\n", (unsigned)arg); break;
    default: break;
    }
}
static void ioPlanRx(void *, const plan_t *p) { Serial.printf("PLAN,%u,%u\n", (unsigned)p->plan_id, (unsigned)p->n); }
static void ioDrop(void *, const plan_t *p) { executeMission(p); }

static void roleSetup() { Serial.println("# role : largueur (drone 2). Commande de banc : done = mission terminee"); }
static void roleLoop()
{
    while (Serial.available()) {
        char c = (char)Serial.read();
        if (c == '\r') continue;
        if (c != '\n') { if (cmdLen < sizeof(cmdBuf) - 1) cmdBuf[cmdLen++] = c; continue; }
        cmdBuf[cmdLen] = 0; cmdLen = 0;
        if (!strcmp(cmdBuf, "done")) { mesh_mission_done(&mesh); Serial.println("# mission terminee, pret"); }
    }
}
#endif /* COMPANION_LINE */

/* ======================================================================= */
#elif defined(ROLE_GROUND)

static mav_server_t mav;
static plan_t       lastPlan;
static bool         havePlan = false;

static void mavWrite(void *, const uint8_t *b, size_t n) { Serial.write(b, n); }
static int  mavPlanFromGcs(void *, const plan_t *p)
{
    int rc = mesh_validate_plan(&mesh, p, 1);      /* refusé (-4) en mode automatique : l'objet MAVLink est de toute façon en lecture seule */
    if (rc == 0) { lastPlan = *p; havePlan = true; }
    return rc == 0 ? 0 : 1;
}
static void mavPlanRejected(void *, uint16_t id)
{
    plan_t p; memset(&p, 0, sizeof(p)); p.plan_id = id;
    mesh_validate_plan(&mesh, &p, 0);
    havePlan = false;
}

static void ioEvent(void *, mesh_event_t ev, uint8_t arg, uint16_t id)
{
    char t[51];
    switch (ev) {
    case MESH_EV_PLAN_DELIVERED:
        snprintf(t, sizeof(t), "Plan %u livre au largueur", (unsigned)id); mav_server_status(&mav, MAV_SEV_INFO, t); break;
    case MESH_EV_AUTH_DELIVERED:
        snprintf(t, sizeof(t), "Plan %u : largueur autorise", (unsigned)id); mav_server_status(&mav, MAV_SEV_CRITICAL, t); break;
    case MESH_EV_PLAN_FAILED:
    case MESH_EV_AUTH_FAILED:
        snprintf(t, sizeof(t), "Plan %u : echec de transmission", (unsigned)id); mav_server_status(&mav, MAV_SEV_CRITICAL, t); break;
    case MESH_EV_ABORTED:
        snprintf(t, sizeof(t), "Plan %u annule", (unsigned)id); mav_server_status(&mav, MAV_SEV_WARNING, t); break;
    case MESH_EV_LINK_UP:
    case MESH_EV_LINK_DOWN:
        snprintf(t, sizeof(t), "Lien %s : %s", arg == LP_NODE_DETECTOR ? "drone 1" : "drone 2", ev == MESH_EV_LINK_UP ? "etabli" : "perdu");
        mav_server_status(&mav, MAV_SEV_INFO, t); break;
    default: break;
    }
}
static void ioPlanRx(void *, const plan_t *p) { lastPlan = *p; havePlan = true; mav_server_set_plan(&mav, p); }
static void ioDrop(void *, const plan_t *) {}

static void roleSetup()
{
    mav_server_io_t io = { mavWrite, ioNow, mavPlanFromGcs, mavPlanRejected, nullptr };
    mav_server_init(&mav, 3, 1, &io);
    mav_server_set_read_only(&mav, RUN_MODE == MESH_MODE_AUTO);
#ifdef COMPANION_TUNNEL
    tunnel_bridge_init(&bridge, &mesh, mavWrite, nullptr);
    bridge.forward_to_ground_uart = 1;      /* copies TUNNEL des échanges observés, au format "copie sol" du dépôt */
#endif
}
static void roleLoop()
{
    uint8_t buf[64];
    int n;
    while ((n = Serial.available()) > 0) {
        n = Serial.readBytes(buf, n > (int)sizeof(buf) ? sizeof(buf) : n);
        mav_server_feed(&mav, buf, (size_t)n);
#ifdef COMPANION_TUNNEL
        for (int i = 0; i < n; i++) tunnel_bridge_uart_byte(&bridge, buf[i]);   /* décisions TUNNEL de Mission Planner (mode validé seulement) */
#endif
    }
    mav_server_tick(&mav);
}
#endif

/* ======================================================================= */

void setup()
{
#if defined(ROLE_GROUND)
    Serial.begin(GROUND_MAVLINK_BAUD);          /* le port ne porte que du MAVLink */
#else
    Serial.begin(115200);
#endif
    delay(300);

#ifdef COMPANION_TUNNEL
    mesh_io_t io = { ioTx, ioNow, ioRand, ioEvent, ioPlanRx, ioDrop, nullptr, ioDatagram };
#else
    mesh_io_t io = { ioTx, ioNow, ioRand, ioEvent, ioPlanRx, ioDrop, nullptr, nullptr };
#endif
    mesh_init(&mesh, NODE_ID, MESH_KEY, sizeof(MESH_KEY), &io);
    mesh_set_mode(&mesh, RUN_MODE);

#if !defined(ROLE_GROUND)
    Serial.printf("# demarrage, noeud %u, mode %s\n", (unsigned)NODE_ID, RUN_MODE == MESH_MODE_AUTO ? "automatique" : "valide par la station sol");
  #if MESH_KEY_IS_PLACEHOLDER
    Serial.println("# ATTENTION : cle d'exemple publique, a remplacer (src/secrets.h)");
  #endif
#endif
    if (!radioInit()) {
#if !defined(ROLE_GROUND)
        Serial.println("# ERREUR radio, arret");
#endif
        while (true) delay(1000);
    }
    roleSetup();
}

void loop()
{
    lp_frame_t f;
    float rssi = 0;
    while (radioPoll(&f, &rssi)) mesh_rx(&mesh, &f);
    mesh_tick(&mesh);
    roleLoop();
    delay(1);
}
