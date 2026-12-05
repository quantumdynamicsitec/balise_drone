#pragma once
#include <stdint.h>

/* ---------------- Mode de fonctionnement ----------------
 * Par défaut : AUTOMATIQUE. Le drone 1 envoie son plan au drone 2 et signe lui-même l'autorisation ;
 * la station sol écoute et affiche (Mission Planner en lecture seule), sans pouvoir agir sur le vol.
 * Avec -DMODE_VALIDATED : le plan passe par la station sol, dont l'opérateur le valide (démonstration, hors concours).
 * Les trois cartes doivent être compilées avec le même mode.
 */
#ifdef MODE_VALIDATED
  #define RUN_MODE MESH_MODE_VALIDATED
#else
  #define RUN_MODE MESH_MODE_AUTO
#endif

/* ---------------- Radio ----------------
 * RADIO_ESPNOW : ESP-NOW (Wi-Fi 2,4 GHz) sur un ESP32 classique : banc d'essai, portée plus faible.
 * RADIO_LORA   : LoRa SX1262 (carte Heltec WiFi LoRa 32 V3), la liaison prévue pour 200 à 500 m.
 */
#if !defined(RADIO_ESPNOW) && !defined(RADIO_LORA)
  #error "Definir RADIO_ESPNOW ou RADIO_LORA (voir platformio.ini)"
#endif

#define ESPNOW_CHANNEL     1       /* même canal Wi-Fi sur les trois cartes */
/* #define ESPNOW_LR */            /* mode longue portée de l'ESP32 (à essayer : la diffusion y est moins bien documentée) */

/* 869.525 MHz : milieu de la sous-bande 869,4 à 869,65 MHz, où la réglementation européenne
 * (à vérifier avant le vol) autorise 10 % de temps d'émission, contre 1 % sur 868,0 à 868,6 MHz. */
#define LORA_FREQ_MHZ      869.525f
#define LORA_BW_KHZ        125.0f
#define LORA_SF            7
#define LORA_CR            5
#define LORA_SYNC_WORD     0x12
#define LORA_POWER_DBM     14
#define LORA_PREAMBLE      8
#define LORA_TCXO_V        1.8f
#define DUTY_LIMIT_PERCENT 10.0f

/* Brochage Heltec WiFi LoRa 32 V3 (valeurs usuelles, à vérifier sur le schéma) */
#define LORA_NSS   8
#define LORA_SCK   9
#define LORA_MOSI  10
#define LORA_MISO  11
#define LORA_RST   12
#define LORA_BUSY  13
#define LORA_DIO1  14

/* ---------------- Liaison avec l'ordinateur de bord du drone 1 (Jetson Orin Nano) ----------------
 * Par défaut : port USB (Serial), pratique pour tester avec un PC.
 * Avec -DJETSON_ON_UART1 : UART matériel Serial1 (niveaux 3,3 V, comme sur le Jetson). Éviter GPIO19/20 (USB).
 */
#define JETSON_BAUD    115200

/* Protocole avec le calculateur compagnon (Jetson), sur le détecteur et le largueur :
 *  - par défaut COMPANION_TUNNEL : MAVLink v2, messages TUNNEL (id 385), comme le dépôt Cohendrone
 *    (interfaces/mavlink/tunnel_payloads.md, uav_comms.mavlink_link.MavlinkTunnelPort). Le port compagnon est l'UART
 *    matériel Serial1 (GPIO JETSON_RX_PIN / JETSON_TX_PIN) : il ne porte QUE du MAVLink, les messages de diagnostic
 *    restent sur le port USB. Le pont ne réémet rien : la fiabilité est celle de l'application (docs/07 du dépôt).
 *  - -DCOMPANION_LINE : lignes de texte "PLAN,..." (banc d'essai, plan signé HMAC) ; voir PROTOCOLE.md.
 */
#if !defined(COMPANION_LINE) && !defined(COMPANION_TUNNEL)
  #define COMPANION_TUNNEL
#endif
#if defined(COMPANION_TUNNEL) && defined(COMPANION_LINE)
  #error "COMPANION_TUNNEL et COMPANION_LINE sont exclusifs"
#endif
#if defined(RADIO_LORA)
  #define JETSON_RX_PIN  5      /* Heltec WiFi LoRa 32 V3 (ESP32-S3) : GPIO libres, à vérifier sur le brochage de la carte */
  #define JETSON_TX_PIN  6
#else
  #define JETSON_RX_PIN  16     /* ESP32 classique : GPIO6 à 11 sont reliés à la mémoire flash, inutilisables */
  #define JETSON_TX_PIN  17
#endif

/* ---------------- Largueur sans calculateur compagnon : -DFC_DIRECT (lot L5, décision A-12) ----------------
 * La carte est branchée directement sur le port série de l'ArduPlane du drone 2 (SERIAL4, MAVLink 2, 115200 bauds).
 * Elle décode le DROP_PLAN, refuse les ordres périmés, rejoués, hors zone ou trop hauts, envoie la mission à l'autopilote
 * et rend compte au détecteur. Rien n'est supposé : tant que la zone de vol n'est pas renseignée (rayon 0), tout est refusé.
 */
#ifdef FC_DIRECT
  #ifndef FC_SYSID
    #define FC_SYSID          2          /* sysid du drone 2 (TANKER) */
  #endif
  #ifndef DROP_SERVO_CHANNEL
    #define DROP_SERVO_CHANNEL 5         /* sortie servo de la trappe : SRV5 sur le schéma du drone 2 */
  #endif
  #ifndef DROP_PWM_OPEN
    #define DROP_PWM_OPEN     1900       /* à régler sur la trappe réelle */
  #endif
  #ifndef DROP_PWM_CLOSED
    #define DROP_PWM_CLOSED   1100
  #endif
  #ifndef MISSION_START_AUTO
    #define MISSION_START_AUTO 0         /* 0 : le pilote passe en AUTO avec son interrupteur ; 1 : la carte demande AUTO (décision d'équipe + essai en simulateur) */
  #endif
  #ifndef ZONE_LAT_E7
    #define ZONE_LAT_E7       0          /* centre de la zone de vol, degrés x 1e7 */
  #endif
  #ifndef ZONE_LON_E7
    #define ZONE_LON_E7       0
  #endif
  #ifndef ZONE_RADIUS_M
    #define ZONE_RADIUS_M     0          /* 0 : zone non renseignée, tout ordre est refusé */
  #endif
  #ifndef AGL_MAX_CM
    #define AGL_MAX_CM        3000       /* plafond du règlement : 30 m */
  #endif
#endif

/* ---------------- Station sol ---------------- */
#define GROUND_MAVLINK_BAUD 115200   /* Mission Planner : se connecter au port COM de l'ESP32 à cette vitesse */
