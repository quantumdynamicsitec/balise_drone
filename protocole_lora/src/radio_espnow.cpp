#ifdef RADIO_ESPNOW
/*
 * Liaison ESP-NOW : trames envoyées en diffusion (adresse ff:ff:ff:ff:ff:ff), sans association Wi-Fi.
 * Le réseau maillé (relais, accusés, répétitions) est assuré au-dessus par mesh_node.
 * La signature de la fonction de réception change entre Arduino-ESP32 2.x et 3.x : les deux sont gérées.
 */
#include "radio.h"
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "config.h"

namespace {
struct RxItem { uint8_t len; uint8_t d[LP_MAX_FRAME]; int8_t rssi; };
QueueHandle_t rxQueue = nullptr;
const uint8_t BCAST[6] = { 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF };

void pushRx(const uint8_t *data, int len, int rssi)
{
    if (len <= 0 || len > (int)LP_MAX_FRAME || !rxQueue) return;
    RxItem it;
    it.len = (uint8_t)len;
    memcpy(it.d, data, (size_t)len);
    it.rssi = (int8_t)rssi;
    xQueueSend(rxQueue, &it, 0);          /* file pleine : la trame est perdue, les répétitions du protocole compenseront */
}
}  // namespace

#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
static void onRecv(const esp_now_recv_info_t *info, const uint8_t *data, int len)
{
    pushRx(data, len, info && info->rx_ctrl ? info->rx_ctrl->rssi : 0);
}
#else
static void onRecv(const uint8_t *mac, const uint8_t *data, int len)
{
    (void)mac;
    pushRx(data, len, 0);
}
#endif

bool radioInit()
{
    rxQueue = xQueueCreate(16, sizeof(RxItem));
    WiFi.mode(WIFI_STA);
    WiFi.disconnect();
#ifdef ESPNOW_LR
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N | WIFI_PROTOCOL_LR);
#endif
    esp_wifi_set_channel(ESPNOW_CHANNEL, WIFI_SECOND_CHAN_NONE);
    if (esp_now_init() != ESP_OK) return false;

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BCAST, 6);
    peer.channel = ESPNOW_CHANNEL;
    peer.encrypt = false;                 /* l'authenticité repose sur la signature des autorisations, pas sur ESP-NOW */
    if (esp_now_add_peer(&peer) != ESP_OK) return false;
    return esp_now_register_recv_cb(onRecv) == ESP_OK;
}

bool radioSend(const lp_frame_t *f)
{
    uint8_t buf[LP_MAX_FRAME];
    size_t n = lp_encode(f, buf, sizeof(buf));
    if (n == 0) return false;
    return esp_now_send(BCAST, buf, n) == ESP_OK;
}

bool radioPoll(lp_frame_t *out, float *rssi_dbm)
{
    RxItem it;
    while (xQueueReceive(rxQueue, &it, 0) == pdTRUE) {
        if (lp_decode(it.d, it.len, out) != LP_OK) continue;
        if (rssi_dbm) *rssi_dbm = it.rssi;
        return true;
    }
    return false;
}
#endif
