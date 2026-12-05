#pragma once
#include <Arduino.h>
#include "lora_proto.h"

/* Interface commune aux deux liaisons radio (radio_espnow.cpp ou radio_lora.cpp, selon l'environnement). */
bool radioInit();                                         /* false si la radio ne démarre pas */
bool radioSend(const lp_frame_t *f);                      /* true si la trame est partie ; false si refusée (limite d'émission) */
bool radioPoll(lp_frame_t *out, float *rssi_dbm);         /* true si une trame valide vient d'arriver (rssi 0 si inconnu) */
