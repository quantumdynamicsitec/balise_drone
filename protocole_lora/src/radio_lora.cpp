#ifdef RADIO_LORA
/* Liaison LoRa SX1262 (Heltec WiFi LoRa 32 V3) avec limiteur de temps d'émission. */
#include "radio.h"
#include <RadioLib.h>
#include <SPI.h>
#include "config.h"
#include "duty_cycle.h"

static SX1262 radio = new Module(LORA_NSS, LORA_DIO1, LORA_RST, LORA_BUSY);
static volatile bool rxFlag = false;
static DutyCycle duty(DUTY_LIMIT_PERCENT);

static void IRAM_ATTR onDio1() { rxFlag = true; }

bool radioInit()
{
    SPI.begin(LORA_SCK, LORA_MISO, LORA_MOSI, LORA_NSS);
    int st = radio.begin(LORA_FREQ_MHZ, LORA_BW_KHZ, LORA_SF, LORA_CR, LORA_SYNC_WORD,
                         LORA_POWER_DBM, LORA_PREAMBLE, LORA_TCXO_V);
    if (st != RADIOLIB_ERR_NONE) { Serial.printf("# radio.begin a echoue, code %d\n", st); return false; }
    radio.setDio1Action(onDio1);
    st = radio.startReceive();
    if (st != RADIOLIB_ERR_NONE) { Serial.printf("# startReceive a echoue, code %d\n", st); return false; }
    return true;
}

bool radioSend(const lp_frame_t *f)
{
    uint8_t buf[LP_MAX_FRAME];
    size_t n = lp_encode(f, buf, sizeof(buf));
    if (n == 0) return false;

    uint32_t toaUs = (uint32_t)radio.getTimeOnAir(n);
    if (!duty.canSend(toaUs, millis())) return false;

    int st = radio.transmit(buf, n);       /* bloquant : 41 ms (heartbeat) à 205 ms (DROP_PLAN de 114 octets) en SF7 */
    duty.record(toaUs, millis());
    rxFlag = false;                        /* la fin d'émission déclenche aussi DIO1 : on l'ignore */
    radio.startReceive();
    return st == RADIOLIB_ERR_NONE;
}

bool radioPoll(lp_frame_t *out, float *rssi_dbm)
{
    if (!rxFlag) return false;
    rxFlag = false;

    uint8_t buf[LP_MAX_FRAME + 8];
    size_t len = radio.getPacketLength();
    if (len == 0 || len > sizeof(buf)) { radio.startReceive(); return false; }

    int st = radio.readData(buf, len);
    float r = radio.getRSSI();
    radio.startReceive();
    if (st != RADIOLIB_ERR_NONE || lp_decode(buf, len, out) != LP_OK) return false;
    if (rssi_dbm) *rssi_dbm = r;
    return true;
}
#endif
