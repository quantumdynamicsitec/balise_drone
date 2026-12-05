#include <cstdio>
#include "duty_cycle.h"

static int failures = 0;
#define CHECK(c, m) do { if (!(c)) { std::printf("ECHEC : %s (ligne %d)\n", m, __LINE__); failures++; } } while (0)

int main()
{
    /* 10 % de 3600 s = 360 s = 360 000 000 us */
    DutyCycle d(10.0f);
    CHECK(d.canSend(61700, 0), "premiere emission autorisee");

    /* 1 heartbeat (41,2 ms) par seconde pendant une heure : 148 s, sous la limite */
    DutyCycle hb(10.0f);
    bool allOk = true;
    for (uint32_t s = 0; s < 3600; s++) {
        uint32_t t = s * 1000u;
        if (!hb.canSend(41200, t)) { allOk = false; break; }
        hb.record(41200, t);
    }
    CHECK(allOk, "heartbeat 1 Hz tient dans 10 %");
    CHECK(hb.usedUs() < 360000000u, "temps utilise sous la limite");

    /* La même cadence avec une limite de 1 % doit être refusée avant la fin de l'heure */
    DutyCycle one(1.0f);
    bool refused = false;
    for (uint32_t s = 0; s < 3600; s++) {
        uint32_t t = s * 1000u;
        if (!one.canSend(41200, t)) { refused = true; break; }
        one.record(41200, t);
    }
    CHECK(refused, "heartbeat 1 Hz depasse 1 %");

    /* La fenetre glisse : apres une heure sans emission, tout est libere */
    DutyCycle w(1.0f);
    w.record(36000000u, 0);
    CHECK(!w.canSend(1000, 1000), "limite atteinte");
    CHECK(w.canSend(1000, 3600u * 1000u + 120000u), "fenetre glissante liberee apres une heure");

    if (failures == 0) std::printf("Tests duty cycle : OK.\n");
    return failures ? 1 : 0;
}
