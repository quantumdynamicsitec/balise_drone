/*
 * Limiteur de temps d'émission sur une fenêtre glissante d'une heure (60 cases d'une minute).
 * Sans dépendance Arduino : testable sur PC (test/test_duty.cpp).
 */
#ifndef DUTY_CYCLE_H
#define DUTY_CYCLE_H

#include <stdint.h>

class DutyCycle {
public:
    explicit DutyCycle(float limitPercent)
        : limitUs_((uint32_t)(3600.0f * 1e6f * limitPercent / 100.0f)), lastMinute_(0), cur_(0)
    {
        for (int i = 0; i < 60; i++) buckets_[i] = 0;
    }

    bool canSend(uint32_t airtimeUs, uint32_t nowMs)
    {
        advance(nowMs);
        return (uint64_t)usedUs() + airtimeUs <= limitUs_;
    }

    void record(uint32_t airtimeUs, uint32_t nowMs)
    {
        advance(nowMs);
        buckets_[cur_] += airtimeUs;
    }

    uint32_t usedUs() const
    {
        uint64_t t = 0;
        for (int i = 0; i < 60; i++) t += buckets_[i];
        return (uint32_t)t;
    }

private:
    void advance(uint32_t nowMs)
    {
        uint32_t minute = nowMs / 60000u;
        if (minute - lastMinute_ >= 60u) {
            for (int i = 0; i < 60; i++) buckets_[i] = 0;
            lastMinute_ = minute;
            return;
        }
        while (lastMinute_ != minute) {
            lastMinute_++;
            cur_ = (uint8_t)((cur_ + 1) % 60);
            buckets_[cur_] = 0;
        }
    }

    uint32_t limitUs_;
    uint32_t lastMinute_;
    uint8_t  cur_;
    uint32_t buckets_[60];
};

#endif
