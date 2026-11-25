#include "flight.h"
#include <math.h>

double flight_distance_m(double lat1, double lon1, double lat2, double lon2) {
    const double k = 111194.9266, rad = 0.017453292519943295;
    double dx = (lon2 - lon1) * k * cos(((lat1 + lat2) / 2.0) * rad);
    double dy = (lat2 - lat1) * k;
    return hypot(dx, dy);
}

void flight_init(flight_t *f, uint32_t period_ms, double distance_m, double to_speed,
                 double to_height, double to_vz, uint32_t land_hold_s) {
    f->period_ms = period_ms; f->distance_m = distance_m;
    f->to_speed = to_speed; f->to_height = to_height; f->to_vz = to_vz;
    f->land_hold_ms = land_hold_s * 1000u;
    f->flying = 0;
    f->speed_since = f->vz_since = f->still_since = f->last_t = -1;
    f->last_lat = f->last_lon = 0;
}

int flight_update(flight_t *f, int64_t t, double lat, double lon, double speed, double height, double vz) {
    if (!f->flying) {
        if (speed >= f->to_speed) { if (f->speed_since < 0) f->speed_since = t; } else f->speed_since = -1;
        if (vz >= f->to_vz) { if (f->vz_since < 0) f->vz_since = t; } else f->vz_since = -1;
        if (height >= f->to_height || (f->speed_since >= 0 && t - f->speed_since >= 1000) ||
            (f->vz_since >= 0 && t - f->vz_since >= 1000)) {
            f->flying = 1; f->still_since = -1; f->last_t = t; f->last_lat = lat; f->last_lon = lon;
            return 1;
        }
        return 0;
    }
    if (speed < 1.0 && height < 3.0) {
        if (f->still_since < 0) f->still_since = t;
        if (t - f->still_since >= (int64_t)f->land_hold_ms) {
            f->flying = 0; f->speed_since = f->vz_since = -1; f->last_t = -1;
            return 0;
        }
    } else f->still_since = -1;
    if (t - f->last_t >= (int64_t)f->period_ms ||
        flight_distance_m(f->last_lat, f->last_lon, lat, lon) >= f->distance_m) {
        f->last_t = t; f->last_lat = lat; f->last_lon = lon;
        return 1;
    }
    return 0;
}
