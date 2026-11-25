/* Detection decollage/atterrissage et regle d'emission (3 s ou 30 m). Miroir de app/balise_core/flight.py. */
#ifndef FLIGHT_H
#define FLIGHT_H
#include <stdint.h>

typedef struct {
    uint32_t period_ms;
    double distance_m, to_speed, to_height, to_vz;
    uint32_t land_hold_ms;
    int flying;
    int64_t speed_since, vz_since, still_since, last_t;
    double last_lat, last_lon;
} flight_t;

void flight_init(flight_t *f, uint32_t period_ms, double distance_m, double to_speed,
                 double to_height, double to_vz, uint32_t land_hold_s);
/* Un point GNSS valide ; retourne 1 si une trame doit etre emise. */
int flight_update(flight_t *f, int64_t t_ms, double lat, double lon, double speed, double height, double vz);
double flight_distance_m(double lat1, double lon1, double lat2, double lon2);
#endif
