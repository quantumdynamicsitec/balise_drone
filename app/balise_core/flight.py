"""Detection decollage / atterrissage et regle d'emission (3 s ou 30 m). Miroir de firmware/src/flight.c."""
import math

IDLE, FLYING = 0, 1


def distance_m(lat1, lon1, lat2, lon2):
    """Distance equirectangulaire (suffisante a l'echelle de 30 m)."""
    k = 111194.9266
    dx = (lon2 - lon1) * k * math.cos(math.radians((lat1 + lat2) / 2))
    dy = (lat2 - lat1) * k
    return math.hypot(dx, dy)


class Flight:
    def __init__(self, period_ms=3000, distance=30.0, to_speed=3.0, to_height=5.0, to_vz=1.0, land_hold_s=30):
        self.period_ms, self.distance = period_ms, distance
        self.to_speed, self.to_height, self.to_vz = to_speed, to_height, to_vz
        self.land_hold_ms = land_hold_s * 1000
        self.state = IDLE
        self._speed_since = None
        self._vz_since = None
        self._still_since = None
        self._last_t = None
        self._last_pos = None

    def update(self, t_ms, lat, lon, speed, height, vz):
        """Un point GNSS valide ; retourne True si une trame doit etre emise."""
        if self.state == IDLE:
            self._speed_since = (self._speed_since if self._speed_since is not None else t_ms) if speed >= self.to_speed else None
            self._vz_since = (self._vz_since if self._vz_since is not None else t_ms) if vz >= self.to_vz else None
            if (height >= self.to_height
                    or (self._speed_since is not None and t_ms - self._speed_since >= 1000)
                    or (self._vz_since is not None and t_ms - self._vz_since >= 1000)):
                self.state = FLYING
                self._still_since = None
                self._last_t, self._last_pos = t_ms, (lat, lon)
                return True
            return False
        # FLYING
        if speed < 1.0 and height < 3.0:
            if self._still_since is None:
                self._still_since = t_ms
            if t_ms - self._still_since >= self.land_hold_ms:
                self.state = IDLE
                self._speed_since = self._vz_since = None
                self._last_t = self._last_pos = None
                return False
        else:
            self._still_since = None
        if (t_ms - self._last_t >= self.period_ms
                or distance_m(*self._last_pos, lat, lon) >= self.distance):
            self._last_t, self._last_pos = t_ms, (lat, lon)
            return True
        return False
