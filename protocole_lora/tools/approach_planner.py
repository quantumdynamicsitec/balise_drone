#!/usr/bin/env python3
"""Planificateur d'approche du drone 1 : calcule le plan de largage à partir de la position du feu.

Entrées : position du feu, vent (direction d'où il vient, vitesse), vitesse air de l'avion, hauteur de largage.
Sortie : une liste de points (waypoint d'approche, point de largage, waypoint de sortie, point d'impact),
et la ligne de commande à envoyer à l'ESP32 du détecteur :
    PLAN,<n>,<genre>,<lat>,<lon>,<alt_m>,<genre>,...      genre : 0 waypoint, 1 largage, 2 impact

Modèle (volontairement simple, à étalonner par des largages d'essai) :
  - l'avion arrive face au vent : vitesse sol = vitesse air - vent ;
  - l'eau part avec la vitesse sol de l'avion et tombe pendant t = sqrt(2 h / g), sans traînée ;
  - drag_factor (0 à 1) mélange ce déplacement avec celui d'une chute emportée par le vent seul
    (0 = pas de traînée, 1 = l'eau est immédiatement ralentie jusqu'à la vitesse du vent) ;
  - point de largage = point d'impact reculé du déplacement horizontal de l'eau, sur l'axe d'approche.
Géométrie plane locale : valable sur quelques kilomètres.

ATTENTION, ce programme est le planificateur de banc de ce projet, pas celui de l'équipe. Le dépôt Cohendrone a le sien
(src/uav_mission/plan_largage.py, `planifier_largage`, ADR-0085 et ADR-0089), qui choisit l'axe de passe, tient compte du
rayon de virage, appelle `Tanker.compute_solution` pour le point de largage et REFUSE un plan qui sort de la zone de vol
(50 x 100 m à l'épreuve). Celui-ci ne connaît ni zone, ni rayon de virage : ses points peuvent sortir de la zone.
Distances par défaut = celles du dépôt (ParametresLargage : finale 260 m avant le point de largage, sortie 120 m après).
Sur le Jetson, c'est `planifier_largage` qui doit tourner ; ce fichier ne sert qu'à essayer le lien radio sans lui.
"""
import argparse
import math
import sys

EARTH_R = 6371000.0
G = 9.80665
WAYPOINT, RELEASE, IMPACT = 0, 1, 2
MIN_GROUND_SPEED = 5.0   # m/s : en dessous, le calcul n'a plus de sens (vent trop fort face à l'avion)


class PlanError(ValueError):
    pass


def _offset(lat, lon, east, north):
    dlat = math.degrees(north / EARTH_R)
    dlon = math.degrees(east / (EARTH_R * math.cos(math.radians(lat))))
    return lat + dlat, lon + dlon


def plan_approach(fire_lat, fire_lon, wind_from_deg, wind_speed_ms, airspeed_ms, release_agl_m, *,
                  ground_alt_m=0.0, approach_len_m=260.0, exit_len_m=120.0, cruise_agl_m=None, drag_factor=0.0):
    """Renvoie une liste de dictionnaires {kind, lat, lon, alt_m} dans l'ordre de vol (l'impact en dernier)."""
    if not (-90.0 < fire_lat < 90.0 and -180.0 <= fire_lon <= 180.0):
        raise PlanError("coordonnees du feu invalides")
    if release_agl_m <= 0:
        raise PlanError("la hauteur de largage doit etre positive")
    if wind_speed_ms < 0 or airspeed_ms <= 0:
        raise PlanError("vitesses invalides")
    if not 0.0 <= drag_factor <= 1.0:
        raise PlanError("drag_factor doit etre entre 0 et 1")
    ground_speed = airspeed_ms - wind_speed_ms          # face au vent
    if ground_speed < MIN_GROUND_SPEED:
        raise PlanError(f"vitesse sol trop faible ({ground_speed:.1f} m/s) : vent trop fort pour une approche face au vent")

    heading = math.radians(wind_from_deg % 360.0)       # on vole vers l'endroit d'où vient le vent
    ue, un = math.sin(heading), math.cos(heading)

    fall_time = math.sqrt(2.0 * release_agl_m / G)
    wind_along = -wind_speed_ms                          # composante du vent le long de la trajectoire (face au vent : négative)
    drift = fall_time * ((1.0 - drag_factor) * ground_speed + drag_factor * wind_along)

    release_alt = ground_alt_m + release_agl_m
    cruise_alt = release_alt if cruise_agl_m is None else ground_alt_m + cruise_agl_m

    def point(dist_along):                               # distance le long de l'axe, 0 = impact
        return _offset(fire_lat, fire_lon, ue * dist_along, un * dist_along)

    r_lat, r_lon = point(-drift)
    a_lat, a_lon = point(-drift - approach_len_m)
    e_lat, e_lon = point(exit_len_m)
    return [
        {"kind": WAYPOINT, "lat": a_lat, "lon": a_lon, "alt_m": cruise_alt},
        {"kind": RELEASE, "lat": r_lat, "lon": r_lon, "alt_m": release_alt},
        {"kind": WAYPOINT, "lat": e_lat, "lon": e_lon, "alt_m": cruise_alt},
        {"kind": IMPACT, "lat": fire_lat, "lon": fire_lon, "alt_m": ground_alt_m},
    ]


def to_pi_line(items):
    if not 2 <= len(items) <= 12:
        raise PlanError("un plan contient de 2 a 12 points")
    parts = ["PLAN", str(len(items))]
    for it in items:
        parts += [str(it["kind"]), f"{it['lat']:.7f}", f"{it['lon']:.7f}", f"{it['alt_m']:.1f}"]
    return ",".join(parts)


def from_pi_line(line):
    f = line.strip().split(",")
    if f[0] != "PLAN":
        raise PlanError("ligne inconnue")
    n = int(f[1])
    if len(f) != 2 + 4 * n:
        raise PlanError("nombre de champs incoherent")
    return [{"kind": int(f[2 + 4 * i]), "lat": float(f[3 + 4 * i]), "lon": float(f[4 + 4 * i]), "alt_m": float(f[5 + 4 * i])} for i in range(n)]


def distance_m(lat1, lon1, lat2, lon2):
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dphi, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dphi / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(a))


def bearing_deg(lat1, lon1, lat2, lon2):
    p1, p2, dl = math.radians(lat1), math.radians(lat2), math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--fire", nargs=2, type=float, metavar=("LAT", "LON"), required=True)
    ap.add_argument("--wind-from", type=float, default=0.0, help="direction d'où vient le vent, degrés")
    ap.add_argument("--wind", type=float, default=0.0, help="vitesse du vent, m/s")
    ap.add_argument("--airspeed", type=float, default=18.0, help="vitesse air de l'avion, m/s")
    ap.add_argument("--height", type=float, default=30.0, help="hauteur de largage au-dessus du sol, m")
    ap.add_argument("--ground-alt", type=float, default=0.0, help="altitude du sol au feu, relative au décollage, m")
    ap.add_argument("--drag", type=float, default=0.0, help="drag_factor, 0 à 1")
    ap.add_argument("--serial", help="port série de l'ESP32 détecteur (ex. COM5) : envoie le plan et attend OK/FAIL")
    ap.add_argument("--baud", type=int, default=115200)
    a = ap.parse_args()
    try:
        items = plan_approach(a.fire[0], a.fire[1], a.wind_from, a.wind, a.airspeed, a.height,
                              ground_alt_m=a.ground_alt, drag_factor=a.drag)
    except PlanError as e:
        print("Erreur :", e, file=sys.stderr)
        return 2
    names = {WAYPOINT: "waypoint", RELEASE: "largage", IMPACT: "impact"}
    for it in items:
        print(f"{names[it['kind']]:9s} {it['lat']:.7f} {it['lon']:.7f} alt {it['alt_m']:.1f} m")
    line = to_pi_line(items)
    print(line)
    if a.serial:
        import time
        import serial  # pyserial
        with serial.Serial(a.serial, a.baud, timeout=0.2) as ser:
            time.sleep(1.5)
            ser.reset_input_buffer()
            ser.write((line + "\n").encode("ascii"))
            end = time.time() + 30
            while time.time() < end:
                raw = ser.readline().decode("ascii", errors="replace").strip()
                if raw:
                    print("<-", raw)
                    if raw.startswith(("OK", "FAIL", "ERR")):
                        return 0 if raw.startswith("OK") else 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
