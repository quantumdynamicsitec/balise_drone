#!/usr/bin/env python3
"""Banc d'essai du lien radio avec le code Python du dépôt Cohendrone (profil TUNNEL des ESP32).

Deux commandes, qui utilisent `uav_comms.mavlink_link.MavlinkTunnelPort` et `uav_comms.messages` du dépôt, comme le
fera le programme compagnon embarqué (chantier P du dépôt) :

  send-plan : à lancer sur le PC (ou le Jetson) relié à l'ESP32 DÉTECTEUR. Calcule un plan avec le planificateur de banc de
              ce projet (approach_planner.py), le met en DropPlan (ordre automatique) et l'envoie en TUNNEL. Réémet toutes
              les 2 s tant que le largueur n'a pas répondu (règle du dépôt, docs/07), 10 fois au plus.
  listen    : à lancer sur le PC relié à l'ESP32 LARGUEUR. Affiche chaque message TUNNEL reçu. Avec --accept, répond par un
              PLAN_REPORT « accepté » (ce que fera le Tanker du dépôt), pour fermer la boucle.

Le dépôt se trouve avec --repo-src (dossier src) ou la variable COHENDRONE_SRC. Aucune clé, aucun secret ici : le contrôle
de l'émetteur est fait par le pont de l'ESP32 (voir PROTOCOLE.md).

Exemples (ports série Windows) :
  python tunnel_bench.py --repo-src C:\\...\\Cohendrone-main\\src listen --port COM7 --accept
  python tunnel_bench.py --repo-src C:\\...\\Cohendrone-main\\src send-plan --port COM5 --fire 48.8160 2.1200 --wind-from 250 --wind 6
  python tunnel_bench.py --repo-src ... send-plan --port COM5 --dry-run          (calcule, encode, décode, n'envoie rien)
"""
import argparse
import os
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import approach_planner as ap   # noqa: E402


def load_repo(path):
    src = path or os.environ.get("COHENDRONE_SRC")
    if not src or not os.path.isfile(os.path.join(src, "uav_comms", "messages.py")):
        sys.exit("dépôt Cohendrone introuvable : donner --repo-src <dossier src> ou COHENDRONE_SRC")
    sys.path.insert(0, src)
    os.environ["MAVLINK20"] = "1"
    from uav_comms import messages
    return messages


def build_plan(M, a):
    r = ap.plan_approach(a.fire[0], a.fire[1], a.wind_from, a.wind, a.airspeed, a.height,
                         ground_alt_m=a.ground_alt, drag_factor=a.drag)
    items = r["items"] if isinstance(r, dict) and "items" in r else r
    pts = {k: (i["lat"], i["lon"]) for k, i in zip(("approach", "release", "exit", "impact"), items)}
    cap = ap.bearing_deg(*pts["approach"], *pts["release"])
    vg = max(a.airspeed - a.wind, 0.0)
    return M.DropPlan(
        plan_id=int(time.time()) & 0xFFFFFF, target_id=1, t_calcul_us=int(time.time() * 1e6), validite_s=120,
        etat=M.EtatPlan.ORDRE_AUTO, cap_passe_deg=cap, agl_largage_m=a.height, vitesse_sol_ms=vg, sigma_m=3.0,
        vent_ms=a.wind, vent_vient_de_deg=a.wind_from, feu_deg=tuple(a.fire), largage_deg=pts["release"],
        points_deg=(pts["approach"], pts["exit"]))


def cmd_send(a):
    M = load_repo(a.repo_src)
    plan = build_plan(M, a)
    raw = plan.encode()
    assert M.DropPlan.decode(raw) == M.DropPlan.decode(plan.encode())
    print("plan %d : %d octets, axe %.0f deg, largage %.6f,%.6f" % (plan.plan_id, len(raw), plan.cap_passe_deg, *plan.largage_deg))
    if a.dry_run:
        return 0
    from uav_comms.mavlink_link import MavlinkTunnelPort
    port = MavlinkTunnelPort(a.port, source_system=1, wait_heartbeat_s=a.wait)
    print("lien établi (heartbeat du pair reçu)")
    for n in range(1, 11):
        port.send(plan)
        print("envoi %d/10" % n)
        t0 = time.time()
        while time.time() - t0 < 2.0:
            port.heartbeat(time.time())
            for m in port.poll():
                if isinstance(m, M.PlanReport) and m.ordre_id == plan.plan_id:
                    print("réponse du largueur : %s (%s)" % ("ACCEPTÉ" if m.accepte else "REFUSÉ", m.raison.name))
                    return 0 if m.accepte else 2
                print("reçu :", type(m).__name__)
            time.sleep(0.05)
    print("aucune réponse après 10 envois")
    return 1


def cmd_listen(a):
    M = load_repo(a.repo_src)
    from uav_comms.mavlink_link import MavlinkTunnelPort
    port = MavlinkTunnelPort(a.port, source_system=2, wait_heartbeat_s=a.wait)
    print("lien établi, en écoute (Ctrl+C pour arrêter)")
    while True:
        port.heartbeat(time.time())
        for m in port.poll():
            print(time.strftime("%H:%M:%S"), type(m).__name__, getattr(m, "plan_id", ""))
            if a.accept and isinstance(m, M.DropPlan):      # même réponse à chaque réémission : jamais d'engagement double
                port.send(M.PlanReport(m.plan_id, m.target_id, int(time.time() * 1e6), True, M.RaisonPlan.ACCEPTE,
                                       m.cap_passe_deg, 0.0, m.agl_largage_m,
                                       (m.points_deg[0], m.largage_deg, m.points_deg[-1])))
        time.sleep(0.05)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--repo-src")
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("send-plan")
    s.add_argument("--port", required=True)
    s.add_argument("--fire", nargs=2, type=float, metavar=("LAT", "LON"), default=(48.8160, 2.1200))
    s.add_argument("--wind-from", type=float, default=0.0)
    s.add_argument("--wind", type=float, default=0.0)
    s.add_argument("--airspeed", type=float, default=18.0)
    s.add_argument("--height", type=float, default=30.0)
    s.add_argument("--ground-alt", type=float, default=0.0)
    s.add_argument("--drag", type=float, default=0.0)
    s.add_argument("--wait", type=float, default=15.0, help="attente du heartbeat du pair, secondes")
    s.add_argument("--dry-run", action="store_true")
    s.set_defaults(fn=cmd_send)
    l = sub.add_parser("listen")
    l.add_argument("--port", required=True)
    l.add_argument("--accept", action="store_true")
    l.add_argument("--wait", type=float, default=15.0)
    l.set_defaults(fn=cmd_listen)
    a = p.parse_args()
    try:
        return a.fn(a)
    except KeyboardInterrupt:
        return 0


if __name__ == "__main__":
    sys.exit(main())
