#!/usr/bin/env python3
"""Se comporte comme Mission Planner vis-à-vis de l'ESP32 de la station sol : affiche l'état et le plan reçu.

  python gcs_check.py COM7                 écoute, affiche les messages d'état, lit et affiche tout plan annoncé
  python gcs_check.py COM7 --validate      (mode validé seulement) écrit le plan lu = VALIDATION
  python gcs_check.py COM7 --reject        (mode validé seulement) efface la mission = REJET
En mode automatique l'ESP32 refuse l'écriture et l'effacement (MISSION_ACK type 14, "lecture seule").
Nécessite : pip install pymavlink pyserial   (le port COM ne doit pas être ouvert par Mission Planner en même temps)
"""
import argparse
import sys
import time

from pymavlink import mavutil

SEV = ["URGENCE", "ALERTE", "CRITIQUE", "ERREUR", "ATTENTION", "NOTICE", "INFO", "DEBUG"]
CMD = {16: "WAYPOINT", 183: "SERVO", 201: "ROI (impact)"}


def read_plan(m):
    m.mav.mission_request_list_send(m.target_system, m.target_component, 0)
    c = m.recv_match(type="MISSION_COUNT", blocking=True, timeout=3)
    if not c:
        return None
    items = []
    for i in range(c.count):
        m.mav.mission_request_int_send(m.target_system, m.target_component, i, 0)
        it = m.recv_match(type="MISSION_ITEM_INT", blocking=True, timeout=3)
        if not it:
            return None
        items.append(it)
    return items


def show(items):
    for it in items:
        extra = f"servo {int(it.param1)} PWM {int(it.param2)}" if it.command == 183 else f"{it.x / 1e7:.7f} {it.y / 1e7:.7f} alt {it.z:.1f} m"
        print(f"   {it.seq:2d}  {CMD.get(it.command, it.command)!s:13s} {extra}")


def write_plan(m, items):
    m.mav.mission_count_send(m.target_system, m.target_component, len(items), 0)
    for k, it in enumerate(items):
        r = m.recv_match(type=["MISSION_REQUEST_INT", "MISSION_ACK"], blocking=True, timeout=3)
        if r is None or r.get_type() == "MISSION_ACK":
            return r
        m.mav.mission_item_int_send(m.target_system, m.target_component, it.seq, it.frame, it.command, 0, 1,
                                    it.param1, it.param2, it.param3, it.param4, it.x, it.y, it.z, 0)
    return m.recv_match(type="MISSION_ACK", blocking=True, timeout=3)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("port")
    ap.add_argument("--baud", type=int, default=115200)
    ap.add_argument("--validate", action="store_true")
    ap.add_argument("--reject", action="store_true")
    ap.add_argument("--duration", type=float, default=0, help="arrête après N secondes (0 = jusqu'à Ctrl+C)")
    a = ap.parse_args()

    m = mavutil.mavlink_connection(a.port, baud=a.baud, source_system=255, source_component=190)
    print("En attente du heartbeat de la station sol...")
    if not m.wait_heartbeat(timeout=10):
        print("Aucun heartbeat : mauvais port, ou la carte n'est pas en rôle station sol.", file=sys.stderr)
        return 2
    print(f"Station sol connectée (système {m.target_system}).")
    end = time.time() + a.duration if a.duration else None
    state = {"done": False}

    def handle_plan():
        items = read_plan(m)
        if not items:
            print("   aucun plan à lire pour le moment")
            return
        print("   plan lu :")
        show(items)
        if state["done"]:
            return
        if a.validate:
            ack = write_plan(m, items)
            print("   validation :", "acceptée" if ack and ack.type == 0 else f"refusée (code {ack.type if ack else '?'}{', lecture seule' if ack and ack.type == 14 else ''})")
            state["done"] = True
        elif a.reject:
            m.mav.mission_clear_all_send(m.target_system, m.target_component, 0)
            ack = m.recv_match(type="MISSION_ACK", blocking=True, timeout=3)
            print("   rejet :", "accepté" if ack and ack.type == 0 else f"refusé (code {ack.type if ack else '?'}{', lecture seule' if ack and ack.type == 14 else ''})")
            state["done"] = True

    handle_plan()                      # un plan arrivé avant la connexion est lisible tout de suite
    while end is None or time.time() < end:
        msg = m.recv_match(type="STATUSTEXT", blocking=True, timeout=0.5)
        if msg is None:
            continue
        print(f"[{SEV[min(msg.severity, 7)]}] {msg.text}")
        if msg.text.startswith("Plan") and ("recu" in msg.text or "en vol" in msg.text):
            handle_plan()
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        pass
