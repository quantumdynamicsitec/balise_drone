#!/usr/bin/env python3
"""Décodeur de DROP_PLAN et client de mission (lot L5) contre le code Python réel du dépôt Cohendrone et pymavlink.

  python3 test/test_drop_repo.py <drop_stdio> [dossier src du dépôt]      (ou variable COHENDRONE_SRC)

Sans le dépôt, le test est ignoré (code de sortie 0), comme test_tunnel_repo.py.
"""
import os, subprocess, sys, struct

def find_repo():
    for c in (sys.argv[2] if len(sys.argv) > 2 else None, os.environ.get("COHENDRONE_SRC")):
        if c and os.path.isdir(os.path.join(c, "uav_comms")):
            return c
    return None

repo = find_repo()
if not repo:
    print("dépôt Cohendrone introuvable (COHENDRONE_SRC ou argument) : test ignoré")
    sys.exit(0)
sys.path.insert(0, repo)
from uav_comms.messages import DropPlan, EtatPlan  # noqa: E402
from pymavlink.dialects.v20 import common as mav   # noqa: E402

EXE = sys.argv[1]
LAT, LON = 48.8100000, 2.1100000        # centre de zone d'essai
fails = []

def plan(**kw):
    base = dict(plan_id=7, target_id=3, t_calcul_us=1_000_000_000, validite_s=30.0, etat=EtatPlan.ORDRE_AUTO,
                cap_passe_deg=95.5, agl_largage_m=20.0, vitesse_sol_ms=15.0, sigma_m=2.5, vent_ms=3.0, vent_vient_de_deg=210.0,
                feu_deg=(LAT + 0.0004, LON + 0.0003), largage_deg=(LAT + 0.0003, LON + 0.0002),
                points_deg=((LAT, LON), (LAT + 0.0001, LON + 0.0001), (LAT + 0.0002, LON + 0.0002), (LAT + 0.0004, LON + 0.0004)))
    base.update(kw)
    return DropPlan(**base)

def run(raw, now_us=1_005_000_000, clock=1, radius=300, last=-1):
    line = f"{raw.hex()} {now_us} {clock} {radius} {int(LAT*1e7)} {int(LON*1e7)} {last}\n"
    out = subprocess.run([EXE], input=line, capture_output=True, text=True, timeout=10).stdout.splitlines()
    return {l.split()[0]: l.split()[1:] for l in out if not l.startswith("FRAME")}, [l.split()[1] for l in out if l.startswith("FRAME")]

def check(name, cond, extra=""):
    if not cond:
        fails.append(name)
        print("ECHEC :", name, extra)

# 1. ordre valide : accepté, mission complète décodée par pymavlink
r, frames = run(plan().encode())
check("décodage", r["DECODE"] == ["0"], r)
check("acceptation", r["ACCEPT"] == ["0"], r)
check("conversion", r["PLAN"][0] == "0" and r["PLAN"][1] == "7" and r["PLAN"][2] == "6", r)   # 3 points de vol + largage + sortie + impact
mp = mav.MAVLink(None, srcSystem=0)
msgs = []
for f in frames:
    for m in mp.parse_buffer(bytes.fromhex(f)) or []:
        msgs.append(m)
types = [m.get_type() for m in msgs]
check("COUNT puis éléments puis rien d'autre", types[0] == "MISSION_COUNT" and set(types[1:]) == {"MISSION_ITEM_INT"}, types)
if msgs:
    cnt = msgs[0]
    items = [m for m in msgs if m.get_type() == "MISSION_ITEM_INT"]
    check("nombre d'éléments annoncé = envoyé", cnt.count == len(items), (cnt.count, len(items)))
    check("cible autopilote", cnt.target_system == 2 and cnt.target_component == 1)
    cmds = [i.command for i in items]
    # 0 départ, 3 points de vol (n-1), largage + servo ouvert, sortie, servo fermé, RTL
    check("séquence des commandes", cmds == [16, 16, 16, 16, 16, 183, 16, 183, 20], cmds)
    check("servo ouvert puis fermé", (items[5].param1, items[5].param2) == (5.0, 1900.0) and (items[7].param1, items[7].param2) == (5.0, 1100.0))
    check("point de largage", abs(items[4].x - int((LAT + 0.0003) * 1e7)) <= 1 and abs(items[4].y - int((LON + 0.0002) * 1e7)) <= 1, (items[4].x, items[4].y))
    check("hauteur 20 m relative", abs(items[1].z - 20.0) < 0.11 and items[1].frame == 6, (items[1].z, items[1].frame))
    check("séquences consécutives", [i.seq for i in items] == list(range(len(items))))
    check("sysid du véhicule, composant 191", all(m.get_srcSystem() == 2 and m.get_srcComponent() == 191 for m in msgs))
    check("état terminé", r["STATE"][0] == "2", r["STATE"])

# 2. refus
def refused(name, raw, code, **kw):
    rr, fr = run(raw, **kw)
    ok = (rr.get("DECODE") == ["0"] and rr.get("ACCEPT") == [str(code)] and not fr) if code < 0 and code <= -10 else rr.get("DECODE") == [str(code)]
    check(name, ok, rr)

refused("proposition jamais exécutée", plan(etat=EtatPlan.PROPOSE).encode(), -10)
refused("rejeu refusé", plan().encode(), -11, last=7)
refused("plan plus ancien refusé", plan(plan_id=5).encode(), -11, last=7)
refused("pas d'horloge commune", plan().encode(), -12, clock=0)
refused("périmé", plan().encode(), -13, now_us=1_000_000_000 + 31_000_000)
refused("daté du futur", plan().encode(), -14, now_us=1_000_000_000 - 3_000_000)
refused("zone non renseignée", plan().encode(), -15, radius=0)
refused("hors zone", plan().encode(), -16, radius=20)
refused("trop haut (30 m)", plan(agl_largage_m=31.0).encode(), -17)
refused("hauteur nulle", plan(agl_largage_m=0.0).encode(), -17)
bad = bytearray(plan().encode()); bad[40] ^= 0x01
refused("CRC abîmé", bytes(bad), -2)
refused("trame tronquée", plan().encode()[:-1], -1)
ok_edge, _ = run(plan(t_calcul_us=1_005_000_000 + 1_500_000).encode())
check("heure future tolérée jusqu'à 2 s", ok_edge["ACCEPT"] == ["0"], ok_edge)

print("DROP_PLAN et mission : %d contrôle(s) en échec" % len(fails) if fails else "test_drop_repo : OK")
sys.exit(1 if fails else 0)
