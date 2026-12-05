#!/usr/bin/env python3
"""Vérifie le serveur MAVLink (code C) avec pymavlink, une implémentation indépendante.
Si un CRC_EXTRA, un ordre de champs ou une longueur était faux, pymavlink rejetterait les trames
(BAD_DATA) ou lirait des valeurs absurdes. Usage : python3 test_mav_pymavlink.py <chemin de mav_stdio>
Nécessite : pip install pymavlink"""
import os, queue, subprocess, sys, threading, time
from pymavlink.dialects.v20 import common as m2
from pymavlink.dialects.v10 import common as m1

BIN = sys.argv[1]
fails = 0
def check(cond, msg):
    global fails
    if not cond:
        print("ECHEC :", msg); fails += 1

class Gcs:
    def __init__(self, plan=True, env=None):
        e = dict(os.environ); e.update(env or {})
        self.p = subprocess.Popen([BIN] + (["--plan"] if plan else []), stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE, env=e)
        self.mav = m2.MAVLink(None, srcSystem=255, srcComponent=190)
        self.mav.robust_parsing = True
        self.q, self.err, self.bad = queue.Queue(), queue.Queue(), 0
        self.log = []
        threading.Thread(target=self._rd, daemon=True).start()
        threading.Thread(target=self._er, daemon=True).start()
    def _rd(self):
        while True:
            b = self.p.stdout.read(1)
            if not b: return
            for msg in (self.mav.parse_buffer(b) or []):
                if msg.get_type() == "BAD_DATA": self.bad += 1
                else: self.q.put(msg)
    def _er(self):
        for line in self.p.stderr: self.err.put(line.decode().strip())
    def send(self, msg, mav=None):
        self.p.stdin.write(msg.pack(mav or self.mav)); self.p.stdin.flush()
    def wait(self, typ, timeout=2.0, pred=None):
        end = time.time() + timeout
        while time.time() < end:
            try: msg = self.q.get(timeout=0.05)
            except queue.Empty: continue
            self.log.append(msg)
            if msg.get_type() == typ and (pred is None or pred(msg)): return msg
        return None
    def status(self, needle, timeout=1.0):
        """Cherche un STATUSTEXT contenant needle, y compris parmi les messages déjà reçus."""
        for msg in self.log:
            if msg.get_type() == "STATUSTEXT" and needle.lower() in msg.text.lower(): return msg
        return self.wait("STATUSTEXT", timeout, lambda m: needle.lower() in m.text.lower())
    def drain(self, t=0.3):
        end = time.time() + t
        while time.time() < end:
            try: self.log.append(self.q.get(timeout=0.05))
            except queue.Empty: pass
    def stderr_line(self, prefix, timeout=1.5):
        end = time.time() + timeout
        while time.time() < end:
            try: l = self.err.get(timeout=0.05)
            except queue.Empty: continue
            if l.startswith(prefix): return l
        return None
    def close(self): self.p.stdin.close(); self.p.wait(timeout=3)

def item_int(seq, cmd, frame, x, y, z, p1=0, p2=0, p3=0, p4=0):
    return m2.MAVLink_mission_item_int_message(3, 1, seq, frame, cmd, 0, 1, p1, p2, p3, p4, x, y, z, 0)

def read_mission(g, use_int=True):
    g.send(g.mav.mission_request_list_encode(3, 1, 0))
    c = g.wait("MISSION_COUNT")
    if not c: return None
    items = []
    for i in range(c.count):
        if use_int: g.send(g.mav.mission_request_int_encode(3, 1, i, 0))
        else:       g.send(g.mav.mission_request_encode(3, 1, i, 0))
        it = g.wait("MISSION_ITEM_INT" if use_int else "MISSION_ITEM")
        if not it: return None
        items.append(it)
    return items

def write_mission(g, items):
    g.send(g.mav.mission_count_encode(3, 1, len(items), 0))
    for k, it in enumerate(items):
        r = g.wait("MISSION_REQUEST_INT")
        if not r or r.seq != k: return None
        g.send(it)
    return g.wait("MISSION_ACK")

# ---- 1. heartbeat, capacités, paramètres, commandes ----
g = Gcs()
hb = g.wait("HEARTBEAT", 2.5)
check(hb is not None and hb.type == 1 and hb.autopilot == 0 and hb.get_srcSystem() == 3, "heartbeat de vehicule a voilure fixe, sysid 3, autopilote generique")
st = g.status("Plan 1 recu")
check(st is not None and st.severity == 4, "message d'etat annoncant le plan (« lire les WPs »)")
g.send(g.mav.command_long_encode(3, 1, 520, 0, 1, 0, 0, 0, 0, 0, 0))
ack = g.wait("COMMAND_ACK"); ver = g.wait("AUTOPILOT_VERSION")
check(ack is not None and ack.result == 0, "ack de la demande de capacites")
check(ver is not None and (ver.capabilities & 4) and (ver.capabilities & 8192), "capacites MISSION_INT et MAVLINK2 annoncees")
g.send(g.mav.command_long_encode(3, 1, 400, 0, 1, 0, 0, 0, 0, 0, 0))     # armement
ack = g.wait("COMMAND_ACK")
check(ack is not None and ack.command == 400 and ack.result == 3, "armement refuse (MAV_RESULT_UNSUPPORTED)")
g.send(g.mav.param_request_list_encode(3, 1))
pv = g.wait("PARAM_VALUE")
check(pv is not None and pv.param_count == 1 and pv.param_id == "SYSID_THISMAV" and pv.param_value == 3.0, "parametre SYSID_THISMAV")

# ---- 2. lecture de la mission ----
items = read_mission(g)
check(items is not None and len(items) == 7, "mission lue : 7 elements (home + 3 WP + largage 2 + impact 1... voir plan)")
if items and len(items) == 7:
    check(items[0].seq == 0 and items[0].command == 16 and items[0].frame == 0 and items[0].x == 488100000, "seq 0 = home (frame 0) copie du premier point")
    check(items[1].command == 16 and items[1].frame == 3 and items[1].x == 488100000 and items[1].y == 21100000 and abs(items[1].z - 80.0) < 1e-3, "waypoint 1")
    check(items[3].command == 16 and abs(items[3].z - 30.0) < 1e-3 and items[3].x == 488140000, "point de largage (NAV_WAYPOINT, 30 m)")
    check(items[4].command == 183 and items[4].param1 == 7.0 and items[4].param2 == 2000.0, "DO_SET_SERVO servo 7, PWM 2000")
    check(items[6].command == 201 and items[6].param1 == 3.0 and items[6].x == 488150000 and items[6].y == 21125000, "impact en DO_SET_ROI")
    check(items[1].current == 0 and items[0].current == 1 and items[1].autocontinue == 1, "drapeaux current/autocontinue")
fl = read_mission(g, use_int=False)
if fl and len(fl) == 7:
    check(abs(fl[1].x - 48.81) < 1e-5 and abs(fl[1].y - 2.11) < 1e-5, "variante MISSION_ITEM (flottants) : coordonnees en degres")
else:
    check(False, "lecture avec MISSION_REQUEST (flottants)")
g.send(g.mav.mission_request_int_encode(3, 1, 99, 0))
a = g.wait("MISSION_ACK")
check(a is not None and a.type == 13, "sequence hors limites : MAV_MISSION_INVALID_SEQUENCE")
g.send(g.mav.mission_request_list_encode(3, 1, 1))                       # liste de barrieres
c = g.wait("MISSION_COUNT")
check(c is not None and c.count == 0 and c.mission_type == 1, "liste de barrieres vide")

# ---- 3. validation : l'operateur corrige l'altitude de largage puis ecrit ----
if items and len(items) == 7:
    w = []
    for it in items:
        z = 35.0 if it.seq == 3 else it.z
        w.append(item_int(it.seq, it.command, it.frame, it.x, it.y, z, it.param1, it.param2, it.param3, it.param4))
    ack = write_mission(g, w)
    check(ack is not None and ack.type == 0, "Write WPs accepte (MAV_MISSION_ACCEPTED)")
    line = g.stderr_line("PLAN_FROM_GCS")
    check(line is not None and "1:488140000:21120000:350" in line and line.startswith("PLAN_FROM_GCS 1 5"), "la logique reseau recoit le plan corrige (largage a 35 m) : " + str(line))
    st = g.status("VALIDE")
    check(st is not None and st.severity == 2, "message critique « plan valide »")

# ---- 4. refus ----
bad = [item_int(0, 16, 0, 488100000, 21100000, 0), item_int(1, 22, 3, 488100000, 21100000, 50.0), item_int(2, 16, 3, 488110000, 21110000, 50.0)]
ack = write_mission(g, bad)
check(ack is not None and ack.type == 3, "commande TAKEOFF refusee (UNSUPPORTED)")
bad = [item_int(0, 16, 0, 488100000, 21100000, 0), item_int(1, 16, 0, 488100000, 21100000, 50.0)]
ack = write_mission(g, bad)
check(ack is not None and ack.type == 2, "altitude absolue refusee (UNSUPPORTED_FRAME)")
bad = [item_int(0, 16, 0, 488100000, 21100000, 0), item_int(1, 16, 3, 488100000, 21100000, 50.0), item_int(2, 16, 3, 488110000, 21110000, 50.0)]
ack = write_mission(g, bad)
check(ack is not None and ack.type == 1, "mission sans largage ni impact refusee")
st = g.status("Plan refuse")
check(st is not None, "raison du refus affichee")

# ---- 5. timeout d'ecriture : la demande est repetee ----
g.send(g.mav.mission_count_encode(3, 1, 3, 0))
r1 = g.wait("MISSION_REQUEST_INT"); r2 = g.wait("MISSION_REQUEST_INT", 1.6)
check(r1 is not None and r2 is not None and r2.seq == 0, "demande de l'element 0 repetee apres 1 s sans reponse")

# ---- 6. robustesse des trames ----
g.drain(0.2)
raw = g.mav.mission_request_list_encode(3, 1, 0).pack(g.mav)
g.p.stdin.write(bytes([0x00, 0x11, 0x22]) + raw); g.p.stdin.flush()
check(g.wait("MISSION_COUNT") is not None, "trame precedee de bruit : acceptee")
corrupt = bytearray(raw); corrupt[-1] ^= 0xFF
g.p.stdin.write(bytes(corrupt)); g.p.stdin.flush()
check(g.wait("MISSION_COUNT", 0.6) is None, "trame au CRC invalide : ignoree")
v1 = m1.MAVLink(None, srcSystem=255, srcComponent=190)
g.p.stdin.write(v1.mission_request_list_encode(3, 1).pack(v1)); g.p.stdin.flush()
check(g.wait("MISSION_COUNT") is not None, "requete MAVLink 1 comprise")
g.send(g.mav.mission_request_list_encode(9, 1, 0))
check(g.wait("MISSION_COUNT", 0.6) is None, "requete destinee a un autre vehicule : ignoree")

# ---- 7. rejet ----
g.send(g.mav.mission_clear_all_encode(3, 1, 0))
a = g.wait("MISSION_ACK")
check(a is not None and a.type == 0, "Clear : accuse")
check(g.stderr_line("PLAN_REJECTED") is not None, "la logique reseau est prevenue du rejet")
g.send(g.mav.mission_request_list_encode(3, 1, 0))
c = g.wait("MISSION_COUNT")
check(c is not None and c.count == 0, "plus aucun plan apres le rejet")
g.send(g.mav.mission_count_encode(3, 1, 2, 0))
a = g.wait("MISSION_ACK")
check(a is not None and a.type == 1, "ecriture sans plan en attente : refusee")
check(g.bad == 0, "aucune trame invalide du point de vue de pymavlink (CRC, longueurs)")
g.close()

# ---- 8. reseau occupe ----
g = Gcs(env={"MAV_BUSY": "1"})
items = read_mission(g)
if items:
    w = [item_int(it.seq, it.command, it.frame, it.x, it.y, it.z, it.param1, it.param2, it.param3, it.param4) for it in items]
    ack = write_mission(g, w)
    check(ack is not None and ack.type == 1, "plan non pris en charge par le reseau : MISSION_ACK en erreur")
    check(g.status("impossible") is not None, "message « envoi impossible »")
else:
    check(False, "lecture du plan (reseau occupe)")
check(g.bad == 0, "aucune trame invalide (2e session)")
g.close()

# ---- 9. serveur sans plan ----
g = Gcs(plan=False)
g.send(g.mav.mission_request_list_encode(3, 1, 0))
c = g.wait("MISSION_COUNT", 3.0)
check(c is not None and c.count == 0, "sans plan : mission vide")
g.close()

# ---- 10. lecture seule (mode automatique) ----
g = Gcs(env={"MAV_RO": "1"})
check(g.status("lecture seule") is not None, "message d'etat : plan en vol, lecture seule")
items = read_mission(g)
check(items is not None and len(items) > 0, "lecture seule : le plan reste consultable")
if items:
    w = [item_int(it.seq, it.command, it.frame, it.x, it.y, it.z, it.param1, it.param2, it.param3, it.param4) for it in items]
    g.send(g.mav.mission_count_encode(3, 1, len(w), 0))
    a = g.wait("MISSION_ACK")
    check(a is not None and a.type == 14, "lecture seule : ecriture refusee (MAV_MISSION_DENIED)")
    check(g.wait("MISSION_REQUEST_INT", 0.5) is None, "lecture seule : le serveur ne demande aucun point")
g.send(g.mav.mission_clear_all_encode(3, 1, 0))
a = g.wait("MISSION_ACK")
check(a is not None and a.type == 14, "lecture seule : effacement refuse")
check(g.stderr_line("PLAN_REJECTED", 0.5) is None and g.stderr_line("PLAN_FROM_GCS", 0.2) is None, "lecture seule : la logique reseau n'est jamais sollicitee")
items = read_mission(g)
check(items is not None and len(items) > 0, "lecture seule : le plan est toujours la apres la tentative d'effacement")
check(g.bad == 0, "aucune trame invalide (lecture seule)")
g.close()

print("Tests pymavlink : OK" if fails == 0 else f"{fails} echec(s)")
sys.exit(1 if fails else 0)
