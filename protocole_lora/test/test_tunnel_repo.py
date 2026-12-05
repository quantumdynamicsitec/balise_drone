#!/usr/bin/env python3
"""Le code Python du dépôt Cohendrone contre le pont TUNNEL de ce projet.

Le dépôt fait parler les deux calculateurs compagnons avec `uav_comms.mavlink_link.MavlinkTunnelPort` et les messages
de `uav_comms.messages` (DROP_PLAN de 114 octets, PLAN_REPORT, ...). Ici, ces classes, telles quelles, écrivent et lisent
sur deux ports série virtuels (pty) branchés sur le banc C (nœuds maillés + radio simulée avec pertes) : si une trame
sortait différente de celle qui est entrée, ou si le port attendait un heartbeat qui ne vient pas, le test échouerait.

Usage : test_tunnel_repo.py <binaire tunnel_stdio> [dossier src du dépôt]
Le dossier du dépôt peut aussi venir de COHENDRONE_SRC. Sans lui, le test est ignoré (code de sortie 0).
"""
import os, pty, select, subprocess, sys, threading, time, tty

HERE = os.path.dirname(os.path.abspath(__file__))


def find_repo_src():
    cands = [sys.argv[2] if len(sys.argv) > 2 else None, os.environ.get("COHENDRONE_SRC")]
    root = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
    for base in (os.path.join(HERE, "..", ".."), os.path.join(HERE, "..", "..", ".."), root):
        cands += [os.path.join(base, "Cohendrone-main", "src"), os.path.join(base, "Cohendrone", "src")]
    for c in cands:
        if c and os.path.isfile(os.path.join(c, "uav_comms", "messages.py")):
            return os.path.abspath(c)
    return None


SRC = find_repo_src()
if SRC is None:
    print("dépôt Cohendrone introuvable (COHENDRONE_SRC ou argument) : test ignoré")
    sys.exit(0)
sys.path.insert(0, SRC)
os.environ["MAVLINK20"] = "1"
try:
    import pymavlink  # noqa: F401
except ImportError:
    print("pymavlink absent : test ignoré")
    sys.exit(0)

from uav_comms import messages as M            # noqa: E402
from uav_comms.mavlink_link import MavlinkTunnelPort   # noqa: E402
from pymavlink import mavutil                  # noqa: E402

failures = []


def check(cond, what):
    print(("  ok   " if cond else "  ECHEC ") + what)
    if not cond:
        failures.append(what)


class Bench:
    """Le banc C, piloté en temps réel (1 s virtuelle = 1 s réelle) pour que les attentes de pymavlink aient un sens."""

    def __init__(self, exe, mode):
        self.p = subprocess.Popen([exe, str(mode), "1", "4242"], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True, bufsize=1)
        self.master, self.slave, self.path = {}, {}, {}
        for node in (1, 2, 3):
            m, s = pty.openpty()
            tty.setraw(s)
            self.master[node], self.slave[node], self.path[node] = m, s, os.ttyname(s)
        self.lock = threading.Lock()
        self.run = True
        self.t = threading.Thread(target=self.pump, daemon=True)
        self.t.start()

    def cmd(self, line):
        with self.lock:
            self.p.stdin.write(line + "\n"); self.p.stdin.flush()
            out = []
            while True:
                r = self.p.stdout.readline()
                if not r or r.strip() == "OK":
                    break
                out.append(r.strip())
            return out

    def pump(self):
        while self.run:
            for node, m in self.master.items():
                while select.select([m], [], [], 0)[0]:
                    data = os.read(m, 4096)
                    if not data:
                        break
                    self.cmd("U %d %s" % (node, data.hex()))
            for r in self.cmd("T 20"):
                _, node, hexs = r.split()
                os.write(self.master[int(node)], bytes.fromhex(hexs))
            time.sleep(0.02)

    def stats(self):
        out = {}
        for r in self.cmd("?"):
            f = r.split()
            out[int(f[1])] = dict(zip(("tx_ok", "tx_refused", "tx_busy", "rx_delivered", "rx_refused", "other", "last"), map(int, f[2:])))
        return out

    def close(self):
        self.run = False
        self.t.join(timeout=2)
        try:
            self.p.stdin.write("Q\n"); self.p.stdin.flush()
        except Exception:
            pass
        self.p.wait(timeout=5)


def wait_for(port, pred, timeout_s):
    t0 = time.time()
    got = []
    while time.time() - t0 < timeout_s:
        got += [m for m in port.poll() if pred(m)]
        if got:
            return got
        time.sleep(0.05)
    return got


def sample_plan(plan_id=11, etat=M.EtatPlan.ORDRE_AUTO, n=8):
    pts = tuple((48.8160 + 0.0004 * i, 2.1200 + 0.0003 * i) for i in range(n))
    return M.DropPlan(plan_id=plan_id, target_id=3, t_calcul_us=1_700_000_000_000_000, validite_s=120, etat=etat,
                      cap_passe_deg=250.0, agl_largage_m=30.0, vitesse_sol_ms=12.0, sigma_m=2.5, vent_ms=6.0,
                      vent_vient_de_deg=250.0, feu_deg=(48.8160, 2.1200), largage_deg=(48.8165, 2.1188), points_deg=pts)


def main():
    exe = sys.argv[1]

    # 0. La table de tailles du pont doit rester celle du dépôt
    sizes = {
        32768: len(M.FireTarget(1, 0, 48.0, 2.0).encode()), 32769: len(M.TargetAck(1, 0).encode()),
        32770: len(M.DropIntent(1, 0, 48.0, 2.0).encode()), 32771: len(M.DropReport(1, 0, 48.0, 2.0).encode()),
        32774: len(M.PlanReport(1, 1, 0, True, M.RaisonPlan.ACCEPTE, 0, 0, 30, ((0, 0), (0, 0), (0, 0))).encode()),
        32775: len(sample_plan().encode()),
        32776: len(M.PlanDecision(1, 1, 0, M.Decision.ANNULER).encode()),
    }
    check(sizes == {32768: 34, 32769: 10, 32770: 26, 32771: 26, 32774: 50, 32775: 114, 32776: 19},
          "tailles des payloads du dépôt = table du pont %s" % sizes)

    b = Bench(exe, 1)       # mode automatique
    try:
        # 1. Les ports du dépôt se connectent : le pont doit fournir le HEARTBEAT du pair
        a = MavlinkTunnelPort(b.path[1], source_system=1, wait_heartbeat_s=15)
        c = MavlinkTunnelPort(b.path[2], source_system=2, wait_heartbeat_s=15)
        # (le HEARTBEAT du pont est celui d'un calculateur de bord, pas d'un autopilote : pymavlink ne s'y "verrouille" pas,
        #  target_system reste 0 = diffusion, ce qui convient à TUNNEL ; on lit donc le sysid de l'émetteur directement)
        ha = a._conn.recv_match(type="HEARTBEAT", blocking=True, timeout=4)
        hc = c._conn.recv_match(type="HEARTBEAT", blocking=True, timeout=4)
        check(ha is not None and hc is not None and ha.get_srcSystem() == 2 and hc.get_srcSystem() == 1,
              "heartbeat du pair : le SCOUT voit le sysid 2, le TANKER le sysid 1")

        # 2. Ordre automatique : DROP_PLAN complet de 8 points, SCOUT -> TANKER
        plan = sample_plan()
        a.send(plan)
        got = wait_for(c, lambda m: isinstance(m, M.DropPlan), 5)
        check(len(got) == 1 and got[0].encode() == plan.encode(), "DROP_PLAN (114 o, 8 points) identique à l'arrivée")
        check(len(got) == 1 and got[0] == M.DropPlan.decode(plan.encode()), "DROP_PLAN décodé par le dépôt = original")

        # 3. Les autres messages du contrat, dans leur sens
        tgt = M.FireTarget(5, 1_700_000_000_000_000, 48.8160, 2.1200, 80.0, 2.5, 3.0, 0.9, 4)
        a.send(tgt)
        g = wait_for(c, lambda m: isinstance(m, M.FireTarget), 5)
        check(len(g) == 1 and g[0].encode() == tgt.encode(), "FIRE_TARGET SCOUT -> TANKER")
        rep = M.PlanReport(11, 3, 1_700_000_000_000_000, True, M.RaisonPlan.ACCEPTE, 250.0, 0.0, 30.0,
                           ((48.8160, 2.1200), (48.8165, 2.1188), (48.8170, 2.1176)))
        c.send(rep)
        g = wait_for(a, lambda m: isinstance(m, M.PlanReport), 5)
        check(len(g) == 1 and g[0].encode() == rep.encode(), "PLAN_REPORT TANKER -> SCOUT")
        for msg in (M.TargetAck(5, 1234, M.AckDecision.ACCEPTED, 0), M.DropIntent(5, 99, 48.8165, 2.1188, 4000, 0),
                    M.DropReport(5, 100, 48.8165, 2.1188, True, M.AbortReason.NONE, 5000, 120)):
            c.send(msg)
            g = wait_for(a, lambda m, t=type(msg): isinstance(m, t), 5)
            check(len(g) == 1 and g[0].encode() == msg.encode(), type(msg).__name__ + " TANKER -> SCOUT")

        # 4. Règles du contrat tenues par le pont
        st0 = b.stats()
        a.send(M.PlanDecision(11, 3, 5, M.Decision.VALIDER))     # le SCOUT ne relaie qu'une annulation au TANKER
        time.sleep(1.0)
        check(not [m for m in c.poll() if isinstance(m, M.PlanDecision)] and b.stats()[1]["tx_refused"] == st0[1]["tx_refused"] + 1,
              "SCOUT -> TANKER : un VALIDER est refusé à l'émission")
        a.send(M.PlanDecision(11, 3, 5, M.Decision.ANNULER))
        g = wait_for(c, lambda m: isinstance(m, M.PlanDecision), 5)
        check(len(g) == 1 and g[0].decision == M.Decision.ANNULER, "SCOUT -> TANKER : l'annulation passe")
        a.send(sample_plan(12, M.EtatPlan.PROPOSE))              # une proposition part au sol, jamais au cargo
        time.sleep(1.0)
        check(not [m for m in c.poll() if isinstance(m, M.DropPlan)], "une proposition (PROPOSE) n'arrive pas au TANKER")
        a._conn.mav.tunnel_send(0, 0, 32772, 19, [0] * 128)       # identifiant retiré par ADR-0088
        time.sleep(1.0)
        check(b.stats()[1]["last"] == -1, "payload_type 32772 (retiré) refusé")
        c.send(sample_plan(13))                                  # un cargo n'émet pas de plan
        time.sleep(1.0)
        check(not [m for m in a.poll() if isinstance(m, M.DropPlan)] and b.stats()[2]["last"] == -3, "TANKER -> SCOUT : un DROP_PLAN est refusé à l'émission")

        # 5. Perte radio : les règles de réémission du dépôt (toutes les 2 s, 10 fois au plus) suffisent
        b.cmd("L 40")
        n_try, ok = 0, False
        while n_try < 10 and not ok:
            n_try += 1
            a.send(sample_plan(20 + n_try))
            ok = bool(wait_for(c, lambda m: isinstance(m, M.DropPlan), 2.0))
        check(ok, "40 %% de pertes par saut : l'ordre arrive après %d envoi(s) (règle du dépôt : 2 s, 10 fois)" % n_try)
        b.cmd("L 0")

        # 6. Liaison directe coupée : le relais par la station sol porte l'ordre
        b.cmd("X 1")
        time.sleep(0.5)
        a.send(sample_plan(40))
        g = wait_for(c, lambda m: isinstance(m, M.DropPlan) and m.plan_id == 40, 5)
        check(len(g) == 1, "liaison directe coupée : l'ordre passe par le relais du sol")
        b.cmd("X 0")

        # 7. La station sol (observation) voit passer l'ordre sous forme de copie TUNNEL, avec le sysid du SCOUT
        conn = mavutil.mavlink_connection(b.path[3], source_system=255)
        a.send(sample_plan(50))
        seen = None
        t0 = time.time()
        while time.time() - t0 < 5 and seen is None:
            m = conn.recv_match(type="TUNNEL", blocking=False)
            if m is not None and m.payload_type == 32775 and bytes(m.payload[:m.payload_length])[:4] == (50).to_bytes(4, "little"):
                seen = m
            time.sleep(0.02)
        check(seen is not None and seen.get_srcSystem() == 1 and seen.payload_length == 114, "le sol reçoit une copie du DROP_PLAN (sysid 1, 114 o)")
        conn.mav.tunnel_send(0, 0, 32776, 19, list(M.PlanDecision(50, 3, 0, M.Decision.ANNULER).encode()) + [0] * 109)
        time.sleep(1.0)
        check(not [m for m in a.poll() if isinstance(m, M.PlanDecision)] and b.stats()[3]["last"] == -4,
              "mode automatique : la décision envoyée par le sol est refusée")
        conn.close()
        a.close(); c.close()

        # 8. Les deux commandes de tools/tunnel_bench.py (send-plan / listen --accept) bouclent à travers le banc
        tool = os.path.join(HERE, "..", "tools", "tunnel_bench.py")
        env = dict(os.environ, PYTHONDONTWRITEBYTECODE="1", PYTHONIOENCODING="utf-8")
        lis = subprocess.Popen([sys.executable, tool, "--repo-src", SRC, "listen", "--port", b.path[2], "--accept"],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, env=env)
        try:
            snd = subprocess.run([sys.executable, tool, "--repo-src", SRC, "send-plan", "--port", b.path[1], "--fire", "48.8160",
                                  "2.1200", "--wind-from", "250", "--wind", "6"], capture_output=True, text=True, timeout=60, env=env)
            check(snd.returncode == 0 and "ACCEPT" in snd.stdout, "tunnel_bench send-plan / listen --accept : plan accepté par le « largueur » (%s)"
                  % snd.stdout.strip().splitlines()[-1:] )
        finally:
            lis.terminate()
            lis.wait(timeout=5)
    finally:
        b.close()

    if failures:
        print("test_tunnel_repo : %d ECHEC(S)" % len(failures))
        return 1
    print("test_tunnel_repo : OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
