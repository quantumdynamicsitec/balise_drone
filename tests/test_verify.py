"""Teste tools/verify_board.py contre une carte simulee : le C reel construit les trames et decide de la cadence."""
import os, subprocess, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
import verify_board

C_REF = os.environ.get("C_REF", "/tmp/c_ref")


class FakeBoard:
    def __init__(self, emitted=0, break_frame=False, emission="inhibee", rf=False):
        self.break_frame, self.emission, self.rf, self.emitted = break_frame, emission, rf, emitted

    def run(self, lines):
        return subprocess.run([C_REF], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout.split("\n")[:-1]

    def cmd(self, o, wait=0):
        c = o["cmd"]
        if c == "hello":
            return {"ok": True, "rf_enabled": self.rf, "emission": self.emission, "emitted": self.emitted}
        if c == "preview":
            if not -90 <= o["lat"] <= 90: return {"ok": False}
            out = self.run([f"id {o['manuf']} {o['model']} {o['serial']}"])[0]
            if out == "ERR": return {"ok": False}
            ident = out
            h = self.run([f"beacon {ident} {o['lat']!r} {o['lon']!r} {o['alt']} {o['height']} {o['to_lat']!r} {o['to_lon']!r} {o['speed']} {o['course']} {o['seq']} {o['ts']} {o['mac']}"])[0]
            if h.startswith("ERR"): return {"ok": False}
            if self.break_frame: h = h[:-2] + "00"
            return {"ok": True, "emitted": False, "hex": h}
        if c == "flight_sim":
            lat, n = 48.0, 0
            pts = []
            t = 0
            lines = []
            while t <= int(o["seconds"] * 1000):
                lat += o["speed"] * 0.2 / 111194.9266
                lines.append(f"flight {t} {lat!r} 2.0 {o['speed']!r} {o['height']!r} 0.0"); t += 200
            return {"ok": True, "would_emit": sum(int(x) for x in self.run(lines))}
        return {"ok": True, "ssid": "BALISE-TEST-ABCD"}


class VerifyTest(unittest.TestCase):
    def test_carte_correcte(self):
        self.assertEqual(verify_board.verify(FakeBoard(), log=lambda *_: None), [])

    def test_trame_alteree_detectee(self):
        self.assertTrue(verify_board.verify(FakeBoard(break_frame=True), log=lambda *_: None))

    def test_emission_ou_rf_actif_detectes(self):
        self.assertTrue(verify_board.verify(FakeBoard(rf=True), log=lambda *_: None))
        self.assertTrue(verify_board.verify(FakeBoard(emission="active"), log=lambda *_: None))
        self.assertTrue(verify_board.verify(FakeBoard(emitted=3), log=lambda *_: None))


if __name__ == "__main__":
    unittest.main()


class SecBoard:
    """Emulateur Python des commandes de securite du firmware (meme semantique), avec defauts injectables."""
    ADMIN_ONLY = {"wifi_channel", "tx_power_dbm", "period_ms", "distance_m"}
    IDENT = {"fr_manufacturer", "fr_model", "fr_serial"}
    USER = {"trigger", "takeoff_speed_ms", "takeoff_height_m", "landing_hold_s"}

    def __init__(self, user_can_set_regulated=False, reset_keeps_password=False, rf_no_admin=False, seal_ignored=False, password_set=False):
        self.bug = dict(reg=user_can_set_regulated, keep=reset_keeps_password, rf=rf_no_admin, seal=seal_ignored)
        self.pw = "existant" if password_set else None
        self.admin = self.sealed = False
        self.journal = []; self.cfg = {"trigger": "takeoff", "fr_model": "BAL"}
        self.blocked_sim = 0; self.sim = False; self.session = False; self.rf = False

    def cmd(self, o, wait=0):
        c = o["cmd"]
        if c == "status":
            return {"ok": True, "password_set": self.pw is not None, "sealed": self.sealed, "rf_enabled": self.rf, "emitted": 0,
                    "blocked_sim": self.blocked_sim, "session": self.session}
        if c == "set_config":
            k, v = o["key"], o["value"]
            if k == "rf_enabled": return {"ok": False}
            if k in self.ADMIN_ONLY and not self.admin and not self.bug["reg"]: return {"ok": False}
            if k in self.IDENT and self.sealed and not self.admin and not self.bug["seal"]: return {"ok": False}
            if k == "wifi_channel" and not 1 <= v <= 13: return {"ok": False}
            self.cfg[k] = v; self.journal.append(k); return {"ok": True}
        if c == "enable_rf":
            if (not self.admin and not self.bug["rf"]) or o.get("confirm") != "EMISSION-REGLEMENTAIRE": return {"ok": False}
            self.rf = True; self.journal.append("rf_enabled"); return {"ok": True}
        if c == "set_password":
            if len(o["password"]) < 8 or (self.pw and not self.admin): return {"ok": False}
            self.pw, self.admin = o["password"], True; self.journal.append("admin_password"); return {"ok": True}
        if c == "logout": self.admin = False; return {"ok": True}
        if c == "login":
            if self.pw and o["password"] == self.pw: self.admin = True; return {"ok": True}
            return {"ok": False}
        if c == "seal":
            if not self.admin: return {"ok": False}
            self.sealed = o["state"] == "on"; self.journal.append("sealed"); return {"ok": True}
        if c == "journal":
            return {"ok": True, "count": len(self.journal), "entries": [{"key": k, "admin": True, "t_ms": 0} for k in reversed(self.journal[-20:])]}
        if c == "sim": self.sim = True; self.blocked_sim += 1; return {"ok": True}
        if c == "sim_stop": self.sim = False; return {"ok": True}
        if c == "heartbeat": self.session = True; return {"ok": True}
        if c == "factory_reset":
            if not self.admin or o.get("confirm") != "REINITIALISATION": return {"ok": False}
            if not self.bug["keep"]: self.pw = None
            self.admin = self.sealed = False; self.journal = []; self.cfg = {"trigger": "takeoff", "fr_model": "BAL"}; return {"ok": True}
        if c == "get_config": return dict(ok=True, **self.cfg)
        return {"ok": False}


class SecurityTest(unittest.TestCase):
    def run_sec(self, **kw):
        return verify_board.verify_security(SecBoard(**kw), log=lambda *_: None)

    def test_carte_correcte(self):
        self.assertEqual(self.run_sec(), [])

    def test_defauts_detectes(self):
        for bug in ("user_can_set_regulated", "reset_keeps_password", "rf_no_admin", "seal_ignored"):
            self.assertTrue(self.run_sec(**{bug: True}), bug)

    def test_mot_de_passe_existant_carte_intacte(self):
        b = SecBoard(password_set=True)
        self.assertEqual(verify_board.verify_security(b, log=lambda *_: None), [])
        self.assertEqual(b.journal, [])                       # aucune modification de la carte


class OdidBoard:
    """Carte simulee pour odid_preview, avec defauts injectables."""
    def __init__(self, tamper=False, accept_invalid=False, emit=False):
        self.tamper, self.accept_invalid, self.emit = tamper, accept_invalid, emit
        self.emitted = 0

    def cmd(self, o, wait=0):
        from balise_core import odid
        if o["cmd"] == "status":
            return {"ok": True, "emitted": self.emitted, "rf_enabled": False}
        sc = {k: v for k, v in o.items() if k != "cmd"}
        try:
            r = odid.build_scene(sc)
        except odid.OdidError:
            return {"ok": True, "emitted": False} if self.accept_invalid else {"ok": False}
        if self.emit:
            self.emitted += 1
        if self.tamper:
            r["wifi"] = r["wifi"][:-2] + ("00" if r["wifi"][-2:] != "00" else "01")
        return dict(r, ok=True, emitted=False)


class OdidVerifyTest(unittest.TestCase):
    def run_odid(self, **kw):
        return verify_board.verify_odid(OdidBoard(**kw), log=lambda *_: None)

    def test_carte_correcte(self):
        self.assertEqual(self.run_odid(), [])

    def test_defauts_detectes(self):
        for kw in (dict(tamper=True), dict(accept_invalid=True), dict(emit=True)):
            self.assertTrue(self.run_odid(**kw), kw)
