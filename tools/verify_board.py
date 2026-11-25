#!/usr/bin/env python3
"""Verifie la carte flashee : etat, trame identique a la reference (T5 sur carte), cadence, radio_test optionnel.
Aucune trame reglementaire n'est emise : la commande 'preview' construit sans emettre."""
import json, os, subprocess, sys, time
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "app"))
from balise_core import frames, flight, odid

MAC = "02a1b2c3d4e5"
# Valeurs FICTIVES uniquement.
CASES = [
    dict(manuf="000", model="NMR", serial="1", lat=48.15278, lon=-2.5, alt=120, height=80, to_lat=48.1, to_lon=-2.4, speed=17, course=359, seq=7, ts=123456),
    dict(manuf="000", model="ABC", serial="42", lat=-48.15278, lon=179.99999, alt=-30, height=0, to_lat=-48.2, to_lon=179.9, speed=0, course=0, seq=4095, ts=2**33),
    dict(manuf="abc", model="xyz", serial="a1", lat=0.0, lon=0.0, alt=3000, height=250, to_lat=0.0, to_lon=0.0, speed=120, course=180, seq=0, ts=0),
]


class SerialLink:
    def __init__(self, port):
        import serial
        self.s = serial.Serial(port, 115200, timeout=2)
        self.s.setDTR(False); self.s.setRTS(False)
        time.sleep(2.5)                     # l'ouverture du port peut redemarrer la carte : attendre la fin du boot
        self.s.reset_input_buffer()

    def cmd(self, obj, wait=3.0, tries=2):
        for _ in range(tries):             # une relance suffit a absorber un demarrage tardif
            self.s.reset_input_buffer()
            self.s.write((json.dumps(obj) + "\n").encode())
            end = time.time() + wait
            while time.time() < end:
                line = self.s.readline().decode(errors="replace").strip()
                if line.startswith("{") and '"event"' not in line:
                    return json.loads(line)
        raise TimeoutError(f"pas de reponse a {obj}")

    def wait_boot(self, wait=4.0):
        end = time.time() + wait
        while time.time() < end:
            line = self.s.readline().decode(errors="replace").strip()
            if '"event":"boot"' in line:
                return True
        return False


def find_port():
    from serial.tools import list_ports
    cands = [p for p in list_ports.comports() if p.vid is not None]
    if len(cands) != 1:
        raise SystemExit("ports serie candidats : %s ; en passer un en argument (ex. COM5)" % [(p.device, p.description) for p in cands])
    return cands[0].device


ODID_VALID = [
    {},
    dict(ua_type=2, id_type=1, uas_id="FICTIF0042", operator_id="ZZZfictif1234567", self_text="essai de balise", ssid="RID-ESSAI", status=2,
         direction=359.5, speed_h=63.76, speed_v=-62, lat=-48.15278, lon=179.99999, alt_baro=-1000, alt_geo=31767.5, height_type=1, height=0,
         h_acc=12, v_acc=6, baro_acc=3, speed_acc=4, ts=3600, ts_acc=15, op_lat=48.1, op_lon=-2.4, op_loc_type=2, classification=1,
         area_count=65535, area_radius=2550, area_ceiling=100, area_floor=-5, category_eu=1, class_eu=3, op_alt=35.5, sys_ts=4294967295,
         mac="020000000001", counter=255, seq=4095, ts_us=2 ** 33),
    dict(uas_id="X" * 20, operator_id="Y" * 20, self_text="Z" * 23, ssid="S" * 32, direction=361, speed_h=255, speed_v=63, ts=65535, counter=9),
]
ODID_INVALID = [dict(lat=90.1), dict(speed_h=255.5), dict(status=16), dict(uas_id="X" * 21), dict(area_radius=2551), dict(counter=256),
                dict(ssid=""), dict(direction=362), dict(speed_v=62.5), dict(ts=3600.1)]


def verify_odid(link, log=print):
    """Identification europeenne : la carte construit les messages (sans emettre) ; les octets doivent etre ceux de la reference Python."""
    fails = []
    def check(ok, msg):
        log(("OK     " if ok else "ECHEC  ") + msg)
        if not ok: fails.append(msg)
    for i, sc in enumerate(ODID_VALID):
        want = odid.build_scene(sc)
        r = link.cmd(dict(cmd="odid_preview", **sc), wait=4.0)
        diff = [n for n in odid.SCENE_NAMES if r.get(n) != want[n]]
        check(r.get("ok") is True and r.get("emitted") is False and not diff,
              f"identification europeenne, cas {i} : octets identiques a la reference ({len(want['wifi']) // 2} octets de trame Wi-Fi)" + (f" ; differents : {diff}" if diff else ""))
    for sc in ODID_INVALID:
        refused_py = False
        try:
            odid.build_scene(sc)
        except odid.OdidError:
            refused_py = True
        r = link.cmd(dict(cmd="odid_preview", **sc), wait=4.0)
        check(refused_py and r.get("ok") is False, f"valeur invalide refusee par la reference et par la carte : {sc}")
    st = link.cmd({"cmd": "status"})
    check(st.get("emitted", 1) == 0 and st.get("rf_enabled") is False, "aucune emission : compteur a zero, emission coupee")
    return fails


def verify_security(link, log=print, secret=None):
    """Tests de securite sur carte. Utilise un mot de passe jetable genere ici, puis remet la carte a zero.
    Ne s'execute que si aucun mot de passe n'est defini sur la carte. N'envoie jamais la confirmation d'emission."""
    import secrets
    fails = []
    def check(ok, msg):
        log(("OK     " if ok else "ECHEC  ") + msg)
        if not ok: fails.append(msg)
    st = link.cmd({"cmd": "status"})
    if st.get("password_set"):
        log("PASSE   tests de securite : un mot de passe administrateur existe deja, la carte n'est pas modifiee")
        return fails
    pw = secret or secrets.token_urlsafe(12)
    ok = lambda r: r.get("ok") is True
    check(not ok(link.cmd({"cmd": "set_config", "key": "wifi_channel", "value": 6})), "parametre reglementaire refuse sans administrateur")
    check(ok(link.cmd({"cmd": "set_config", "key": "trigger", "value": "fix"})), "parametre utilisateur accepte")
    check(not ok(link.cmd({"cmd": "set_config", "key": "rf_enabled", "value": "true"})), "rf_enabled refuse par set_config")
    check(not ok(link.cmd({"cmd": "enable_rf", "confirm": "EMISSION-REGLEMENTAIRE"})), "enable_rf refuse sans administrateur")
    check(not ok(link.cmd({"cmd": "set_password", "password": "court"})), "mot de passe trop court refuse")
    check(ok(link.cmd({"cmd": "set_password", "password": pw})), "mot de passe administrateur defini")
    link.cmd({"cmd": "logout"})
    check(not ok(link.cmd({"cmd": "login", "password": "incorrect-xyz"})), "mauvais mot de passe refuse")
    check(ok(link.cmd({"cmd": "login", "password": pw}, wait=6.0)), "connexion administrateur")
    check(ok(link.cmd({"cmd": "set_config", "key": "wifi_channel", "value": 6})), "parametre reglementaire accepte en administrateur")
    check(not ok(link.cmd({"cmd": "set_config", "key": "wifi_channel", "value": 14})), "valeur hors bornes refusee")
    check(not ok(link.cmd({"cmd": "enable_rf", "confirm": "oui"})), "enable_rf refuse sans la confirmation exacte")
    check(ok(link.cmd({"cmd": "set_config", "key": "fr_model", "value": "TST"})), "identifiant modifiable avant scellage")
    check(ok(link.cmd({"cmd": "seal", "state": "on"})), "scellage des identifiants")
    link.cmd({"cmd": "logout"})
    check(not ok(link.cmd({"cmd": "set_config", "key": "fr_model", "value": "ABC"})), "identifiant scelle refuse a l'utilisateur")
    check(ok(link.cmd({"cmd": "login", "password": pw}, wait=6.0)), "reconnexion administrateur")
    check(ok(link.cmd({"cmd": "set_config", "key": "fr_model", "value": "ABC"})), "identifiant scelle modifiable par l'administrateur")
    j = link.cmd({"cmd": "journal"})
    keys = [e["key"] for e in j.get("entries", [])]
    check(j.get("count", 0) >= 5 and "fr_model" in keys and "wifi_channel" in keys, f"journal des modifications ({j.get('count')} entrees)")
    check(all(e["key"] != "rf_enabled" for e in j.get("entries", [])), "aucune activation de l'emission au journal")
    r = link.cmd({"cmd": "sim", "lat": 48.0, "lon": 2.0, "speed": 40.0, "height": 100.0})
    st = link.cmd({"cmd": "status"})
    check(ok(r) and st.get("blocked_sim", 0) >= 1 and st.get("emitted", 1) == 0, f"simulation : radio inhibee (blocked_sim={st.get('blocked_sim')}, emitted={st.get('emitted')})")
    link.cmd({"cmd": "sim_stop"})
    link.cmd({"cmd": "heartbeat"})
    check(link.cmd({"cmd": "status"}).get("session") is True, "session de configuration detectee apres un battement")
    check(not ok(link.cmd({"cmd": "factory_reset", "confirm": "non"})), "reinitialisation refusee sans la confirmation exacte")
    check(ok(link.cmd({"cmd": "factory_reset", "confirm": "REINITIALISATION"})), "reinitialisation de la carte")
    st = link.cmd({"cmd": "status"}); cfgd = link.cmd({"cmd": "get_config"})
    check(st.get("password_set") is False and st.get("sealed") is False and st.get("rf_enabled") is False and st.get("emitted", 1) == 0,
          "carte remise a zero : pas de mot de passe, emission coupee, compteur a zero")
    check(cfgd.get("trigger") == "takeoff" and cfgd.get("fr_model") == "BAL", "configuration par defaut retablie")
    return fails


def verify(link, radio=False, log=print):
    """Retourne la liste des echecs (vide si tout est bon)."""
    fails = []
    def check(ok, msg):
        log(("OK     " if ok else "ECHEC  ") + msg)
        if not ok: fails.append(msg)

    st = link.cmd({"cmd": "hello"})
    check(st.get("ok") is True and st.get("rf_enabled") is False, f"etat : {st}")
    check(st.get("emission") in ("absente", "inhibee") and st.get("emitted", 0) == 0,
          "aucune trame reglementaire emise (compteur a zero)")

    for i, c in enumerate(CASES):
        r = link.cmd(dict(cmd="preview", mac=MAC, **c))
        ident = frames.build_fr_id(c["manuf"], c["model"], c["serial"])
        tl = frames.build_tlvs(ident, c["lat"], c["lon"], c["alt"], c["height"], c["to_lat"], c["to_lon"], c["speed"], c["course"])
        ref = frames.build_beacon(bytes.fromhex(MAC), c["seq"], c["ts"], tl).hex()
        check(r.get("ok") is True and r.get("emitted") is False and r.get("hex") == ref, f"trame {i} identique a la reference ({len(ref)//2} octets)")

    r = link.cmd(dict(cmd="preview", mac=MAC, **dict(CASES[0], lat=91.0)))
    check(r.get("ok") is False, "latitude hors bornes refusee")
    r = link.cmd(dict(cmd="preview", mac=MAC, **dict(CASES[0], model="N-R")))
    check(r.get("ok") is False, "identifiant invalide refuse")

    for v, dur, h in ((0.0, 30, 10.0), (40.0, 20, 100.0), (0.0, 30, 0.5)):
        r = link.cmd(dict(cmd="flight_sim", speed=v, seconds=dur, height=h))
        f = flight.Flight(); n = 0; lat = 48.0
        for t in range(0, int(dur * 1000) + 1, 200):
            lat += v * 0.2 / 111194.9266
            n += int(f.update(t, lat, 2.0, v, h, 0.0))
        check(r.get("ok") is True and r.get("would_emit") == n, f"cadence v={v} h={h} : carte={r.get('would_emit')} reference={n}")

    if radio:
        r = link.cmd({"cmd": "radio_test"})
        check(r.get("ok") is True and str(r.get("ssid", "")).startswith("BALISE-TEST-"), f"radio_test neutre : {r}")
        if r.get("ok"):
            log("Reseau neutre visible 30 s au plus : %s (canal 6, ouvert)." % r.get("ssid"))
            time.sleep(8)
            link.cmd({"cmd": "radio_test_stop"}, wait=3)
    return fails


if __name__ == "__main__":
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = args[0] if args else find_port()
    print("Port :", port)
    link = SerialLink(port)
    link.s.setDTR(True); time.sleep(0.1); link.s.setDTR(False)   # reset de la carte
    link.wait_boot()
    bad = verify(link, radio="--radio" in sys.argv)
    bad += verify_odid(link)
    bad += verify_security(link)
    print("\nRESULTAT :", "tout est bon" if not bad else f"{len(bad)} echec(s)")
    sys.exit(1 if bad else 0)
