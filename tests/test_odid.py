"""T3 (lot 2) : messages Open Drone ID, Message Pack, Wi-Fi Beacon, annonce Bluetooth 4, numero d'exploitant.
Les vecteurs sont calcules a la main par arithmetique entiere (struct.pack d'entiers ecrits dans le test), sans
passer par l'encodeur. Aucun secret d'exploitant n'est ecrit ici : les secrets sont tires au hasard a l'execution."""
import inspect, os, random, struct, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from balise_core import odid
from balise_core.odid import OdidError


def loc(**kw):
    base = dict(status=2, direction=90, speed_h=10.0, speed_v=-1.0, lat=48.15278, lon=-2.5, alt_baro=120, alt_geo=125,
                height_type=0, height=80, h_acc=10, v_acc=5, baro_acc=4, speed_acc=3, timestamp=12.3, ts_acc=2)
    base.update(kw)
    return odid.encode_location(**base)


class Entetes(unittest.TestCase):
    def test_octets_d_entete(self):
        self.assertEqual(odid.encode_basic_id(2, 1, "X")[0], 0x02)
        self.assertEqual(loc()[0], 0x12)
        self.assertEqual(odid.encode_self_id("x")[0], 0x32)
        self.assertEqual(odid.encode_system(48.0, 2.0)[0], 0x42)
        self.assertEqual(odid.encode_operator_id("X")[0], 0x52)
        self.assertEqual(odid.encode_pack([loc()])[0], 0xF2)

    def test_tous_les_messages_font_25_octets(self):
        for m in (odid.encode_basic_id(2, 1, "X" * 20), loc(), odid.encode_self_id("y" * 23), odid.encode_system(0, 0), odid.encode_operator_id("Z" * 20)):
            self.assertEqual(len(m), 25)


class Vecteurs(unittest.TestCase):
    def test_basic_id(self):
        m = odid.encode_basic_id(odid.UA_MULTIROTOR, odid.ID_SERIAL, "FICTIF0001")
        self.assertEqual(m, bytes([0x02, 0x12]) + b"FICTIF0001" + bytes(10) + bytes(3))     # UAType 2 (bas), IDType 1 (haut)

    def test_location(self):
        exp = (bytes([0x12, 0x20, 90, 40, 0xFE]) + struct.pack("<ii", 481527800, -25000000) + struct.pack("<HHH", 2240, 2250, 2160)
               + bytes([0x5A, 0x43]) + struct.pack("<H", 123) + bytes([2, 0]))
        self.assertEqual(loc(), exp)

    def test_location_drapeaux(self):
        m = loc(direction=200, speed_h=100.0, height_type=1, status=3)
        self.assertEqual(m[1], 1 | (1 << 1) | (1 << 2) | (3 << 4))           # multiplicateur, Est/Ouest, hauteur sol, statut 3
        self.assertEqual(m[2], 20)                                          # 200 - 180
        self.assertEqual(m[3], round((100 - 63.75) / 0.75))

    def test_system(self):
        m = odid.encode_system(48.1, -2.4, area_count=1, category_eu=1, timestamp_s=12345678)
        exp = (bytes([0x42, 0x04]) + struct.pack("<ii", 481000000, -24000000) + struct.pack("<HBHH", 1, 0, 0, 0)
               + bytes([0x10]) + struct.pack("<HI", 0, 12345678) + bytes([0]))
        self.assertEqual(m, exp)

    def test_rayon_de_zone(self):
        for r, enc, back in ((0, 0, 0), (9, 0, 0), (10, 1, 10), (1234, 123, 1230), (2550, 255, 2550)):
            m = odid.encode_system(0, 0, area_radius=r)
            self.assertEqual(m[12], enc, r)                                  # octet 12 : rayon par pas de 10 m, tronque
            self.assertEqual(odid.decode_message(m)["area_radius"], back, r)

    def test_operator_et_self_id(self):
        self.assertEqual(odid.encode_operator_id("ZZZfictif0000000"), bytes([0x52, 0]) + b"ZZZfictif0000000" + bytes(4) + bytes(3))
        self.assertEqual(odid.encode_self_id("essai"), bytes([0x32, 0]) + b"essai" + bytes(18))


class Bornes(unittest.TestCase):
    def test_arrondi_loin_de_zero(self):
        self.assertEqual([odid._round(x) for x in (0.5, -0.5, 2.5, -2.5, 0.49, -0.49)], [1, -1, 3, -3, 0, 0])

    def test_direction(self):
        self.assertEqual(odid.enc_direction(359.6), (0, 0))
        self.assertEqual(odid.enc_direction(180), (0, 1))
        self.assertEqual(odid.enc_direction(179.4), (179, 0))
        self.assertEqual(odid.enc_direction(odid.INV_DIR), (181, 1))          # 361 : direction inconnue

    def test_vitesse_horizontale(self):
        self.assertEqual(odid.enc_speed_h(0), (0, 0))
        self.assertEqual(odid.enc_speed_h(63.75), (255, 0))
        self.assertEqual(odid.enc_speed_h(64.5), (1, 1))
        self.assertEqual(odid.enc_speed_h(254.25), (254, 1))
        self.assertEqual(odid.enc_speed_h(255), (255, 1))                     # 255 : vitesse inconnue

    def test_vitesse_verticale(self):
        self.assertEqual([odid.enc_speed_v(v) for v in (-62, -0.5, 0, 62, odid.INV_SPEED_V)], [-124, -1, 0, 124, 126])   # 63 : inconnue
        for v in (-62.1, 62.1, 63.5, -64):
            with self.assertRaises(OdidError):
                odid.enc_speed_v(v)

    def test_altitude(self):
        self.assertEqual([odid.enc_alt(a) for a in (-1000, 0, 120, 31767.5)], [0, 2000, 2240, 65535])

    def test_horodatage(self):
        self.assertEqual([odid.enc_timestamp(s) for s in (0, 0.04, 0.05, 12.3, 3600, odid.INV_TS)], [0, 0, 1, 123, 36000, 0xFFFF])

    def test_coordonnees(self):
        self.assertEqual(odid.enc_latlon(90, 90), 900000000)
        self.assertEqual(odid.enc_latlon(-180, 180), -1800000000)

    def test_refus_hors_bornes(self):
        for f in (lambda: loc(lat=90.1), lambda: loc(lon=180.1), lambda: loc(speed_h=255.1), lambda: loc(speed_h=254.5), lambda: loc(speed_v=63.1), lambda: loc(speed_v=62.5),
                  lambda: loc(direction=360.5), lambda: loc(direction=-0.1), lambda: loc(direction=362),
                  lambda: loc(alt_baro=-1000.5), lambda: loc(alt_geo=31767.6), lambda: loc(timestamp=3600.1), lambda: loc(status=16),
                  lambda: loc(height_type=2), lambda: loc(h_acc=16), lambda: odid.encode_system(0, 0, area_radius=2551),
                  lambda: odid.encode_basic_id(2, 1, "X" * 21), lambda: odid.encode_basic_id(16, 1, "X"),
                  lambda: odid.encode_basic_id(2, 1, "é"), lambda: odid.encode_basic_id(2, 1, "a\x07b"),
                  lambda: odid.encode_self_id("x" * 24), lambda: odid.encode_operator_id("y" * 21)):
            with self.assertRaises(OdidError):
                f()


class AllerRetour(unittest.TestCase):
    def test_aleatoire(self):
        r = random.Random(12345)
        for i in range(500):
            v = dict(status=r.randint(0, 4), direction=r.uniform(0, 359.49), speed_h=r.uniform(0, 254.25), speed_v=r.uniform(-62, 62),
                     lat=r.uniform(-90, 90), lon=r.uniform(-180, 180), alt_baro=r.uniform(-1000, 31767), alt_geo=r.uniform(-1000, 31767),
                     height_type=r.randint(0, 1), height=r.uniform(-1000, 31767), timestamp=r.uniform(0, 3600))
            d = odid.decode_message(odid.encode_location(**v))
            speed_res = 0.125 if v["speed_h"] <= 63.75 else 0.375
            checks = [(d["lat"], v["lat"], 6e-8), (d["lon"], v["lon"], 6e-8), (d["speed_h"], v["speed_h"], speed_res + 1e-9),
                      (d["speed_v"], v["speed_v"], 0.25 + 1e-9), (d["alt_baro"], v["alt_baro"], 0.25 + 1e-9), (d["alt_geo"], v["alt_geo"], 0.25 + 1e-9),
                      (d["height"], v["height"], 0.25 + 1e-9), (d["timestamp"], v["timestamp"], 0.05 + 1e-9)]
            for got, want, tol in checks:
                if abs(got - want) > tol:
                    self.fail(f"cas {i} : {got} contre {want} (tolerance {tol})")
            dd = (d["direction"] - v["direction"] + 180) % 360 - 180
            if abs(dd) > 0.5 + 1e-9:
                self.fail(f"cas {i} : direction {d['direction']} contre {v['direction']}")
            if (d["status"], d["height_type"]) != (v["status"], v["height_type"]):
                self.fail(f"cas {i} : statut ou type de hauteur")

    def test_autres_messages(self):
        self.assertEqual(odid.decode_message(odid.encode_basic_id(2, 1, "ABC123")), {"type": 0, "ua_type": 2, "id_type": 1, "uas_id": "ABC123"})
        self.assertEqual(odid.decode_message(odid.encode_operator_id("ZZZfictif0000000"))["operator_id"], "ZZZfictif0000000")
        self.assertEqual(odid.decode_message(odid.encode_self_id("essai"))["description"], "essai")
        s = odid.decode_message(odid.encode_system(48.1, -2.4, category_eu=1, op_alt_geo=35.0, timestamp_s=99))
        self.assertEqual((s["category_eu"], s["classification"], s["op_alt_geo"], s["timestamp_s"]), (1, 1, 35.0, 99))

    def test_decodage_refuse(self):
        with self.assertRaises(OdidError):
            odid.decode_message(b"\x12" * 24)
        with self.assertRaises(OdidError):
            odid.decode_message(bytes([0x13]) + bytes(24))               # mauvaise version


class Pack(unittest.TestCase):
    def test_pack_complet(self):
        ms = [odid.encode_basic_id(2, 1, "FICTIF0001"), loc(), odid.encode_system(48.1, -2.4), odid.encode_operator_id("ZZZfictif0000000")]
        p = odid.encode_pack(ms)
        self.assertEqual(p[:3], bytes([0xF2, 25, 4]))
        self.assertEqual(p[3:], b"".join(ms))
        self.assertEqual([d["type"] for d in odid.decode_pack(p)], [0, 1, 4, 5])

    def test_refus(self):
        b = odid.encode_basic_id(2, 1, "X")
        for ms in ([], [b] * 10, [loc(), loc()], [odid.encode_system(0, 0)] * 2, [odid.encode_operator_id("X")] * 2,
                   [odid.encode_self_id("a")] * 2, [b"\x12" * 24], [odid.encode_pack([b])]):
            with self.assertRaises(OdidError):
                odid.encode_pack(ms)
        odid.encode_pack([b] * 9)                                          # neuf messages : accepte

    def test_decodage_pack_incorrect(self):
        p = odid.encode_pack([loc()])
        for bad in (p[:-1], p + b"\0", bytes([0xF3]) + p[1:], p[:1] + bytes([24]) + p[2:], p[:2] + bytes([0]) + p[3:]):
            with self.assertRaises(OdidError):
                odid.decode_pack(bad)


def walk_ies(frame, start):
    out, i = [], start
    while i < len(frame):
        out.append((frame[i], frame[i + 2: i + 2 + frame[i + 1]]))
        i += 2 + frame[i + 1]
    return out, i


class Transports(unittest.TestCase):
    MAC = bytes.fromhex("02a1b2c3d4e5")

    def test_beacon(self):
        pack = odid.encode_pack([odid.encode_basic_id(2, 1, "FICTIF0001"), loc()])
        f = odid.build_wifi_beacon(self.MAC, 7, 123456789, pack, ssid=b"RID-TEST", seq=5)
        self.assertEqual(f[0:2], bytes([0x80, 0x00]))                    # gestion, balise
        self.assertEqual(f[4:10], b"\xff" * 6)
        self.assertEqual(f[10:16], self.MAC)
        self.assertEqual(f[16:22], self.MAC)
        self.assertEqual(struct.unpack("<H", f[22:24])[0], 5 << 4)
        self.assertEqual(struct.unpack("<QHH", f[24:36]), (123456789, 100, 0x0420))
        ies, end = walk_ies(f, 36)
        self.assertEqual(end, len(f))                                    # aucun octet en trop
        self.assertEqual([i for i, _ in ies], [0x00, 0x01, 0xDD])
        self.assertEqual(ies[0][1], b"RID-TEST")
        self.assertEqual(ies[1][1], b"\x8c")
        body = ies[2][1]
        self.assertEqual(body[:3], bytes([0xFA, 0x0B, 0xBC]))
        self.assertEqual((body[3], body[4]), (0x0D, 7))
        self.assertEqual(body[5:], pack)

    def test_beacon_refus(self):
        pack = odid.encode_pack([loc()])
        for kw in (dict(mac=b"\0" * 5), dict(ssid=b""), dict(ssid=b"x" * 33), dict(counter=256), dict(counter=-1)):
            args = dict(mac=self.MAC, counter=1, timestamp_us=0, pack=pack)
            args.update(kw)
            with self.assertRaises(OdidError):
                odid.build_wifi_beacon(**args)
        with self.assertRaises(OdidError):
            odid.build_wifi_beacon(self.MAC, 1, 0, b"\0" * 251)             # element specifique trop long (255 octets au plus)
        self.assertEqual(len(odid.build_wifi_beacon(self.MAC, 1, 0, b"\0" * 250)), 36 + 2 + 3 + 3 + 2 + 255)   # 250 octets : exactement a la limite

    def test_bt4(self):
        m = loc()
        a = odid.build_bt4_advert(9, m)
        self.assertEqual(len(a), 31)
        self.assertEqual(a[:6], bytes([0x1E, 0x16, 0xFA, 0xFF, 0x0D, 9]))
        self.assertEqual(a[6:], m)
        self.assertEqual(a[0], len(a) - 1)
        with self.assertRaises(OdidError):
            odid.build_bt4_advert(1, m[:24])
        with self.assertRaises(OdidError):
            odid.build_bt4_advert(256, m)


class NumeroExploitant(unittest.TestCase):
    """Les secrets sont tires au hasard a l'execution et ne sont ecrits nulle part."""
    ALPHA = "abcdefghijklmnopqrstuvwxyz0123456789"

    def tirage(self, r):
        public = "ZZZ" + "".join(r.choice(self.ALPHA) for _ in range(13))
        while True:
            secret = "".join(r.choice(self.ALPHA) for _ in range(3))
            if secret not in public:                                       # garantit que l'absence du secret est significative
                return public, secret

    def test_format_public(self):
        self.assertTrue(odid.operator_public_valid("ZZZfictif0000000"))
        for bad in ("", "zzzfictif0000000", "ZZfictif00000000", "ZZZfictif00000000", "ZZZfictif000000", "ZZZFictif0000000", "ZZZfictif000000!",
                    "ZZZfictif0000000\n", "ZZZfictif0000000-abc"):
            self.assertFalse(odid.operator_public_valid(bad), repr(bad))

    def test_extraction_sans_secret(self):
        r = random.Random(7)
        for _ in range(100):
            public, secret = self.tirage(r)
            got = odid.operator_public_part(f"{public}-{secret}")
            self.assertEqual(got, public)
            self.assertNotIn(secret, got)
            self.assertNotIn(secret, repr(got))
            msg = odid.encode_operator_id(got)
            self.assertNotIn(secret.encode(), msg)
            self.assertNotIn(secret.encode(), odid.encode_pack([msg, odid.encode_basic_id(2, 1, "FICTIF0001")]))

    def test_erreur_sans_fuite(self):
        r = random.Random(11)
        public, secret = self.tirage(r)
        for bad in (f"{public}-{secret}x", f"{public}{secret}", f"{public.lower()}-{secret}", f"{public[:-1]}-{secret}", f"{public}-{secret.upper()}"):
            with self.assertRaises(OdidError) as cm:
                odid.operator_public_part(bad)
            self.assertNotIn(secret, str(cm.exception))
            self.assertNotIn(public, str(cm.exception))

    def test_le_module_n_ecrit_rien(self):
        src = inspect.getsource(odid)
        for mot in ("open(", "print(", "logging", "write(", "socket", "serial"):
            self.assertNotIn(mot, src, mot)


if __name__ == "__main__":
    unittest.main()
