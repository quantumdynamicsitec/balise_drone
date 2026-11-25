"""Tests T1 (encodeur FR), T2 (cadence), T5 (C = Python), T8 (GNSS), schema de configuration."""
import math, os, random, struct, subprocess, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from balise_core import frames, flight, gnss, config_gen

ROOT = os.path.join(os.path.dirname(__file__), "..")
C_REF = os.environ.get("C_REF", "/tmp/c_ref")
MAC = bytes.fromhex("02a1b2c3d4e5")
ID = frames.build_fr_id("000", "NMR", "1")


def c_run(lines):
    r = subprocess.run([C_REF], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return r.stdout.split("\n")[:-1]


class T1_Encodeur(unittest.TestCase):
    def test_vecteurs_coordonnees(self):
        self.assertEqual(frames.encode_coord(48.15278, 90).hex(), "004979ae")
        self.assertEqual(frames.encode_coord(-48.15278, 90).hex(), "ffb68652")

    def test_bornes(self):
        for deg, lim in ((90.00001, 90), (-90.00001, 90), (180.1, 180), (float("nan"), 90)):
            with self.assertRaises(ValueError):
                frames.encode_coord(deg, lim)
        frames.encode_coord(90, 90); frames.encode_coord(-180, 180)

    def test_identifiant(self):
        self.assertEqual(ID, "000NMR000000000000000000000001")
        self.assertEqual(len(ID), 30)
        self.assertEqual(frames.build_fr_id("abc", "xyz", "a1"), "ABCXYZ0000000000000000000000A1")
        for bad in (("00", "NMR", "1"), ("000", "NM", "1"), ("000", "NMR", ""), ("000", "NMR", "1" * 25), ("000", "N-R", "1")):
            with self.assertRaises(ValueError):
                frames.build_fr_id(*bad)

    def test_aller_retour_et_structure(self):
        tl = frames.build_tlvs(ID, 48.15278, -2.5, 120, 80, 48.1, -2.4, 17, 359.6)
        fr = frames.build_beacon(MAC, 7, 123456, tl)
        self.assertEqual(fr[0:2], b"\x80\x00")            # type 0, sous-type 8
        self.assertEqual(fr[4:10], b"\xff" * 6)
        self.assertNotIn(b"\x40", fr[1:2])                # pas de bit Protected Frame
        d = frames.decode_beacon(fr)
        self.assertEqual(d["id"], ID)
        self.assertAlmostEqual(d["lat"], 48.15278, 5); self.assertAlmostEqual(d["lon"], -2.5, 5)
        self.assertEqual((d["alt"], d["height"], d["speed"], d["course"]), (120, 80, 17, 0))
        self.assertLessEqual(len(fr), 256)

    def test_decodeur_refuse(self):
        tl = frames.build_tlvs(ID, 48, 2, 10, 5, 48, 2, 0, 0)
        fr = frames.build_beacon(MAC, 0, 0, tl)
        with self.assertRaises(ValueError): frames.decode_beacon(fr.replace(b"\x6a\x5c\x35", b"\x6a\x5c\x36"))
        with self.assertRaises(ValueError): frames.decode_beacon(fr[:-3])
        with self.assertRaises(ValueError): frames.decode_beacon(b"\x40" + fr[1:])


class T2_Cadence(unittest.TestCase):
    def run_traj(self, pts, **kw):
        f = flight.Flight(**kw)
        return [t for (t, *a) in pts if f.update(t, *a)]

    def test_vol_stationnaire_toutes_les_3s(self):
        pts = [(t, 48.0, 2.0, 0.0, 10.0, 0.0) for t in range(0, 30001, 200)]
        em = self.run_traj(pts)
        self.assertEqual(em[0], 0)
        self.assertTrue(all(b - a == 3000 for a, b in zip(em, em[1:])))
        self.assertEqual(len(em), 11)

    def test_vol_rapide_30m(self):
        lat0, v = 48.0, 40.0
        pts = [(t, lat0 + (v * t / 1000) / 111194.9266, 2.0, v, 100.0, 0.0) for t in range(0, 20001, 200)]
        em = self.run_traj(pts)
        gaps = [b - a for a, b in zip(em, em[1:])]
        self.assertTrue(all(g <= 3000 for g in gaps))
        self.assertLessEqual(max(gaps), 800)                 # 40 m/s : 30 m en 0,75 s (fix a 5 Hz)
        # distance parcourue entre deux emissions : < 30 m + un pas GNSS (8 m)
        self.assertTrue(all(v * g / 1000 < 30 + 8 for g in gaps))

    def test_pas_d_emission_au_sol_et_atterrissage(self):
        f = flight.Flight()
        self.assertFalse(any(f.update(t, 48, 2, 0.3, 0.5, 0) for t in range(0, 60000, 200)))
        self.assertTrue(f.update(60000, 48, 2, 5.0, 20.0, 0))      # hauteur >= 5 m
        t = 60000
        ems = []
        while f.state == flight.FLYING and t < 200000:
            t += 200
            if f.update(t, 48, 2, 0.2, 1.0, 0): ems.append(t)
        self.assertEqual(f.state, flight.IDLE)
        self.assertGreaterEqual(t - 60200, 30000)
        self.assertFalse(f.update(t + 200, 48, 2, 0.2, 1.0, 0))

    def test_decollage_par_vitesse_tenue_1s(self):
        f = flight.Flight()
        self.assertFalse(f.update(0, 48, 2, 3.5, 0, 0))
        self.assertFalse(f.update(800, 48, 2, 3.5, 0, 0))
        self.assertTrue(f.update(1000, 48, 2, 3.5, 0, 0))
        g = flight.Flight()
        g.update(0, 48, 2, 3.5, 0, 0); g.update(500, 48, 2, 0.5, 0, 0)   # rupture : le compteur repart
        self.assertFalse(g.update(1200, 48, 2, 3.5, 0, 0))

    def test_decollage_par_vz(self):
        f = flight.Flight()
        self.assertFalse(f.update(0, 48, 2, 0, 1, 1.5))
        self.assertTrue(f.update(1000, 48, 2, 0, 2, 1.5))


class T5_C_equivaut_Python(unittest.TestCase):
    def test_identifiants(self):
        for a in ("000 NMR 1", "abc xyz a1", "123 456 ABCDEF"):
            m, mo, s = a.split()
            self.assertEqual(c_run(["id " + a])[0], frames.build_fr_id(m, mo, s))
        self.assertEqual(c_run(["id 00 NMR 1"])[0], "ERR")

    def test_trames_aleatoires_identiques(self):
        rnd = random.Random(1234)
        cmds, refs = [], []
        for i in range(500):
            lat, lon = rnd.uniform(-90, 90), rnd.uniform(-180, 180)
            tl_, tn = rnd.uniform(-90, 90), rnd.uniform(-180, 180)
            alt, h = rnd.randint(-500, 4000), rnd.randint(-50, 500)
            sp, co = rnd.randint(0, 120), rnd.randint(0, 359)
            ident = frames.build_fr_id("000", "ABC", str(rnd.randint(1, 10**9)))
            seq, ts = rnd.randint(0, 4095), rnd.randint(0, 2**40)
            lat, lon, tl_, tn = (round(x, 5) for x in (lat, lon, tl_, tn))
            cmds.append(f"beacon {ident} {lat!r} {lon!r} {alt} {h} {tl_!r} {tn!r} {sp} {co} {seq} {ts} {MAC.hex()}")
            tl = frames.build_tlvs(ident, lat, lon, alt, h, tl_, tn, sp, co)
            refs.append(frames.build_beacon(MAC, seq, ts, tl).hex())
        got = c_run(cmds)
        self.assertEqual(len(got), len(refs))
        for i, (g, r) in enumerate(zip(got, refs)):    # pas d'assertEqual sur les listes : le diff serait tres lent
            if g != r:
                self.fail(f"trame {i} differente\n C : {g}\n Py: {r}")

    def test_cas_limites_refuses(self):
        r = c_run([f"beacon {ID} 91.0 2.0 0 0 48 2 0 0 0 0 {MAC.hex()}", f"beacon {ID} 48 181 0 0 48 2 0 0 0 0 {MAC.hex()}",
                   f"beacon {ID} 48 2 40000 0 48 2 0 0 0 0 {MAC.hex()}", f"beacon {ID} 48 2 0 0 48 2 300 0 0 0 {MAC.hex()}"])
        self.assertTrue(all(x.startswith("ERR") for x in r))

    def test_decollage_vitesse_et_vz_identiques(self):
        """Sequences dirigees (le hasard ne couvre pas la tenue de 1 s ni la rupture du compteur)."""
        seqs = {
            "vitesse_tenue": [(0, 3.5, 0, 0), (800, 3.5, 0, 0), (1000, 3.5, 0, 0)],
            "vitesse_rompue": [(0, 3.5, 0, 0), (500, 0.5, 0, 0), (1200, 3.5, 0, 0), (2100, 3.5, 0, 0)],
            "vz_tenue": [(0, 0, 1, 1.5), (900, 0, 1, 1.5), (1000, 0, 1, 1.5)],
            "vz_rompue": [(0, 0, 1, 1.5), (500, 0, 1, 0.2), (1200, 0, 1, 1.5), (1900, 0, 1, 1.5)],
            "hauteur": [(0, 0, 4.9, 0), (200, 0, 5.0, 0)],
        }
        for nom, seq in seqs.items():
            f = flight.Flight()
            ref = [str(int(f.update(t, 48, 2, sp, h, vz))) for (t, sp, h, vz) in seq]
            got = c_run([f"flight {t} 48 2 {sp} {h} {vz}" for (t, sp, h, vz) in seq])
            self.assertEqual(got, ref, nom)

    def test_cadence_identique_sur_trajectoires(self):
        rnd = random.Random(7)
        pts, lat, lon, t = [], 48.0, 2.0, 0
        for i in range(3000):
            t += 200
            ph = (i // 400) % 3
            sp = (0.0, 12.0, 0.4)[ph] + rnd.uniform(0, 0.8)
            h = (0.5, 60.0, 1.0)[ph] + rnd.uniform(0, 1)
            lat += sp * 0.2 / 111194.9266
            pts.append((t, lat, lon, sp, h, rnd.uniform(-1, 2)))
        f = flight.Flight()
        ref = [str(int(f.update(*p))) for p in pts]
        got = c_run([f"flight {p[0]} {p[1]!r} {p[2]!r} {p[3]!r} {p[4]!r} {p[5]!r}" for p in pts])
        self.assertEqual(len(got), len(ref))
        bad = [i for i, (g, r) in enumerate(zip(got, ref)) if g != r]
        self.assertEqual(bad[:5], [], "premiers points divergents (indices)")
        self.assertIn("1", ref)


def nmea(body):
    x = 0
    for ch in body: x ^= ord(ch)
    return f"${body}*{x:02X}"


class T8_GNSS(unittest.TestCase):
    def test_gga(self):
        r = gnss.parse_nmea(nmea("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"))
        self.assertAlmostEqual(r["lat"], 48.1173, 4); self.assertAlmostEqual(r["lon"], 11.516667, 5)
        self.assertEqual((r["quality"], r["sats"]), (1, 8)); self.assertAlmostEqual(r["geoid"], 46.9)

    def test_rmc_hemispheres_et_vitesse(self):
        r = gnss.parse_nmea(nmea("GNRMC,123519,A,4807.038,S,01131.000,W,022.4,084.4,230394,003.1,W"))
        self.assertTrue(r["valid"]); self.assertLess(r["lat"], 0); self.assertLess(r["lon"], 0)
        self.assertAlmostEqual(r["speed_ms"], 22.4 * 0.514444, 4)

    def test_vtg_gsa(self):
        v = gnss.parse_nmea(nmea("GPVTG,054.7,T,034.4,M,005.5,N,010.2,K,A"))
        self.assertAlmostEqual(v["speed_ms"], 10.2 / 3.6, 4)
        g = gnss.parse_nmea(nmea("GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1"))
        self.assertEqual((g["fix"], g["hdop"]), (3, 1.3))

    def test_invalides(self):
        good = nmea("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,")
        self.assertIsNone(gnss.parse_nmea(good[:-2] + "00"))
        self.assertIsNone(gnss.parse_nmea("$GPGGA,tronquee"))
        vide = gnss.parse_nmea(nmea("GPGGA,,,,,,0,00,,,M,,M,,"))   # phrase valide sans fix : coordonnees absentes
        self.assertEqual((vide["quality"], vide["lat"], vide["lon"]), (0, None, None))
        self.assertIsNone(gnss.parse_nmea(nmea("GPGGA,1,xx,N,yy,E,1,08,0.9,5,M,4,M,,")))

    def test_ubx_pvt(self):
        p = bytearray(92)
        struct.pack_into("<I", p, 0, 1234567); p[20], p[21], p[23] = 3, 1, 12
        struct.pack_into("<iiii", p, 24, int(2.5e7), int(48.15278e7), 150000, 100000)
        struct.pack_into("<iiiii", p, 48, 0, 0, -1500, 12000, int(90e5))
        fr = gnss.ubx_frame(0x01, 0x07, bytes(p))
        r = gnss.parse_ubx_pvt(fr)
        self.assertTrue(r["valid"]); self.assertAlmostEqual(r["lat"], 48.15278, 6)
        self.assertAlmostEqual(r["speed_ms"], 12.0); self.assertAlmostEqual(r["vz_ms"], 1.5)
        self.assertAlmostEqual(r["alt_ellipsoid_m"], 150.0)
        bad = bytearray(fr); bad[10] ^= 1
        self.assertIsNone(gnss.parse_ubx_pvt(bytes(bad)))
        self.assertIsNone(gnss.parse_ubx_pvt(fr[:-1]))


class Schema(unittest.TestCase):
    def test_defauts_valides_et_rf_coupe(self):
        d = config_gen.defaults()
        self.assertEqual(config_gen.validate(d), [])
        self.assertIs(d["rf_enabled"], False)

    def test_rejets(self):
        d = config_gen.defaults()
        for k, v in (("tx_power_dbm", 21), ("wifi_channel", 0), ("fr_manufacturer", "00"), ("trigger", "armed"),
                     ("period_ms", 3001), ("rf_enabled", 1), ("distance_m", 31)):
            c = dict(d); c[k] = v
            self.assertTrue(config_gen.validate(c), k)
        c = dict(d); c["inconnu"] = 1
        self.assertTrue(config_gen.validate(c))

    def test_genere_a_jour(self):
        paths = [os.path.join(ROOT, p) for p in ("firmware/include/config_gen.h", "app/balise_core/config_gen.py")]
        def lire():
            out = []
            for p in paths:
                with open(p, encoding="utf-8") as fh:
                    out.append(fh.read())
            return out
        before = lire()
        subprocess.run([sys.executable, os.path.join(ROOT, "tools/gen_config.py")], check=True, capture_output=True)
        self.assertEqual(before, lire())


if __name__ == "__main__":
    unittest.main(verbosity=1)
