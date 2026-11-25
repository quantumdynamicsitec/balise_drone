"""PBKDF2 (C contre hashlib), politique d'acces, journal, UBX en flux (C contre Python)."""
import hashlib, os, random, struct, subprocess, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from balise_core import gnss

C_REF = os.environ.get("C_REF", "/tmp/c_ref")


def c_run(lines):
    r = subprocess.run([C_REF], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return r.stdout.split("\n")[:-1]


class Pbkdf2(unittest.TestCase):
    def test_c_contre_hashlib(self):
        rnd = random.Random(2)
        cases = [(b"password", b"salt", 1, 32), (b"password", b"salt", 4096, 32), (b"x" * 100, b"s" * 40, 3, 70), (b"", b"salt", 2, 32)] + [(b"k" * n, b"salt", 2, 32) for n in (63, 64, 65, 66)]
        for _ in range(15):
            cases.append((bytes(rnd.randrange(256) for _ in range(rnd.randint(1, 90))), bytes(rnd.randrange(256) for _ in range(rnd.randint(1, 64))), rnd.randint(1, 300), rnd.randint(1, 80)))
        cases = [c for c in cases if c[0]]                  # le banc lit des mots de passe en hexadecimal non vides
        out = c_run([f"pbkdf2 {pw.hex()} {sl.hex()} {it} {dk}" for pw, sl, it, dk in cases])
        for (pw, sl, it, dk), got in zip(cases, out):
            self.assertEqual(got, hashlib.pbkdf2_hmac("sha256", pw, sl, it, dk).hex())


class Acces(unittest.TestCase):
    def test_matrice(self):
        keys = ["wifi_channel", "tx_power_dbm", "period_ms", "distance_m", "fr_manufacturer", "fr_model", "fr_serial", "trigger",
                "takeoff_speed_ms", "takeoff_height_m", "landing_hold_s", "rf_enabled", "inconnu"]
        combos = [(k, a, s) for k in keys for a in (0, 1) for s in (0, 1)]
        out = c_run([f"access {k} {a} {s}" for k, a, s in combos])
        for (k, a, s), got in zip(combos, out):
            if k in ("rf_enabled", "inconnu"): exp = -2
            elif k in ("wifi_channel", "tx_power_dbm", "period_ms", "distance_m"): exp = 0 if a else -1
            elif k.startswith("fr_"): exp = -1 if (s and not a) else 0
            else: exp = 0
            self.assertEqual(int(got), exp, (k, a, s))


class Journal(unittest.TestCase):
    def test_anneau_de_20(self):
        out = c_run(["journal 0", "journal 1", "journal 20", "journal 25", "journal 47"])
        self.assertEqual(out[0].split()[0], "0"); self.assertEqual(out[0].split()[1], "-")
        self.assertEqual(out[1].split()[:2], ["1", "k0:0:0"])
        self.assertEqual(out[2].split()[:4], ["20", "k19:190:1", "k18:180:0", "k17:170:1"])
        self.assertEqual(out[3].split()[:4], ["20", "k24:240:0", "k23:230:1", "k22:220:0"])     # les 5 premieres sont ecrasees
        self.assertEqual(out[4].split()[:2], ["20", "k46:460:0"])
        self.assertTrue(all(o.split()[-1] == "1" for o in out))                                # hors limites : NULL


def pvt(rnd, i):
    p = bytearray(92)
    struct.pack_into("<I", p, 0, 1000 * i); p[20] = rnd.choice([0, 2, 3, 3, 4]); p[21] = rnd.choice([0, 1, 1]); p[23] = rnd.randint(0, 30)
    struct.pack_into("<iiii", p, 24, rnd.randint(-1799999999, 1799999999), rnd.randint(-899999999, 899999999), rnd.randint(-100000, 4000000), rnd.randint(-100000, 4000000))
    struct.pack_into("<iiiii", p, 48, 0, 0, rnd.randint(-5000, 5000), rnd.randint(0, 90000), rnd.randint(-36000000, 72000000))
    return gnss.ubx_frame(0x01, 0x07, bytes(p))


class Ubx(unittest.TestCase):
    def test_octets_de_controle_un_par_un(self):
        rnd = random.Random(4)
        f = pvt(rnd, 1)
        good = gnss.parse_ubx_pvt(f)
        for idx in (98, 99):                       # CK_A seul, puis CK_B seul
            bad = bytearray(f); bad[idx] ^= 0x01
            self.assertEqual(c_run(["ubx " + bytes(bad).hex()])[-1], "END 0", idx)
        self.assertEqual(c_run(["ubx " + f.hex()])[-1], "END 1")
        self.assertIsNotNone(good)

    def test_flux_contre_python(self):
        rnd = random.Random(8)
        stream, expected = b"", []
        for i in range(60):
            stream += bytes(rnd.randrange(256) for _ in range(rnd.randint(0, 12)))               # bruit entre trames
            f = pvt(rnd, i)
            kind = rnd.choice(["ok", "ok", "ok", "crc", "autre", "court"])
            if kind == "crc": f = f[:30] + bytes([f[30] ^ 0x55]) + f[31:]
            elif kind == "autre": f = gnss.ubx_frame(0x01, 0x03, bytes(52))
            elif kind == "court": f = f[:40]
            stream += f
            r = gnss.parse_ubx_pvt(f) if kind == "ok" else None
            if r: expected.append(r)
        stream += pvt(rnd, 99)
        expected.append(gnss.parse_ubx_pvt(stream[-100:]))
        out = c_run(["ubx " + stream.hex()])
        self.assertEqual(out[-1], f"END {len(expected)}")
        got = out[:-1]
        self.assertGreaterEqual(len(expected), 20)
        for g, e in zip(got, expected):
            p = g.split()
            self.assertEqual((int(p[0]), int(p[1]), int(p[2]), int(p[3])), (e["itow_ms"], e["fix"], int(e["valid"]), e["sats"]))
            for a, b in zip(p[4:], (e["lat"], e["lon"], e["alt_ellipsoid_m"], e["alt_msl_m"], e["speed_ms"], e["vz_ms"], e["course"])):
                self.assertAlmostEqual(float(a), b, places=4)


if __name__ == "__main__":
    unittest.main()
