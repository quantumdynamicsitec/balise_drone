"""Tests T6 (inhibition), T8 sur le C (NMEA), validateur de configuration genere en C."""
import math, os, random, subprocess, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from balise_core import gnss, config_gen

C_REF = os.environ.get("C_REF", "/tmp/c_ref")


def c_run(lines):
    r = subprocess.run([C_REF], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return r.stdout.split("\n")[:-1]


def nmea(body):
    x = 0
    for ch in body: x ^= ord(ch)
    return f"${body}*{x:02X}"


def fmt(v):
    return "nan" if v is None or (isinstance(v, float) and math.isnan(v)) else v


class NmeaC(unittest.TestCase):
    LINES = [
        nmea("GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,"),
        nmea("GNGGA,000000.00,4807.038,S,01131.000,W,2,12,0.7,12.5,M,46.9,M,,"),
        nmea("GPGGA,,,,,,0,00,,,M,,M,,"),
        nmea("GNRMC,123519,A,4807.038,S,01131.000,W,022.4,084.4,230394,003.1,W"),
        nmea("GPRMC,123519,V,,,,,,,230394,,"),
        nmea("GPVTG,054.7,T,034.4,M,005.5,N,010.2,K,A"),
        nmea("GPGSA,A,3,04,05,,09,12,,,24,,,,,2.5,1.3,2.1"),
        nmea("GPGGA,1,xx,N,yy,E,1,08,0.9,5,M,4,M,,"),
        nmea("GPGGA,tronquee"),
        nmea("GPGLL,4807.038,N,01131.000,E,123519,A"),
        nmea("GPGSA,A,3,04,05"), nmea("GPRMC,123519,A,4807.038"), nmea("GPVTG,054.7"), nmea("GPGGA,123519,4807.038,N,01131.000,E,1,08"),
        "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*00",
        "n'importe quoi",
    ]

    def compare(self, line, got):
        ref = gnss.parse_nmea(line)
        if ref is None:
            self.assertEqual(got, "NONE", line); return
        p = got.split()
        self.assertEqual(p[0], {"GGA": "G", "RMC": "R", "VTG": "V", "GSA": "S"}[ref["type"]], line)
        vals = dict(zip(("lat", "lon", "speed_ms", "course", "alt_msl", "geoid", "hdop", "pdop"), p[5:]))
        for k, v in vals.items():
            r = fmt(ref.get(k))
            if r == "nan": self.assertEqual(v, "nan", f"{k} {line}")
            else: self.assertAlmostEqual(float(v), float(r), places=5, msg=f"{k} {line}")
        if ref["type"] == "GGA": self.assertEqual((int(p[1]), int(p[2])), (ref["quality"], ref["sats"]))
        if ref["type"] == "RMC": self.assertEqual(int(p[4]), int(ref["valid"]))
        if ref["type"] == "GSA": self.assertEqual(int(p[3]), ref["fix"])

    def test_phrases_fixes(self):
        got = c_run([f"nmea {l}" for l in self.LINES])
        for l, g in zip(self.LINES, got): self.compare(l, g)

    def test_aleatoire(self):
        rnd = random.Random(5)
        lines = []
        for _ in range(300):
            la, lo = rnd.uniform(0, 89), rnd.uniform(0, 179)
            lat = f"{int(la):02d}{(la - int(la)) * 60:07.4f}"; lon = f"{int(lo):03d}{(lo - int(lo)) * 60:07.4f}"
            lines.append(nmea(f"GPGGA,120000,{lat},{rnd.choice('NS')},{lon},{rnd.choice('EW')},{rnd.randint(0, 2)},{rnd.randint(0, 20):02d},{rnd.uniform(.5, 5):.1f},{rnd.uniform(-50, 3000):.1f},M,{rnd.uniform(-60, 60):.1f},M,,"))
            lines.append(nmea(f"GNRMC,120000,{rnd.choice('AV')},{lat},N,{lon},E,{rnd.uniform(0, 80):.1f},{rnd.uniform(0, 360):.1f},010125,,"))
        got = c_run([f"nmea {l}" for l in lines])
        for l, g in zip(lines, got): self.compare(l, g)


class ConfigC(unittest.TestCase):
    def test_c_equivaut_python(self):
        rnd = random.Random(9)
        cases = []
        for k, f in config_gen.FIELDS.items():
            if f["type"] == "bool": cases += [(k, "true", True), (k, "false", False), (k, "1", None), (k, "oui", None)]
            elif f["type"] == "int":
                for v in (f["min"] - 1, f["min"], f["max"], f["max"] + 1, (f["min"] + f["max"]) // 2): cases.append((k, str(v), v))
                cases.append((k, "abc", None)); cases.append((k, "", None))
            elif f["type"] == "string":
                for v in ("000", "ABC", "a1b", "AB", "ABCD", "A-C", "1", "1" * 24, "1" * 25, "ab", ""): cases.append((k, v, v))
            else:
                for v in f["values"] + ["armed", ""]: cases.append((k, v, v))
        cases.append(("inconnu", "1", None))
        out = c_run([f"cfg {k} {v if v != '' else 'x'}" for k, v, _ in cases])
        for (k, v, pv), got in zip(cases, out):
            v = v if v != "" else "x"
            if k == "inconnu":
                self.assertEqual(int(got), -1); continue
            f = config_gen.FIELDS[k]
            if f["type"] == "bool": val = {"true": True, "false": False}.get(v, "?")
            elif f["type"] == "int":
                try: val = int(v)
                except ValueError: val = "?"
            else: val = v
            py_ok = not config_gen.validate(dict(config_gen.defaults(), **{k: val}))
            self.assertEqual(int(got) == 0, py_ok, f"{k}={v!r}")


class T6_Inhibition(unittest.TestCase):
    def test_rf_coupe_aucune_emission(self):
        rnd = random.Random(3)
        lines = [f"gate 0 {rnd.randint(0, 1)} {rnd.randint(0, 1)} {rnd.choice([-1, 0, 1000])} {rnd.randint(0, 100000)} {rnd.randint(0, 1)}" for _ in range(2000)]
        for l in c_run(lines):
            self.assertEqual(l.split()[0], "0"); self.assertEqual(l.split()[1], "0")   # decision 0, compteur d'emissions 0

    def test_sim_et_session_inhibent(self):
        out = c_run(["gate 1 1 1 -1 1000 1", "gate 1 0 1 900 1000 1", "gate 1 0 0 -1 1000 1", "gate 1 0 1 -1 1000 1", "gate 1 0 1 -1 1000 0"])
        self.assertEqual([o.split()[0] for o in out], ["0", "0", "0", "1", "0"])
        e, rf, ses, gn, sim = [int(x) for x in out[-1].split()[1:]]
        self.assertEqual((e, rf, ses, gn, sim), (1, 0, 1, 1, 1))

    def test_session_expire_apres_5s(self):
        out = c_run(["gate 1 0 1 1000 5999 1", "gate 1 0 1 1000 6000 1"])
        self.assertEqual([o.split()[0] for o in out], ["0", "1"])


if __name__ == "__main__":
    unittest.main()
