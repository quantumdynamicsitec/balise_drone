"""T3 : le C du firmware (odid.c) contre la reference Python (balise_core/odid.py), cas valides et invalides tires au hasard.
Banc : voir docs/TESTS.md (odid.c est dans la commande de compilation). Identifiants et textes fictifs ; aucun secret d'exploitant."""
import os, random, subprocess, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from balise_core import odid
from balise_core.odid import OdidError

C_REF = os.environ.get("C_REF", "/tmp/c_ref")

DEFAULTS = odid.SCENE_DEFAULTS      # identiques a odid_scene_init() dans firmware/src/odid.c
STRINGS = ("uas_id", "operator_id", "self_text", "ssid")


def line(sc):
    parts = []
    for k, v in sc.items():
        parts.append(f"{k} s:{str(v).encode('latin-1').hex()}" if k in STRINGS else f"{k} {v!r}" if isinstance(v, float) else f"{k} {v}")
    return f"odid {len(sc)} " + " ".join(parts)


def py_build(sc):
    r = odid.build_scene(sc)
    return [r[n] for n in odid.SCENE_NAMES]


def c_run(scenes):
    r = subprocess.run([C_REF], input="\n".join(line(s) for s in scenes) + "\n", capture_output=True, text=True, check=True)
    return r.stdout.split("\n")[:-1]


def expected(sc):
    try:
        return " ".join(py_build(sc))
    except OdidError:
        return "ERR"


R = random.Random(2026)
ALPHA = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789 -_./"


def valid_scene():
    return dict(
        ua_type=R.randint(0, 15), id_type=R.randint(0, 15), uas_id="".join(R.choice(ALPHA) for _ in range(R.randint(0, 20))),
        operator_id="".join(R.choice(ALPHA) for _ in range(R.randint(0, 20))), self_text="".join(R.choice(ALPHA) for _ in range(R.randint(0, 23))),
        ssid="".join(R.choice(ALPHA) for _ in range(R.randint(1, 32))),
        status=R.randint(0, 15), direction=round(R.uniform(0, 360), 3), speed_h=round(R.uniform(0, 254.25), 3), speed_v=round(R.uniform(-62, 62), 3),
        lat=round(R.uniform(-90, 90), 7), lon=round(R.uniform(-180, 180), 7), alt_baro=round(R.uniform(-1000, 31767.5), 2),
        alt_geo=round(R.uniform(-1000, 31767.5), 2), height_type=R.randint(0, 1), height=round(R.uniform(-1000, 31767.5), 2),
        h_acc=R.randint(0, 15), v_acc=R.randint(0, 15), baro_acc=R.randint(0, 15), speed_acc=R.randint(0, 15), ts=round(R.uniform(0, 3600), 2),
        ts_acc=R.randint(0, 15), op_lat=round(R.uniform(-90, 90), 7), op_lon=round(R.uniform(-180, 180), 7), op_loc_type=R.randint(0, 3),
        classification=R.randint(0, 7), area_count=R.randint(0, 65535), area_radius=R.randint(0, 2550), area_ceiling=round(R.uniform(-1000, 31767.5), 1),
        area_floor=round(R.uniform(-1000, 31767.5), 1), category_eu=R.randint(0, 15), class_eu=R.randint(0, 15), op_alt=round(R.uniform(-1000, 31767.5), 1),
        sys_ts=R.randint(0, 2**32 - 1), mac="".join(R.choice("0123456789abcdef") for _ in range(12)), counter=R.randint(0, 255), seq=R.randint(0, 65535),
        ts_us=R.randint(0, 2**40))


# Valeurs aux limites ou hors limites, par champ
EDGES = dict(
    direction=[0, 359.5, 360, 360.5, 361, 362, -0.1, 179.5, 180], speed_h=[0, 63.75, 63.76, 254.25, 254.5, 255, 255.5, -0.1], speed_v=[-62, -62.1, 62, 62.5, 63, 63.5, -64],
    lat=[90, -90, 90.0000001, -91], lon=[180, -180, 180.1, -181], alt_baro=[-1000, -1000.5, 31767.5, 31767.6, 0], alt_geo=[-1000.1, 31767.5, 31768],
    height=[-1000, 31767.5, 31767.75], ts=[0, 3600, 3600.1, 65535, -0.1, 0.05, 0.04], status=[0, 15, 16, 255], height_type=[0, 1, 2],
    h_acc=[15, 16], ts_acc=[15, 16], op_loc_type=[3, 4], classification=[7, 8], area_radius=[0, 9, 10, 2550, 2551, 1999], area_count=[0, 65535, 65536],
    counter=[0, 255, 256, 65535], category_eu=[15, 16], class_eu=[15, 16], ua_type=[15, 16], id_type=[15, 16], sys_ts=[0, 4294967295, 4294967296],
    op_alt=[31767.5, 31768, -1001], area_ceiling=[-1000, 31768], area_floor=[-1001, 0], op_lat=[90.1], op_lon=[-180.1],
    uas_id=["X" * 20, "X" * 21, "", "a b"], operator_id=["Y" * 20, "Y" * 21], self_text=["Z" * 23, "Z" * 24], ssid=["S", "S" * 32, "S" * 33, ""],
    mac=["000000000000", "ffffffffffff"])


class CContrePython(unittest.TestCase):
    def comparer(self, scenes):
        out = c_run(scenes)
        self.assertEqual(len(out), len(scenes))
        for i, (sc, got) in enumerate(zip(scenes, out)):
            want = expected(sc)
            if got != want:
                diffs = [n for n, (a, b) in zip(("basic", "location", "self", "system", "operator", "pack", "wifi", "bt4"), zip(got.split(), want.split())) if a != b]
                self.fail(f"cas {i} : {sc}\n  C : {got[:120]}\n  Py: {want[:120]}\n  champs differents : {diffs}")

    def test_defauts(self):
        self.comparer([{}])
        self.assertNotEqual(expected({}), "ERR")

    def test_aleatoire_valide(self):
        scenes = [valid_scene() for _ in range(400)]
        self.assertTrue(all(expected(s) != "ERR" for s in scenes))          # le tirage est bien valide : la comparaison porte sur des octets
        self.comparer(scenes)

    def test_limites_champ_par_champ(self):
        scenes = [{k: v} for k, vals in EDGES.items() for v in vals]
        errs = sum(expected(s) == "ERR" for s in scenes)
        self.assertGreater(errs, 40)                                         # il y a des cas refuses ET des cas acceptes
        self.assertGreater(len(scenes) - errs, 40)
        self.comparer(scenes)

    def test_melanges_aleatoires(self):
        scenes = []
        for _ in range(300):
            sc = valid_scene()
            for k in R.sample(sorted(EDGES), R.randint(1, 3)):
                sc[k] = R.choice(EDGES[k])
            scenes.append(sc)
        self.comparer(scenes)

    def test_message_pack_seul(self):
        """Regles de composition du pack : taille 1 a 9, un seul Location, Self-ID, System et Operator ID, pas de pack imbriqué."""
        rnd = random.Random(5)
        cases = [[]]
        for _ in range(400):
            cases.append([bytes([(rnd.choice((0, 0, 1, 3, 4, 5, 0xF)) << 4) | 2]) + bytes(rnd.randrange(256) for _ in range(24)) for _ in range(rnd.randint(0, 11))])
        lines = [f"opack {len(c)} " + " ".join(m.hex() for m in c) for c in cases]
        out = subprocess.run([C_REF], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True).stdout.split("\n")[:-1]
        accepted = 0
        for c, got in zip(cases, out):
            try:
                want = odid.encode_pack(c).hex()
                accepted += 1
            except OdidError:
                want = "ERR"
            if got != want:
                self.fail(f"types {[m[0] >> 4 for m in c]} : C {got[:40]} contre Python {want[:40]}")
        self.assertGreater(accepted, 20)
        self.assertGreater(len(cases) - accepted, 100)                         # des refus ET des acceptations sont bien comparés

    def test_numero_exploitant_public(self):
        cases = ["ZZZfictif0000000", "", "zzzfictif0000000", "ZZZFictif0000000", "ZZZfictif00000000", "ZZZfictif000000", "ZZZfictif000000!", "ZZ1fictif0000000"]
        out = subprocess.run([C_REF], input="".join(f"opub {c.encode().hex() or '-'}\n" for c in cases), capture_output=True, text=True, check=True).stdout.split("\n")[:-1]
        self.assertEqual(out, [("1" if odid.operator_public_valid(c) else "0") for c in cases])
        self.assertEqual(out[0], "1")


if __name__ == "__main__":
    unittest.main()
