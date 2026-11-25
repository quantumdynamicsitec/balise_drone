"""Client serie, profils et application (sans interface graphique ni port serie)."""
import os, py_compile, sys, tempfile, unittest
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "app"))
from balise_core import client, profiles, config_gen
from balise_core.client import BaliseClient, BaliseError

APP = os.path.join(os.path.dirname(__file__), "..", "app", "balise_drone.py")


class Rec:
    def __init__(self, reply=None):
        self.sent, self.reply = [], reply or {"ok": True}

    def send(self, o, wait=0):
        self.sent.append(o)
        return self.reply


class ClientTest(unittest.TestCase):
    def test_set_config_valide_envoye(self):
        t = Rec(); BaliseClient(t).set_config("wifi_channel", 6)
        self.assertEqual(t.sent, [{"cmd": "set_config", "key": "wifi_channel", "value": 6}])

    def test_invalides_jamais_envoyes(self):
        t = Rec(); c = BaliseClient(t)
        for k, v in (("wifi_channel", 14), ("tx_power_dbm", 21), ("fr_model", "AB"), ("trigger", "armed"), ("inconnu", 1)):
            with self.assertRaises(BaliseError): c.set_config(k, v)
        with self.assertRaises(BaliseError): c.set_config("rf_enabled", True)
        self.assertEqual(t.sent, [])

    def test_erreur_carte_remontee(self):
        with self.assertRaises(BaliseError): BaliseClient(Rec({"ok": False, "err": "x"})).status()

    def test_get_config_filtre_champs(self):
        r = {"ok": True, "wifi_channel": 6, "fr_id": "X", "schema": 1}
        self.assertEqual(BaliseClient(Rec(r)).get_config(), {"wifi_channel": 6})

    def test_enable_rf_demande_confirmation_explicite(self):
        t = Rec(); BaliseClient(t).enable_rf(True, "EMISSION-REGLEMENTAIRE")
        self.assertEqual(t.sent[0]["confirm"], "EMISSION-REGLEMENTAIRE")


class ProfilesTest(unittest.TestCase):
    def test_aller_retour_sans_rf(self):
        with tempfile.TemporaryDirectory() as d:
            cfg = dict(config_gen.defaults(), fr_model="XYZ", rf_enabled=True)
            profiles.save("p1", cfg, d)
            got = profiles.load("p1", d)
            self.assertEqual((got["fr_model"], got["rf_enabled"]), ("XYZ", False))

    def test_noms_dangereux_refuses(self):
        with tempfile.TemporaryDirectory() as d:
            for n in ("../x", "a/b", "", "a" * 41, "a.b"):
                with self.assertRaises(ValueError): profiles.save(n, config_gen.defaults(), d)
                with self.assertRaises(ValueError): profiles.load(n, d)

    def test_secrets_et_invalides_refuses(self):
        with tempfile.TemporaryDirectory() as d:
            with self.assertRaises(ValueError): profiles.save("p", dict(config_gen.defaults(), operator_secret="ABC"), d)
            with self.assertRaises(ValueError): profiles.save("p", dict(config_gen.defaults(), wifi_channel=0), d)
            self.assertEqual(os.listdir(d), [])

    def test_fichier_altere_refuse(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "p.json"), "w") as fh: fh.write('{"schema_version": 1, "config": {"wifi_channel": 99}}')
            with self.assertRaises(ValueError): profiles.load("p", d)
            with open(os.path.join(d, "q.json"), "w") as fh: fh.write('{"schema_version": 2, "config": {}}')
            with self.assertRaises(ValueError): profiles.load("q", d)


class AppTest(unittest.TestCase):
    def test_syntaxe_application(self):
        py_compile.compile(APP, cfile=os.path.join(tempfile.gettempdir(), "balise_drone.pyc"), doraise=True)


if __name__ == "__main__":
    unittest.main()


class InterfaceHelpersTest(unittest.TestCase):
    """Fonctions de l'interface qui ne demandent pas PySide6."""
    @classmethod
    def setUpClass(cls):
        import importlib.util
        spec = importlib.util.spec_from_file_location("balise_drone_ui", APP)
        cls.ui = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.ui)

    def test_port_prefere(self):
        f = self.ui.preferred_port
        self.assertEqual(f(["COM4 - Lien série sur Bluetooth standard (COM4)", "COM9 - Silicon Labs CP210x USB to UART Bridge (COM9)"]), 1)
        self.assertEqual(f(["COM4 - Bluetooth", "COM3 - Intel AMT SOL (COM3)"]), 1)
        self.assertEqual(f(["COM4 - Bluetooth"]), 0)
        self.assertEqual(f([]), 0)

    def test_journal_sans_valeurs(self):
        t = self.ui.format_journal([{"key": "wifi_channel", "admin": True, "t_ms": 2500}, {"key": "trigger", "admin": False, "t_ms": 100}])
        self.assertIn("wifi_channel", t)
        self.assertIn("administrateur", t)
        self.assertIn("utilisateur", t)
        self.assertEqual(self.ui.format_journal([]), "Journal vide.")
