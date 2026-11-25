"""Balise Drone : application de parametrage (PySide6). --selftest : verifications sans interface."""
import os
import sys
import tempfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from balise_core import config_gen, frames, profiles, flight, gnss  # noqa: E402
from balise_core.client import BaliseClient, BaliseError  # noqa: E402

CONFIRM_RF = "EMISSION-REGLEMENTAIRE"


def selftest():
    """Retourne 0 si tout est bon. N'ecrit que dans un dossier temporaire ; aucun acces a un port serie."""
    fails = []

    def check(ok, msg):
        print(("OK     " if ok else "ECHEC  ") + msg)
        if not ok:
            fails.append(msg)

    check(frames.encode_coord(48.15278, 90).hex() == "004979ae", "vecteur de coordonnees 48,15278")
    check(frames.encode_coord(-48.15278, 90).hex() == "ffb68652", "vecteur de coordonnees -48,15278")
    d = config_gen.defaults()
    check(config_gen.validate(d) == [] and d["rf_enabled"] is False, "configuration par defaut valide, emission coupee")
    with tempfile.TemporaryDirectory() as tmp:
        profiles.save("essai", dict(d, rf_enabled=True), tmp)
        check(profiles.load("essai", tmp)["rf_enabled"] is False, "un profil n'enregistre jamais rf_enabled a vrai")
        try:
            profiles.save("x", dict(d, operator_secret="ABC"), tmp)
            check(False, "refus d'un champ secret")
        except ValueError:
            check(True, "refus d'un champ secret")
        check(profiles.names(tmp) == ["essai"], "liste des profils")
    f = flight.Flight()
    check(f.update(0, 48, 2, 0, 20, 0) is True, "decollage par hauteur : premiere trame immediate")

    class Fake:
        def send(self, o, wait=0):
            return {"ok": True, "rf_enabled": False} if o["cmd"] != "set_config" else {"ok": True}
    c = BaliseClient(Fake())
    try:
        c.set_config("wifi_channel", 99)
        check(False, "valeur hors bornes refusee cote application")
    except BaliseError:
        check(True, "valeur hors bornes refusee cote application")
    try:
        c.set_config("rf_enabled", True)
        check(False, "rf_enabled refuse par set_config")
    except BaliseError:
        check(True, "rf_enabled refuse par set_config")
    try:
        import PySide6  # noqa: F401
        check(True, "PySide6 present : " + PySide6.__version__)
    except ImportError:
        check(False, "PySide6 absent (pip install -r requirements.txt)")
    shortcut = os.path.join(os.path.expanduser("~"), "Desktop", "Balise Drone.lnk")
    print("INFO   raccourci Bureau present :", os.path.exists(shortcut))
    print("RESULTAT :", "tout est bon" if not fails else f"{len(fails)} echec(s)")
    return 1 if fails else 0


def preferred_port(labels):
    """Indice du port le plus probable pour une carte ESP32 (pont USB-série), en évitant les liaisons Bluetooth."""
    keys = ("cp210", "ch340", "ch343", "ch910", "ftdi", "silicon labs", "usb-serial", "usb serial", "usb jtag")
    for i, t in enumerate(labels):
        low = t.lower()
        if "bluetooth" not in low and any(k in low for k in keys):
            return i
    for i, t in enumerate(labels):
        if "bluetooth" not in t.lower():
            return i
    return 0


def format_journal(entries):
    """Texte lisible du journal (aucune valeur n'y figure, seulement la cle, le niveau et l'instant)."""
    if not entries:
        return "Journal vide."
    return "\n".join(f"{e.get('t_ms', 0) / 1000:9.1f} s   {e['key']}   ({'administrateur' if e.get('admin') else 'utilisateur'})" for e in entries)


class SmokeTransport:
    """Carte simulee pour le test de fumee de l'interface (aucun port serie). Mot de passe fictif uniquement."""
    ADMIN_ONLY = {"wifi_channel", "tx_power_dbm", "period_ms", "distance_m"}

    def __init__(self):
        self.cfg = dict(config_gen.defaults())
        self.admin = False
        self.journal = []

    def send(self, o, wait=0):
        c = o["cmd"]
        if c == "status":
            return {"ok": True, "fw": "0.3", "rf_enabled": False, "admin": self.admin, "sealed": False, "password_set": True}
        if c == "heartbeat":
            return {"ok": True}
        if c == "get_config":
            return dict(self.cfg, ok=True)
        if c == "set_config":
            if o["key"] in self.ADMIN_ONLY and not self.admin:
                return {"ok": False, "err": "niveau administrateur requis"}
            self.cfg[o["key"]] = o["value"]
            self.journal.append({"key": o["key"], "admin": self.admin, "t_ms": 1234})
            return {"ok": True}
        if c == "login":
            self.admin = o["password"] == "fictif-12345"
            return {"ok": self.admin, "err": "mot de passe incorrect"} if not self.admin else {"ok": True, "admin": True}
        if c == "logout":
            self.admin = False
            return {"ok": True}
        if c == "journal":
            return {"ok": True, "count": len(self.journal), "entries": list(reversed(self.journal))}
        return {"ok": False, "err": "commande inconnue"}


def run_gui(smoke_png=None):
    from PySide6 import QtCore, QtWidgets
    from balise_core.client import SerialTransport, list_ports

    class Win(QtWidgets.QWidget):
        def __init__(self):
            super().__init__()
            self.setWindowTitle("Balise Drone")
            self.client = None
            self.admin = False
            self.sealed = False
            self.beats = 0
            lay = QtWidgets.QVBoxLayout(self)
            top = QtWidgets.QHBoxLayout()
            self.ports = QtWidgets.QComboBox()
            self.btn_refresh = QtWidgets.QPushButton("Actualiser")
            self.btn_connect = QtWidgets.QPushButton("Se connecter")
            for w in (self.ports, self.btn_refresh, self.btn_connect):
                top.addWidget(w)
            lay.addLayout(top)
            self.status = QtWidgets.QLabel("Non connecté.")
            self.status.setWordWrap(True)
            self.status.setSizePolicy(QtWidgets.QSizePolicy.Preferred, QtWidgets.QSizePolicy.Maximum)
            self.status.setMinimumHeight(44)
            lay.addWidget(self.status)

            acc = QtWidgets.QGroupBox("Accès")
            al = QtWidgets.QVBoxLayout(acc)
            self.access_label = QtWidgets.QLabel("Niveau : non connecté.")
            al.addWidget(self.access_label)
            r1 = QtWidgets.QHBoxLayout()
            self.pw = QtWidgets.QLineEdit()
            self.pw.setEchoMode(QtWidgets.QLineEdit.Password)
            self.pw.setPlaceholderText("Mot de passe administrateur")
            self.btn_login = QtWidgets.QPushButton("Connexion administrateur")
            self.btn_logout = QtWidgets.QPushButton("Déconnexion")
            for w in (self.pw, self.btn_login, self.btn_logout):
                r1.addWidget(w)
            al.addLayout(r1)
            r2 = QtWidgets.QHBoxLayout()
            self.btn_setpw = QtWidgets.QPushButton("Définir le mot de passe")
            self.btn_seal = QtWidgets.QPushButton("Sceller / desceller les identifiants")
            self.btn_journal = QtWidgets.QPushButton("Journal")
            self.btn_reset = QtWidgets.QPushButton("Réinitialiser la carte…")
            for w in (self.btn_setpw, self.btn_seal, self.btn_journal, self.btn_reset):
                r2.addWidget(w)
            al.addLayout(r2)
            lay.addWidget(acc)

            form = QtWidgets.QFormLayout()
            self.fields = {}
            for k, f in config_gen.FIELDS.items():
                if k == "rf_enabled":
                    continue
                if f["type"] == "enum":
                    w = QtWidgets.QComboBox()
                    w.addItems(f["values"])
                elif f["type"] == "int":
                    w = QtWidgets.QSpinBox()
                    w.setRange(f["min"], f["max"])
                else:
                    w = QtWidgets.QLineEdit()
                w.setToolTip(f["doc"])
                self.fields[k] = w
                form.addRow(k, w)
            lay.addLayout(form)
            row = QtWidgets.QHBoxLayout()
            self.btn_read = QtWidgets.QPushButton("Lire la carte")
            self.btn_write = QtWidgets.QPushButton("Écrire sur la carte")
            self.btn_save = QtWidgets.QPushButton("Enregistrer le profil")
            self.btn_load = QtWidgets.QPushButton("Charger un profil")
            for w in (self.btn_read, self.btn_write, self.btn_save, self.btn_load):
                row.addWidget(w)
            lay.addLayout(row)
            row2 = QtWidgets.QHBoxLayout()
            self.btn_radio = QtWidgets.QPushButton("Test radio neutre (30 s)")
            self.btn_rf = QtWidgets.QPushButton("Émission réglementaire…")
            row2.addWidget(self.btn_radio)
            row2.addWidget(self.btn_rf)
            lay.addLayout(row2)
            lay.addStretch(1)
            for b, fn in ((self.btn_refresh, self.refresh), (self.btn_connect, self.connect), (self.btn_read, self.read),
                          (self.btn_write, self.write), (self.btn_save, self.save_profile), (self.btn_load, self.load_profile),
                          (self.btn_radio, self.radio), (self.btn_rf, self.rf), (self.btn_login, self.login),
                          (self.btn_logout, self.logout), (self.btn_setpw, self.set_password), (self.btn_seal, self.seal),
                          (self.btn_journal, self.show_journal), (self.btn_reset, self.factory_reset)):
                b.clicked.connect(fn)
            self.timer = QtCore.QTimer(self)               # session de configuration : battement < 5 s
            self.timer.timeout.connect(self.beat)
            self.refresh()

        def say(self, text):
            self.status.setText(text)

        def guard(fn):
            def w(self, *a):
                try:
                    return fn(self, *a)
                except Exception as e:  # noqa: BLE001
                    self.say(f"Erreur : {e}")
            return w

        @guard
        def refresh(self, *_):
            self.ports.clear()
            for dev, desc in list_ports():
                self.ports.addItem(f"{dev} - {desc}", dev)
            self.ports.setCurrentIndex(preferred_port([self.ports.itemText(i) for i in range(self.ports.count())]))

        def attach(self, client):
            """Branche un client (carte réelle ou simulée) et affiche l'état."""
            self.client = client
            st = self.client.status()
            self.timer.start(2000)
            self.show_access(st)
            self.say(f"Connecté. Micrologiciel {st['fw']}, émission réglementaire {'ACTIVE' if st['rf_enabled'] else 'coupée'}. "
                     "Pendant la session de configuration, l'émission est inhibée.")

        @guard
        def connect(self, *_):
            self.attach(BaliseClient(SerialTransport(self.ports.currentData())))

        def show_access(self, st):
            self.admin, self.sealed = bool(st.get("admin")), bool(st.get("sealed"))
            pw = "défini" if st.get("password_set") else "non défini (à définir avant la première utilisation)"
            self.access_label.setText(f"Niveau : {'administrateur' if self.admin else 'utilisateur'}. "
                                      f"Identifiants scellés : {'oui' if self.sealed else 'non'}. Mot de passe : {pw}.")

        @guard
        def beat(self, *_):
            if self.client:
                self.client.heartbeat()
                self.beats += 1
                if self.beats % 3 == 0:                    # la session administrateur expire côté carte
                    self.show_access(self.client.status())

        def cfg_from_form(self):
            out = {}
            for k, w in self.fields.items():
                out[k] = w.currentText() if isinstance(w, QtWidgets.QComboBox) else (w.value() if isinstance(w, QtWidgets.QSpinBox) else w.text().strip().upper())
            return out

        def form_from_cfg(self, cfg):
            for k, w in self.fields.items():
                if k not in cfg:
                    continue
                if isinstance(w, QtWidgets.QComboBox):
                    w.setCurrentText(str(cfg[k]))
                elif isinstance(w, QtWidgets.QSpinBox):
                    w.setValue(int(cfg[k]))
                else:
                    w.setText(str(cfg[k]))

        @guard
        def read(self, *_):
            self.form_from_cfg(self.client.get_config())
            self.say("Configuration lue.")

        @guard
        def write(self, *_):
            refused, done = [], 0
            for k, v in self.cfg_from_form().items():
                try:
                    self.client.set_config(k, v)
                    done += 1
                except BaliseError as e:
                    refused.append(f"{k} ({e})")
            msg = f"{done} paramètre(s) écrit(s)."
            if refused:
                msg += " Refusé(s) : " + " ; ".join(refused) + "."
            else:
                msg += " Vérifiez l'identifiant sur AlphaTango : il doit être identique."
            self.say(msg)

        @guard
        def login(self, *_):
            pw = self.pw.text()
            self.pw.clear()                                # le mot de passe ne reste jamais dans le champ
            self.client.login(pw)
            self.show_access(self.client.status())
            self.say("Connexion administrateur réussie ; la session expire d'elle-même.")

        @guard
        def logout(self, *_):
            self.client.logout()
            self.show_access(self.client.status())
            self.say("Déconnecté du niveau administrateur.")

        @guard
        def set_password(self, *_):
            a, ok = QtWidgets.QInputDialog.getText(self, "Mot de passe", "Nouveau mot de passe (8 caractères au moins) :", QtWidgets.QLineEdit.Password)
            if not ok:
                return
            b, ok = QtWidgets.QInputDialog.getText(self, "Mot de passe", "Confirmer le mot de passe :", QtWidgets.QLineEdit.Password)
            if not ok:
                return
            if a != b:
                self.say("Les deux saisies diffèrent : mot de passe inchangé.")
                return
            self.client.set_password(a)
            self.show_access(self.client.status())
            self.say("Mot de passe défini. Conservez-le : il n'existe aucun moyen de le retrouver, seulement de réinitialiser la carte.")

        @guard
        def seal(self, *_):
            target = not self.sealed
            q = QtWidgets.QMessageBox.question(self, "Identifiants", ("Sceller" if target else "Desceller") + " les identifiants ? "
                                               "Une fois scellés, seul l'administrateur peut les modifier.")
            if q == QtWidgets.QMessageBox.Yes:
                self.client.seal(target)
                self.show_access(self.client.status())
                self.say("Identifiants " + ("scellés." if target else "descellés."))

        @guard
        def show_journal(self, *_):
            QtWidgets.QMessageBox.information(self, "Journal des modifications", format_journal(self.client.journal()))

        @guard
        def factory_reset(self, *_):
            q = QtWidgets.QMessageBox.warning(self, "Réinitialiser la carte",
                                              "Efface le mot de passe, le scellage, le journal et toute la configuration, et coupe l'émission réglementaire. "
                                              "Continuer ?", QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No, QtWidgets.QMessageBox.No)
            if q == QtWidgets.QMessageBox.Yes:
                self.client.factory_reset()
                self.show_access(self.client.status())
                self.say("Carte réinitialisée.")

        @guard
        def save_profile(self, *_):
            name, ok = QtWidgets.QInputDialog.getText(self, "Profil", "Nom du profil :")
            if ok:
                cfg = dict(config_gen.defaults(), **self.cfg_from_form())
                self.say("Profil enregistré : " + profiles.save(name, cfg))

        @guard
        def load_profile(self, *_):
            n = profiles.names()
            if not n:
                self.say("Aucun profil enregistré.")
                return
            name, ok = QtWidgets.QInputDialog.getItem(self, "Profil", "Profil :", n, 0, False)
            if ok:
                self.form_from_cfg(profiles.load(name))

        @guard
        def radio(self, *_):
            r = self.client.radio_test()
            self.say(f"Réseau neutre {r['ssid']} diffusé 30 s au plus (canal 6, sans trame réglementaire).")

        @guard
        def rf(self, *_):
            if not self.admin:
                self.say("L'émission réglementaire demande le niveau administrateur : connectez-vous d'abord.")
                return
            box = QtWidgets.QMessageBox(self)
            box.setWindowTitle("Émission réglementaire")
            box.setText("Activer l'émission réglementaire fait émettre la balise en vol. L'identifiant doit être déclaré sur AlphaTango "
                        "et la balise utilisée conformément à l'arrêté du 27 décembre 2019. Continuer ?")
            box.setStandardButtons(QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
            box.setDefaultButton(QtWidgets.QMessageBox.No)
            if box.exec() == QtWidgets.QMessageBox.Yes:
                r = self.client.enable_rf(True, CONFIRM_RF)
                self.say("Émission réglementaire " + ("ACTIVÉE." if r["rf_enabled"] else "coupée."))

    app = QtWidgets.QApplication(sys.argv)
    w = Win()
    w.resize(640, 760)
    if smoke_png:
        return smoke(app, w, smoke_png, SmokeTransport)
    w.show()
    return app.exec()


def smoke(app, w, png, transport_cls):
    """Test de fumée hors écran : carte simulée, aucun port serie, aucune emission. Enregistre une capture."""
    fails = []

    def check(ok, msg):
        print(("OK     " if ok else "ECHEC  ") + msg)
        if not ok:
            fails.append(msg)

    check(preferred_port(["COM4 - Lien série sur Bluetooth standard (COM4)", "COM9 - Silicon Labs CP210x USB to UART Bridge (COM9)"]) == 1
          and preferred_port(["COM4 - Lien série sur Bluetooth standard (COM4)"]) == 0 and preferred_port([]) == 0,
          "choix du port : pont USB-série préféré au Bluetooth")
    t = transport_cls()
    w.attach(BaliseClient(t))
    check("utilisateur" in w.access_label.text(), "niveau utilisateur affiché à la connexion")
    w.read()
    check(w.fields["wifi_channel"].value() == 6 and w.fields["trigger"].currentText() == "takeoff", "lecture : formulaire rempli avec la configuration")
    w.fields["wifi_channel"].setValue(11)
    w.fields["takeoff_speed_ms"].setValue(4)
    w.write()
    check("wifi_channel" in w.status.text() and "Refusé" in w.status.text() and t.cfg["takeoff_speed_ms"] == 4,
          "écriture niveau utilisateur : paramètre réglementaire refusé, paramètre utilisateur écrit")
    w.rf()
    check("administrateur" in w.status.text() and t.cfg.get("rf_enabled") is False, "émission réglementaire refusée sans administrateur")
    w.pw.setText("incorrect")
    w.login()
    check(w.pw.text() == "" and "Erreur" in w.status.text() and not w.admin, "mauvais mot de passe : refusé, champ vidé")
    w.pw.setText("fictif-12345")
    w.login()
    check(w.pw.text() == "" and w.admin and "administrateur" in w.access_label.text(), "connexion administrateur, champ vidé")
    w.write()
    check("Refusé" not in w.status.text() and t.cfg["wifi_channel"] == 11, "écriture niveau administrateur : tout accepté")
    entries = t.send({"cmd": "journal"})["entries"]
    check(len(entries) >= 3 and all(set(e) == {"key", "admin", "t_ms"} for e in entries) and "wifi_channel" in format_journal(entries),
          "journal : entrées lisibles, uniquement clé, niveau et instant (aucune valeur)")
    w.logout()
    check(not w.admin, "déconnexion administrateur")
    w.show()
    app.processEvents()
    w.grab().save(png)
    check(os.path.getsize(png) > 5000, f"capture enregistrée : {png}")
    print("RESULTAT :", "tout est bon" if not fails else f"{len(fails)} echec(s)")
    return 1 if fails else 0


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        sys.exit(selftest())
    if "--gui-smoke" in sys.argv:
        os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
        if os.path.isdir(r"C:\Windows\Fonts"):
            os.environ.setdefault("QT_QPA_FONTDIR", r"C:\Windows\Fonts")     # le plugin hors ecran ne trouve pas les polices seul
        sys.exit(run_gui(sys.argv[sys.argv.index("--gui-smoke") + 1]))
    sys.exit(run_gui())
