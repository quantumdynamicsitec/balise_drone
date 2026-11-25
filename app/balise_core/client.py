"""Client du protocole serie JSON-lignes de la balise. Le transport est injectable (tests sans carte)."""
import json
import time

from . import config_gen


class BaliseError(Exception):
    pass


class SerialTransport:
    def __init__(self, port, baud=115200, timeout=2.0):
        import serial  # pyserial
        self._s = serial.Serial(port, baud, timeout=timeout)
        self._s.setDTR(False)
        self._s.setRTS(False)
        time.sleep(2.5)                      # l'ouverture du port peut redemarrer la carte : attendre la fin du boot
        self._s.reset_input_buffer()

    def send(self, obj, wait=3.0):
        self._s.reset_input_buffer()
        self._s.write((json.dumps(obj) + "\n").encode())
        end = time.time() + wait
        while time.time() < end:
            line = self._s.readline().decode(errors="replace").strip()
            if line.startswith("{") and '"event"' not in line:
                return json.loads(line)
        raise BaliseError(f"pas de reponse a {obj.get('cmd')}")

    def close(self):
        self._s.close()


def list_ports():
    from serial.tools import list_ports as lp
    return [(p.device, p.description) for p in lp.comports()]


class BaliseClient:
    def __init__(self, transport):
        self.t = transport

    def _ok(self, obj, wait=None):
        r = self.t.send(obj) if wait is None else self.t.send(obj, wait=wait)
        if not r.get("ok"):
            raise BaliseError(r.get("err", "erreur"))
        return r

    def status(self):
        return self._ok({"cmd": "status"})

    def heartbeat(self):
        return self._ok({"cmd": "heartbeat"})

    def get_config(self):
        r = self._ok({"cmd": "get_config"})
        return {k: v for k, v in r.items() if k in config_gen.FIELDS}

    def set_config(self, key, value):
        """Valide localement avec le meme schema que le micrologiciel, puis envoie."""
        if key == "rf_enabled":
            raise BaliseError("rf_enabled ne se change pas ici : utiliser enable_rf avec confirmation")
        if key not in config_gen.FIELDS:
            raise BaliseError(f"champ inconnu : {key}")
        probe = dict(config_gen.defaults(), **{key: value})
        errs = [e for e in config_gen.validate(probe) if e.startswith(key)]
        if errs:
            raise BaliseError(errs[0])
        return self._ok({"cmd": "set_config", "key": key, "value": value})

    def enable_rf(self, state, confirm):
        return self._ok({"cmd": "enable_rf", "state": "on" if state else "off", "confirm": confirm})

    def sim(self, lat, lon, speed, height):
        return self._ok({"cmd": "sim", "lat": lat, "lon": lon, "speed": speed, "height": height})

    def sim_stop(self):
        return self._ok({"cmd": "sim_stop"})

    def radio_test(self):
        return self._ok({"cmd": "radio_test"})

    def radio_test_stop(self):
        return self._ok({"cmd": "radio_test_stop"})

    # ---- acces administrateur ----
    def set_password(self, password):
        return self._ok({"cmd": "set_password", "password": password}, wait=6.0)

    def login(self, password):
        return self._ok({"cmd": "login", "password": password}, wait=6.0)

    def logout(self):
        return self._ok({"cmd": "logout"})

    def seal(self, state=True):
        return self._ok({"cmd": "seal", "state": "on" if state else "off"})

    def journal(self):
        return self._ok({"cmd": "journal"})["entries"]

    def factory_reset(self):
        return self._ok({"cmd": "factory_reset", "confirm": "REINITIALISATION"})
