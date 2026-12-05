"""Fichier genere par tools/gen_config.py : ne pas modifier."""
import json
import re

SCHEMA_VERSION = 1
FIELDS = json.loads('{"rf_enabled": {"type": "bool", "default": false, "doc": "Autorise l\'emission reglementaire. Faux par defaut ; ne jamais l\'activer pendant le developpement."}, "fr_manufacturer": {"type": "string", "default": "000", "pattern": "^[A-Z0-9]{3}$", "doc": "Trigramme constructeur (000 = balise assemblee a titre prive, note DSAC 21-001)."}, "fr_model": {"type": "string", "default": "BAL", "pattern": "^[A-Z0-9]{3}$", "doc": "Trigramme modele choisi par l\'utilisateur."}, "fr_serial": {"type": "string", "default": "1", "pattern": "^[A-Z0-9]{1,24}$", "doc": "Numero de serie, complete a gauche par des zeros jusqu\'a 24 caracteres."}, "wifi_channel": {"type": "int", "default": 6, "min": 1, "max": 13, "doc": "Canal Wi-Fi 2,4 GHz ; 6 par defaut (arrete du 27/12/2019)."}, "tx_power_dbm": {"type": "int", "default": 17, "min": 2, "max": 17, "doc": "Puissance conduite en dBm. Plafond 17 dBm : avec une antenne de 3 dBi au plus, la PIRE reste sous 20 dBm (100 mW, bande 2400-2483,5 MHz, ANFR annexe 7 du TNRBF, edition AFP 2023). Plafond de 20 dBm de PIRE de l\'arrete a confirmer."}, "trigger": {"type": "enum", "default": "takeoff", "values": ["takeoff", "fix"], "doc": "Declencheur de l\'emission."}, "period_ms": {"type": "int", "default": 3000, "min": 500, "max": 3000, "doc": "Periode maximale entre deux trames (3 s imposees)."}, "distance_m": {"type": "int", "default": 30, "min": 5, "max": 30, "doc": "Distance maximale entre deux trames (30 m imposes)."}, "takeoff_speed_ms": {"type": "int", "default": 3, "min": 1, "max": 20, "doc": "Vitesse sol de detection du decollage (m/s), tenue 1 s."}, "takeoff_height_m": {"type": "int", "default": 5, "min": 1, "max": 100, "doc": "Hauteur de detection du decollage (m)."}, "landing_hold_s": {"type": "int", "default": 30, "min": 5, "max": 300, "doc": "Duree de maintien (vitesse < 1 m/s, hauteur < 3 m) avant atterrissage."}}')

def defaults():
    return {k: f['default'] for k, f in FIELDS.items()}

def validate(cfg):
    """Retourne la liste des erreurs (vide si valide)."""
    errs = []
    for k in cfg:
        if k not in FIELDS:
            errs.append(f'champ inconnu : {k}')
    for k, f in FIELDS.items():
        if k not in cfg:
            errs.append(f'champ manquant : {k}'); continue
        v = cfg[k]; t = f['type']
        if t == 'bool' and not isinstance(v, bool): errs.append(f'{k} : booleen attendu')
        elif t == 'int':
            if isinstance(v, bool) or not isinstance(v, int): errs.append(f'{k} : entier attendu')
            elif not f['min'] <= v <= f['max']: errs.append(f"{k} : hors bornes [{f['min']}, {f['max']}]")
        elif t == 'string':
            if not isinstance(v, str) or not re.fullmatch(f['pattern'], v): errs.append(f"{k} : format invalide ({f['pattern']})")
        elif t == 'enum' and v not in f['values']: errs.append(f"{k} : valeur hors {f['values']}")
    return errs
