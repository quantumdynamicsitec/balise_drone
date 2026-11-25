"""Profils de configuration (JSON) : aucun secret n'est ecrit. Dossier : %APPDATA%\\BaliseDrone\\profils."""
import json
import os
import re

from . import config_gen

FORBIDDEN = re.compile(r"secret|password|motdepasse|operator_secret|token", re.I)


def default_dir():
    base = os.environ.get("APPDATA") or os.path.join(os.path.expanduser("~"), ".config")
    return os.path.join(base, "BaliseDrone", "profils")


def _safe_name(name):
    if not re.fullmatch(r"[A-Za-z0-9_-]{1,40}", name):
        raise ValueError("nom de profil invalide (lettres, chiffres, tiret, 40 caracteres au plus)")
    return name


def save(name, cfg, directory=None):
    directory = directory or default_dir()
    bad = [k for k in cfg if FORBIDDEN.search(k)]
    if bad:
        raise ValueError(f"champ interdit dans un profil : {bad}")
    errs = config_gen.validate(cfg)
    if errs:
        raise ValueError("; ".join(errs))
    if cfg.get("rf_enabled"):
        cfg = dict(cfg, rf_enabled=False)        # un profil ne porte jamais l'autorisation d'emettre
    os.makedirs(directory, exist_ok=True)
    path = os.path.join(directory, _safe_name(name) + ".json")
    with open(path, "w", encoding="utf-8") as fh:
        json.dump({"schema_version": config_gen.SCHEMA_VERSION, "config": cfg}, fh, ensure_ascii=False, indent=1)
    return path


def load(name, directory=None):
    directory = directory or default_dir()
    with open(os.path.join(directory, _safe_name(name) + ".json"), encoding="utf-8") as fh:
        doc = json.load(fh)
    if doc.get("schema_version") != config_gen.SCHEMA_VERSION:
        raise ValueError("version de schema non prise en charge")
    cfg = doc["config"]
    errs = config_gen.validate(cfg)
    if errs:
        raise ValueError("; ".join(errs))
    return cfg


def names(directory=None):
    directory = directory or default_dir()
    if not os.path.isdir(directory):
        return []
    return sorted(f[:-5] for f in os.listdir(directory) if f.endswith(".json"))
