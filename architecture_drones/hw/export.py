"""Exports : netlist (JSON, CSV), nomenclature, rapport de controles."""
from __future__ import annotations
import csv
import io
import json
from . import checks, legal


def netlist_json(design):
    return json.dumps({
        "drone": design.key, "titre": design.title,
        "pieces": {r: {"designation": p.label, "role": p.role, "optionnelle": p.optional, "statut_valeurs": p.status, "note": p.note}
                   for r, p in design.parts.items()},
        "reseaux": [{"nom": n.name, "type": n.kind, "protocole": n.proto, "optionnel": n.optional, "noeuds": [list(x) for x in n.nodes]} for n in design.nets],
    }, ensure_ascii=False, indent=2) + "\n"


def netlist_csv(design):
    b = io.StringIO()
    w = csv.writer(b, lineterminator="\n")
    w.writerow(["reseau", "type", "protocole", "optionnel", "piece", "broche", "sens", "niveau_V"])
    for n in design.nets:
        for ref, pn in n.nodes:
            p = design.parts[ref].pin(pn)
            w.writerow([n.name, n.kind, n.proto, int(n.optional), ref, pn, p.direction, p.level])
    return b.getvalue()


def bom_csv(designs):
    b = io.StringIO()
    w = csv.writer(b, lineterminator="\n")
    w.writerow(["drone", "ref", "designation", "role", "optionnelle", "statut_des_valeurs", "note"])
    for d in designs.values():
        for r, p in d.parts.items():
            w.writerow([d.key, r, p.label, p.role, int(p.optional), p.status, p.note])
    return b.getvalue()


def report_md(designs):
    L = ["# Controles de l'electronique et des liaisons radio", "",
         "Genere par `build.py` ; ne pas modifier a la main. Niveaux : erreur (a corriger), avertissement (a verifier), info.", ""]
    for k, d in designs.items():
        L += [f"## {d.title}", ""]
        for f in checks.run_all(d):
            L.append(f"- {f.level} ({f.code}) : {f.msg}")
        L.append("")
    L += ["## Liaisons radio et reglementation", ""]
    for lv, code, msg in legal.check_links():
        L.append(f"- {lv} : {msg}")
    L += ["", "Sources des limites : voir docs/CONFORMITE_RADIO.md.", ""]
    return "\n".join(L)
