"""Controles electriques du modele (equivalent d'un ERC) : reseaux, niveaux, broches, alimentation."""
from __future__ import annotations
from dataclasses import dataclass
from .model import FC_SERIAL, HYPOTHESE

DERATE = 0.7


@dataclass(frozen=True)
class Finding:
    level: str      # erreur | avertissement | info
    code: str
    msg: str


def _gpio(name):
    return int(name[4:]) if name.startswith("GPIO") and name[4:].isdigit() else None


ESP32_RULES = {
    "esp32": dict(flash=set(range(6, 12)), input_only=set(range(34, 40)), strap={0, 2, 5, 12, 15}, console={1, 3}, absent={20, 24, 28, 29, 30, 31}),
    # Heltec V3 : LoRa 8-14, ecran 17-18-21, Vext 36, LED 35, mesure batterie 1 et 37, USB 19-20
    "esp32s3": dict(flash=set(range(26, 33)), input_only=set(), strap={0, 3, 45, 46}, console={43, 44},
                    board={8, 9, 10, 11, 12, 13, 14, 17, 18, 21, 35, 36, 37, 1}, usb={19, 20}),
}


def _lookup(design, ref, pin):
    part = design.parts.get(ref)
    if part is None:
        return None, f"reference inconnue {ref}"
    try:
        return part.pin(pin), None
    except KeyError:
        return None, f"{ref} n'a pas de broche {pin}"


def check_nets(design):
    out, used = [], {}
    for net in design.nets:
        pins = []
        for ref, pn in net.nodes:
            p, err = _lookup(design, ref, pn)
            if err:
                out.append(Finding("erreur", "reseau", f"{net.name} : {err}."))
                continue
            pins.append((ref, pn, p))
            key = (ref, pn)
            if key in used and used[key] != net.name:
                out.append(Finding("erreur", "broche", f"{ref}.{pn} est reliee aux reseaux {used[key]} et {net.name}."))
            used[key] = net.name
        if net.kind != "signal":
            continue
        outs = [x for x in pins if x[2].direction == "out"]
        ins = [x for x in pins if x[2].direction == "in"]
        ios = [x for x in pins if x[2].direction == "io"]
        if not ios:
            if len(outs) != 1:
                out.append(Finding("erreur", "pilote", f"{net.name} : {len(outs)} sorties sur le reseau (une seule attendue ; TX contre TX ?)."))
            if not ins:
                out.append(Finding("erreur", "pilote", f"{net.name} : aucune entree sur le reseau."))
        for (ra, pa, a) in outs + ios:
            for (rb, pb, b) in ins + ios:
                if (ra, pa) == (rb, pb):
                    continue
                if a.level > b.level + 0.3:
                    out.append(Finding("erreur", "niveau", f"{net.name} : {ra}.{pa} ({a.level} V) attaque {rb}.{pb} ({b.level} V) : surtension."))
                elif a.level < b.level - 0.3:
                    out.append(Finding("avertissement", "niveau", f"{net.name} : {ra}.{pa} ({a.level} V) attaque {rb}.{pb} ({b.level} V) : marge de niveau haut a verifier."))
    return out


def check_esp32(design):
    out = []
    for part in design.parts.values():
        rules = ESP32_RULES.get(part.family)
        if not rules:
            continue
        for p in part.pins:
            n = _gpio(p.name)
            if n is None:
                continue
            w = f"{part.ref}.{p.name}"
            if n in rules.get("absent", set()):
                out.append(Finding("erreur", "gpio", f"{w} : ce GPIO n'existe pas sur la puce."))
            if n in rules["flash"]:
                out.append(Finding("erreur", "gpio", f"{w} : GPIO relie a la memoire flash."))
            if n in rules["input_only"] and p.direction in ("out", "io"):
                out.append(Finding("erreur", "gpio", f"{w} : GPIO en entree seule utilise comme sortie."))
            if n in rules.get("board", set()):
                out.append(Finding("erreur", "gpio", f"{w} : GPIO deja utilise par la carte (radio, ecran, alimentation)."))
            if n in rules.get("usb", set()):
                out.append(Finding("avertissement", "gpio", f"{w} : GPIO du port USB."))
            if n in rules["strap"]:
                out.append(Finding("avertissement" if p.direction != "out" or n != 2 else "info", "gpio",
                                   f"{w} : broche de demarrage ; ne rien lui imposer au demarrage" + (" (voyant : sans effet)." if n == 2 else ".")))
            if n in rules["console"]:
                out.append(Finding("avertissement", "gpio", f"{w} : broche de la console serie."))
    return out


def rails(design):
    rows = []
    for net in design.nets:
        if net.kind != "power":
            continue
        src_ref, src_pin = net.nodes[0]
        src = design.parts[src_ref].pin(src_pin)
        loads = []
        for ref, pn in net.nodes[1:]:
            part = design.parts[ref]
            loads.append((part, part.pin(pn)))
        rows.append((net, src_ref, src, loads))
    return rows


def check_power(design):
    out, powered = [], set()
    for net, src_ref, src, loads in rails(design):
        if src.direction != "pwr_out":
            out.append(Finding("erreur", "alim", f"{net.name} : la source {src_ref} n'est pas une sortie d'alimentation."))
            continue
        typ = sum(p.i_typ_a for p, _ in loads)
        peak = sum(p.i_peak_a for p, _ in loads)
        for part, pin in loads:
            powered.add(part.ref)
            if pin.direction != "pwr_in":
                out.append(Finding("erreur", "alim", f"{net.name} : {part.ref}.{pin.name} n'est pas une entree d'alimentation."))
            elif not (pin.vmin <= src.level <= pin.vmax):
                out.append(Finding("erreur", "alim", f"{net.name} : {part.ref} accepte {pin.vmin}-{pin.vmax} V, le reseau fournit {src.level} V."))
        if net.name == "VBAT":
            # pleine charge 6S : 25,2 V
            for part, pin in loads:
                if pin.vmax < 25.2:
                    out.append(Finding("erreur", "alim", f"VBAT : {part.ref} n'admet que {pin.vmax} V, une batterie 6S chargee atteint 25,2 V."))
        if peak > src.cap_a:
            out.append(Finding("erreur", "alim", f"{net.name} : pointe de {peak:.2f} A pour {src.cap_a:.2f} A disponibles sur {src_ref}."))
        elif typ > DERATE * src.cap_a:
            out.append(Finding("avertissement", "alim", f"{net.name} : courant moyen de {typ:.2f} A au-dessus de {int(DERATE * 100)} % de {src.cap_a:.2f} A."))
        else:
            out.append(Finding("info", "alim", f"{net.name} : {typ:.2f} A moyens, {peak:.2f} A en pointe pour {src.cap_a:.2f} A ({src_ref})."))
        hyp = sorted({p.ref for p, _ in loads if p.status == HYPOTHESE} | ({src_ref} if design.parts[src_ref].status == HYPOTHESE else set()))
        if hyp:
            out.append(Finding("info", "hypothese", f"{net.name} : chiffres de {', '.join(hyp)} a confirmer sur fiche."))
    for part in design.parts.values():
        if part.supply and part.ref not in powered:
            out.append(Finding("erreur", "alim", f"{part.ref} n'est alimente par aucun reseau."))
    return out


def check_serial_roles():
    out = []
    if len(set(FC_SERIAL.values())) != len(FC_SERIAL):
        out.append(Finding("erreur", "serie", "Deux roles partagent le meme SERIALn."))
    out.append(Finding("info", "serie", "Numerotation SERIALn lue sur la page ArduPilot de la carte (hw/model.py, FC_SERIAL) ; a recouper avec le marquage Rn/Tn de la carte reelle."))
    if 2 in FC_SERIAL.values():
        out.append(Finding("info", "serie", "SERIAL2 n'est un UART ordinaire qu'avec BRD_ALT_CONFIG 1 (l'entree SBUS inversee est alors perdue ; la commande passe par SERIAL1, en MAVLink avec l'ELRS)."))
    return out


def run_all(design):
    return check_nets(design) + check_esp32(design) + check_power(design) + check_serial_roles()
