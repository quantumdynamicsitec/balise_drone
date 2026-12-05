"""Controle reglementaire des liaisons radio (bandes, puissance, temps d'emission).

Rien ici n'emet : ce sont des calculs sur des reglages. Chaque limite porte sa source et l'etat de lecture
(« lu » = relevee dans le document cite ; « non lu » = connue d'une synthese, a verifier avant le vol).
"""
from __future__ import annotations
import json
import os
from dataclasses import dataclass


ANFR = "https://www.anfr.fr/fileadmin/mediatheque/documents/PMR/Table-SRD_FR.pdf"
ERC = "https://efis.cept.org/adhoc_grabber.jsp?annex=4 (ERC/REC 70-03, annexe 1, lu le 5 decembre 2026)"


@dataclass(frozen=True)
class Band:
    key: str
    f_lo: float               # MHz
    f_hi: float
    limit_dbm: float
    metric: str               # ERP | EIRP
    duty_pct: float | None    # None : pas de limite relevee
    power_src: str
    duty_src: str
    duty_read: bool


BANDS = {
    "2400": Band("2400-2483,5 MHz", 2400.0, 2483.5, 20.0, "EIRP", None, ANFR + " (100 mW p.i.r.e., transmission de donnees large bande)", "", True),
    "433": Band("433,05-434,79 MHz", 433.05, 434.79, 10.0, "ERP", 10.0, ANFR + " (10 mW p.a.r.) ; " + ERC + " ligne g1 : 10 mW, 10 % de temps d'emission", ERC, True),
    "868": Band("868,0-868,6 MHz", 868.0, 868.6, 14.0, "ERP", 1.0, ANFR + " (25 mW p.a.r.) ; " + ERC + " ligne h1.5 : 1 % ou LBT+AFA", ERC, True),
    "869": Band("869,4-869,65 MHz", 869.4, 869.65, 27.0, "ERP", 10.0, ANFR + " (500 mW p.a.r.) ; " + ERC + " ligne h1.7 : 10 % ou LBT+AFA", ERC, True),
}

DIPOLE_DB = 2.15          # p.i.r.e. = p.a.r. + 2,15 dB


@dataclass(frozen=True)
class RadioLink:
    name: str
    band: str
    f_lo: float               # plage occupee, MHz
    f_hi: float
    tx_dbm: float             # puissance conduite reglee
    gain_dbi: float           # gain d'antenne suppose
    duty_pct: float | None    # part de temps d'emission prevue ; None si non demontree
    note: str = ""


def _balise_tx_from_schema():
    here = os.path.dirname(__file__)
    # le schema de la balise est a la racine du depot (architecture_drones est un sous-dossier) ; l'ancien emplacement voisin reste accepte
    cands = [os.path.join(here, "..", "..", "config_schema.json"), os.path.join(here, "..", "..", "balise_drone", "config_schema.json")]
    p = next((c for c in cands if os.path.exists(c)), cands[0])
    try:
        with open(p, encoding="utf-8") as f:
            s = json.load(f)["fields"]["tx_power_dbm"]
        return float(s["max"]), float(s["default"])
    except (OSError, KeyError, ValueError):
        return None


def links():
    out = [
        RadioLink("Commande et telemetrie ELRS 2,4 GHz (emetteur de la radiocommande)", "2400", 2400.4, 2479.0, 17.0, 2.0, None,
                  "Regler 50 mW : 100 mW conduits avec une antenne de 2 dBi donneraient 22 dBm p.i.r.e."),
        RadioLink("Telemetrie ELRS du recepteur (reglage de puissance du recepteur)", "2400", 2400.4, 2479.0, 17.0, 2.0, None,
                  "Le mode MAVLink fait emettre le recepteur en continu : a regler a 50 mW au plus (certains recepteurs a amplificateur sortent 100 mW)."),
        RadioLink("Liaison LoRa inter-drones", "869", 869.4625, 869.5875, 14.0, 2.0, 10.0,
                  "Limiteur de 10 % dans le firmware (duty_cycle.h)."),
    ]
    sch = _balise_tx_from_schema()
    if sch:
        out.append(RadioLink("Balise Wi-Fi (maximum permis par config_schema.json)", "2400", 2427.0, 2447.0, sch[0], 2.0, None,
                             "Canal 6, 20 MHz ; gain de 2 dBi suppose pour l'antenne imprimee de la carte."))
    return out


def evaluate(link: RadioLink):
    """Retourne une liste de (niveau, message)."""
    b = BANDS[link.band]
    res = []
    if link.f_lo < b.f_lo or link.f_hi > b.f_hi:
        res.append(("erreur", f"{link.name} : plage {link.f_lo}-{link.f_hi} MHz hors de la bande {b.key}."))
    level = link.tx_dbm + link.gain_dbi - (DIPOLE_DB if b.metric == "ERP" else 0.0)
    margin = b.limit_dbm - level
    txt = f"{link.name} : {level:.1f} dBm {b.metric} pour une limite de {b.limit_dbm:.1f} dBm (marge {margin:+.1f} dB)."
    res.append(("erreur" if margin < 0 else "info", txt))
    if b.duty_pct is not None:
        if link.duty_pct is None:
            res.append(("avertissement", f"{link.name} : limite de temps d'emission de {b.duty_pct:g} %, part reelle non demontree (a mesurer)."))
        elif link.duty_pct > b.duty_pct:
            res.append(("erreur", f"{link.name} : {link.duty_pct:g} % de temps d'emission pour {b.duty_pct:g} % permis."))
        if not b.duty_read:
            res.append(("avertissement", f"{link.name} : la limite de {b.duty_pct:g} % vient de {b.duty_src} ; a verifier dans le texte."))
    return res


def lora_airtime_ms(n_bytes, sf=7, bw_khz=125.0, cr=1, preamble=8, crc=True, explicit_header=True):
    """Duree d'une trame LoRa en l'air (formule de la fiche Semtech SX127x/SX126x)."""
    import math
    t_sym = (2 ** sf) / (bw_khz * 1000.0) * 1000.0
    de = 1 if (sf >= 11 and bw_khz <= 125.0) else 0
    h = 0 if explicit_header else 1
    num = 8 * n_bytes - 4 * sf + 28 + (16 if crc else 0) - 20 * h
    n_pay = 8 + max(math.ceil(num / (4.0 * (sf - 2 * de))) * (cr + 4), 0)
    return (preamble + 4.25) * t_sym + n_pay * t_sym


def lora_demand_check(period_s=2.0, n_bytes=124, limit_pct=10.0):
    """Part de temps d'emission demandee par la reemission d'un DROP_PLAN, face a la limite de la bande."""
    pct = lora_airtime_ms(n_bytes) / (period_s * 1000.0) * 100.0
    if pct > limit_pct:
        return ("avertissement", f"LoRa : un DROP_PLAN de {n_bytes} octets reemis toutes les {period_s:g} s demande {pct:.1f} % de temps d'emission pour {limit_pct:g} % permis ; "
                                 f"le limiteur du firmware (fenetre glissante d'une heure) refusera des emissions si cela dure. Espacer les reemissions d'au moins {lora_airtime_ms(n_bytes) / 1000.0 / (limit_pct / 100.0):.1f} s, et davantage pour laisser place aux autres trames.")
    return ("info", f"LoRa : reemission de DROP_PLAN toutes les {period_s:g} s : {pct:.1f} % de temps d'emission pour {limit_pct:g} % permis.")


HEARTBEAT_AIRTIME_MS = 41.0        # heartbeat du maillage, SF7 / 125 kHz, une trame par seconde (protocole_lora/PROTOCOLE.md, calcul)
PLAN_REPORT_AIRTIME_MS = 113.0     # PLAN_REPORT, meme source
DROP_PLAN_AIRTIME_MS = 205.0       # DROP_PLAN de 124 octets, meme source et hw/legal.lora_airtime_ms


def lora_hour_scenario(burst_s=60.0, burst_period_s=2.0, recall_period_s=10.0, report_period_s=10.0):
    """Part de temps d'emission de chaque noeud sur une heure glissante (le limiteur du firmware compte ainsi).

    Scenario prudent : le drone 1 reemet le DROP_PLAN toutes les 2 s pendant 60 s puis le rappelle toutes les 10 s jusqu'a la fin de l'heure ;
    le drone 2 renvoie un PLAN_REPORT toutes les 10 s ; la station sol relaie une fois chaque trame des drones. Tous envoient un heartbeat par seconde.
    """
    hb_s = 3600.0 * HEARTBEAT_AIRTIME_MS / 1000.0
    n_plan = burst_s / burst_period_s + (3600.0 - burst_s) / recall_period_s
    plan_s = n_plan * DROP_PLAN_AIRTIME_MS / 1000.0
    rep_s = (3600.0 / report_period_s) * PLAN_REPORT_AIRTIME_MS / 1000.0
    pct = lambda s: 100.0 * s / 3600.0
    return {"drone 1": pct(hb_s + plan_s), "drone 2": pct(hb_s + rep_s), "station sol (relais)": pct(hb_s + plan_s + rep_s)}


def lora_scenario_check(limit_pct=10.0):
    out = []
    for node, p in lora_hour_scenario().items():
        if p > limit_pct:
            out.append(("erreur", f"LoRa, {node} : {p:.1f} % de temps d'emission sur une heure dans le scenario prudent, pour {limit_pct:g} % permis."))
        else:
            out.append(("info", f"LoRa, {node} : {p:.1f} % de temps d'emission sur une heure dans le scenario prudent (heartbeats compris), pour {limit_pct:g} % permis."))
    return out


def check_links():
    out = []
    for l in links():
        out.extend((lv, "radio", msg) for lv, msg in evaluate(l))
    lv, msg = lora_demand_check()
    out.append((lv, "radio", msg))
    out.extend((lv, "radio", msg) for lv, msg in lora_scenario_check())
    return out
