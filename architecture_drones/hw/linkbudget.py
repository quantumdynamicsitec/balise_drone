"""Bilan de liaison des radios envisagees pour le lien entre les deux drones.

Calcul seul : rien n'emet. Deux modeles de pertes : espace libre, et terrain encombre (exposant 3). Les valeurs marquees « hypothese »
sont a mesurer sur le terrain ; la sensibilite du LoRa est calculee (formule de Semtech), celle du nRF24 et de l'ESP32 vient de leurs fiches.
Exigence de l'equipe : portee de 100 a 300 m, jugee satisfaisante a partir de 150 m.
"""
from __future__ import annotations
import math
from dataclasses import dataclass

from .legal import lora_airtime_ms

MOUNT_LOSS_DB = 6.0        # hypothese : desadaptation de polarisation, ombrage du fuselage et de la batterie
REQUIRED_MARGIN_DB = 20.0  # marge de conception retenue (evanouissements, reflexions au sol)
OBSTRUCTED_EXPONENT = 3.0  # hypothese : herbe haute, fuselage, personnes ; 2,7 a 3,5 est usuel en terrain encombre
DISTANCES_M = (100, 150, 300)
SATISFYING_M = 150         # exigence de l'equipe : satisfaisant a partir de 150 m
FULL_M = 300               # et souhaite jusqu'a 300 m
LORA_NF_DB = 6.0           # hypothese : facteur de bruit du recepteur SX126x
LORA_SNR_LIMIT = {7: -7.5, 8: -10.0, 9: -12.5}   # dB, limite de demodulation par facteur d'etalement (fiche Semtech)


def fspl_db(d_m: float, f_mhz: float) -> float:
    """Affaiblissement en espace libre."""
    return 32.44 + 20 * math.log10(d_m / 1000.0) + 20 * math.log10(f_mhz)


def obstructed_loss_db(d_m: float, f_mhz: float, n: float = OBSTRUCTED_EXPONENT) -> float:
    """Pertes en terrain encombre : espace libre a 1 m, puis 10 n log10(d)."""
    return fspl_db(1.0, f_mhz) + 10 * n * math.log10(d_m)


def lora_sensitivity_dbm(sf: int, bw_khz: float, nf_db: float = LORA_NF_DB) -> float:
    return -174.0 + 10 * math.log10(bw_khz * 1000.0) + nf_db + LORA_SNR_LIMIT[sf]


@dataclass(frozen=True)
class Candidate:
    name: str
    f_mhz: float
    tx_dbm: float
    gain_dbi: float            # gain suppose de chaque antenne
    sens_dbm: float
    payload_max: int           # octets par trame
    note: str


def candidates():
    return [
        Candidate("LoRa SX1262, SF7, 125 kHz (Heltec V3)", 869.525, 14.0, 2.0, lora_sensitivity_dbm(7, 125.0), 255,
                  "bande 869,4-869,65 MHz, a l'ecart du 2,4 GHz ; gain d'antenne et facteur de bruit supposes"),
        Candidate("nRF24L01+ 250 kbit/s (RF-Nano)", 2440.0, 0.0, 0.0, -94.0, 32,
                  "sans amplificateur (0 dBm au plus), antenne imprimee supposee a 0 dBi ; 2,4 GHz comme l'ELRS et la balise"),
        Candidate("ESP-NOW 1 Mbit/s (ESP32 classique, banc d'essai)", 2437.0, 17.0, 2.0, -98.0, 250,
                  "2,4 GHz comme l'ELRS et la balise ; puissance reglable, 17 dBm supposes"),
    ]


def received_dbm(c: Candidate, d_m: float, obstructed: bool = False) -> float:
    loss = obstructed_loss_db(d_m, c.f_mhz) if obstructed else fspl_db(d_m, c.f_mhz)
    return c.tx_dbm + 2 * c.gain_dbi - MOUNT_LOSS_DB - loss


def margin_db(c: Candidate, d_m: float, obstructed: bool = False) -> float:
    return received_dbm(c, d_m, obstructed) - c.sens_dbm


def holds(c: Candidate, d_m: float, obstructed: bool = False) -> bool:
    return margin_db(c, d_m, obstructed) >= REQUIRED_MARGIN_DB


def range_at_required_margin_m(c: Candidate, obstructed: bool = False) -> float:
    """Distance a laquelle la marge tombe a REQUIRED_MARGIN_DB."""
    allowed = c.tx_dbm + 2 * c.gain_dbi - MOUNT_LOSS_DB - c.sens_dbm - REQUIRED_MARGIN_DB
    if obstructed:
        return 10 ** ((allowed - fspl_db(1.0, c.f_mhz)) / (10 * OBSTRUCTED_EXPONENT))
    return 1000.0 * 10 ** ((allowed - 32.44 - 20 * math.log10(c.f_mhz)) / 20.0)


def meets_team_requirement(c: Candidate) -> tuple[bool, bool]:
    """(satisfaisant a 150 m, complet jusqu'a 300 m), dans le modele le plus severe (terrain encombre)."""
    return holds(c, SATISFYING_M, True), holds(c, FULL_M, True)


def _fmt_range(m: float) -> str:
    return "plus de 10 km (theorique)" if m > 10000 else f"environ {m:.0f} m"


FRAMES = (("HEARTBEAT du maillage (12 octets, deduits des 41 ms du protocole)", 12), ("DROP_PLAN (MAVLink 2, TUNNEL)", 124))


def report_md() -> str:
    L = ["# Bilan de liaison du lien entre les deux drones", "",
         "Genere par programme (hw/linkbudget.py). Pertes de montage de " + f"{MOUNT_LOSS_DB:g} dB (hypothese). Une liaison est jugee tenable avec au moins "
         f"{REQUIRED_MARGIN_DB:g} dB de marge. Rien n'est mesure.", "",
         f"Exigence de l'equipe : portee de {DISTANCES_M[0]} a {FULL_M} m, satisfaisante a partir de {SATISFYING_M} m. "
         f"Deux modeles : espace libre, et terrain encombre (exposant {OBSTRUCTED_EXPONENT:g}, hypothese severe : herbe haute, fuselage, personnes).", "",
         "## Marge par distance (dB), espace libre puis terrain encombre", ""]
    for c in candidates():
        free = ", ".join(f"{d} m : {margin_db(c, d):+.1f}" for d in DISTANCES_M)
        obs = ", ".join(f"{d} m : {margin_db(c, d, True):+.1f}" for d in DISTANCES_M)
        sat, full = meets_team_requirement(c)
        verdict = ("satisfaisant a 150 m et complet jusqu'a 300 m" if (sat and full) else
                   "satisfaisant a 150 m mais pas jusqu'a 300 m" if sat else "ne tient pas a 150 m")
        L.append(f"- {c.name}. Espace libre : {free}. Terrain encombre : {obs}. Portee a {REQUIRED_MARGIN_DB:g} dB de marge : "
                 f"{_fmt_range(range_at_required_margin_m(c))} en espace libre, {_fmt_range(range_at_required_margin_m(c, True))} en terrain encombre. "
                 f"Exigence de l'equipe : {verdict}. Sensibilite {c.sens_dbm:.1f} dBm, trame de {c.payload_max} octets au plus. {c.note}.")
    L += ["", "## Duree d'une trame LoRa en l'air (125 kHz, codage 4/5, 8 symboles de preambule)", ""]
    for sf in (7, 8, 9):
        parts = []
        for name, n in FRAMES:
            t = lora_airtime_ms(n, sf=sf)
            parts.append(f"{name} de {n} octets : {t:.0f} ms (espacement d'au moins {t * 10.0 / 1000.0:.2f} s pour 10 % sur une heure)")
        L.append(f"- SF{sf} : " + " ; ".join(parts) + f". Sensibilite {lora_sensitivity_dbm(sf, 125.0):.1f} dBm.")
    L += ["", "Le DROP_PLAN (124 octets) dure plus de 200 ms a SF7 : l'exigence H6 du depot (latence inferieure a 200 ms) ne se verifie donc que sur le delai "
          "applicatif, pas sur la duree d'emission. Passer en SF8 ou SF9 ne se justifie pas : la marge est deja tres large a SF7 et chaque pas double la duree d'emission."]
    return "\n".join(L) + "\n"
