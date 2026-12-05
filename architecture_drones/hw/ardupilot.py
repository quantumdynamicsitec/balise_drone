"""Fichiers de parametres ArduPilot (ArduPlane), generes depuis le modele.

Aucun de ces fichiers n'a pu etre essaye ici (pas de controleur de vol, pas de simulateur) : la section
« A VALIDER » est commentee a dessein et reste a verifier sur banc, helices demontees.
"""
from __future__ import annotations
from .model import FC_SERIAL

HEADER = """# Parametres ArduPlane, {title}
# Genere par build.py a partir de hw/model.py. Version de reference visee : ArduPlane 4.5.x (les noms peuvent changer en 4.6).
# NON ESSAYE sur controleur de vol. A charger sur banc, helices DEMONTEES, apres avoir confirme la numerotation SERIALn
# de la carte (marquage Rn/Tn ; ports lus sur la page ArduPilot de SpeedyBeeF405WING). Aucun reglage ici n'active d'emission radio reglementaire.
"""

CERTAIN = """
# --- Ports serie (roles de hw/model.py, FC_SERIAL) ---
# Commande ET telemetrie sol sur la meme liaison ELRS en mode MAVLink (decision A-11) : micrologiciel ELRS 3.5.0 au minimum,
# emetteur et recepteur a base d'ESP. Reglages lus sur https://www.expresslrs.org/software/mavlink/ et sur la page ArduPlane
# « Crossfire and ELRS RC Systems » ; la page ne dit rien du comportement a la perte de liaison : a mesurer (epreuve 3).
# Repli, si ce mode ne tient pas les delais : SERIAL{rc}_PROTOCOL 23 (CRSF), sans telemetrie vers le PC.
SERIAL{rc}_PROTOCOL 2         # MAVLink 2 ; la commande est integree au flux (relier RX1 et TX1 du controleur au recepteur)
SERIAL{rc}_BAUD 460           # 460800 bauds
RSSI_TYPE 5
SR{rc}_RAW_SENS 1
SR{rc}_EXT_STAT 1
SR{rc}_RC_CHAN 1
SR{rc}_POSITION 1
SR{rc}_EXTRA1 1
SR{rc}_EXTRA2 1
SR{rc}_EXTRA3 1
SR{rc}_RAW_CTRL 0             # ADSB, PARAMS et RAW_CTRL restent a 0 : sinon la station sol peut ne pas se connecter
SR{rc}_PARAMS 0
SR{rc}_ADSB 0
BRD_ALT_CONFIG 1              # SERIAL2 devient un UART ordinaire (porte la balise) ; l'entree SBUS inversee n'est plus utilisee
SERIAL{gps}_PROTOCOL 5        # GPS
{companion_lines}
{balise_lines}
# --- Vitesse air (capteur MS4525DO sur I2C) ---
ARSPD_TYPE 1
ARSPD_USE 1
# --- Perte de radio : retour au point de depart (exigence du reglement : RTH en cas de perte de signal) ---
THR_FAILSAFE 1
THR_FS_VALUE 950
FS_SHORT_ACTN 0
FS_SHORT_TIMEOUT 1.5
FS_LONG_ACTN 1               # 1 = retour au point de depart
FS_LONG_TIMEOUT 5
"""

TO_VALIDATE = """
# --- A VALIDER sur banc (lignes commentees, non appliquees) ---
# Epreuve 3 du reglement : arret de tous les moteurs en moins d'une seconde quand la radiocommande est eteinte
# (voilure fixe : gouvernes de profondeur a cabrer vers le bas). Le delai FS_SHORT_TIMEOUT ci-dessus (1,5 s) ne suffit PAS a lui seul.
# Piste A, sur demande du jury (delai quasi nul) : un interrupteur de l'emetteur sur la voie 7 ; fonction auxiliaire « arret d'urgence
#   des moteurs » (RCx_OPTION 31, liste « Auxiliary Functions » d'ArduPilot). Arrete le moteur ; ne cabre pas la profondeur.
# RC7_OPTION 31
# Piste B, radio eteinte : l'arret depend alors du delai de detection de perte de signal du recepteur ELRS puis du controleur ;
#   le delai reel n'a pas ete mesure. Le script ardupilot/scripts/arret_urgence.lua (non essaye) coupe le moteur et cabre la profondeur
#   des qu'aucune commande valide n'arrive depuis LOSS_MS ; il suppose que le micrologiciel de la carte contient les scripts Lua
#   (la page ArduPilot de la carte dit que son micrologiciel n'a pas toutes les fonctions) : verifier que SCR_ENABLE existe.
# SCR_ENABLE 1
# Mesurer : emetteur eteint, chronometrer (video image par image ou analyseur logique sur la sortie moteur) ; viser nettement moins d'une seconde.
# Zone de vol du reglement : 50 m x 100 m, 30 m de hauteur au plus. Geofence a regler quand la zone definitive sera connue (le polygone
# se trace dans la station sol) ; FENCE_TYPE 7 = hauteur + cercle + polygone, FENCE_ACTION 1 = retour au point de depart.
# FENCE_ENABLE 1
# FENCE_TYPE 7
# FENCE_ALT_MAX 30
# FENCE_ACTION 1
# RTL_AUTOLAND 1             # atterrissage apres le retour : exige une sequence d'atterrissage dans la mission
# FS_GCS_ENABL 0             # perte de telemetrie sol : sans retour automatique (decision d'equipe)
"""


def param_file(design):
    s = lambda role: FC_SERIAL[role]
    if design.key == "D1":
        comp = (f"# Calculateur compagnon (Raspberry Pi 5) : MAVLink 2\n"
                f"SERIAL{s('companion')}_PROTOCOL 2\nSERIAL{s('companion')}_BAUD 460")
    else:
        comp = (f"# Carte LoRa (Heltec) branchee directement : MAVLink 2, 115200 bauds (le profil du firmware qui traduit le plan recu en mission\n"
                f"# ArduPilot reste a ecrire : decision A-12)\n"
                f"SERIAL{s('companion')}_PROTOCOL 2\nSERIAL{s('companion')}_BAUD 115")
    bal = (f"# Lots 3 et 4 : la balise n'a pas de GNSS propre (decision A-08) ; elle ecoute le controleur de vol (reception seule cote balise) :\n"
           f"# HEARTBEAT, et la position (GLOBAL_POSITION_INT, GPS_RAW_INT). Ce port est donc obligatoire. Debit des flux : 2 Hz.\n"
           f"SERIAL{s('balise')}_PROTOCOL 2\nSERIAL{s('balise')}_BAUD 57\n"
           f"SR{s('balise')}_POSITION 2\nSR{s('balise')}_EXT_STAT 2")
    return (HEADER.format(title=design.title) + CERTAIN.format(rc=s("rc"), gps=s("gps"), companion_lines=comp, balise_lines=bal) + TO_VALIDATE)

