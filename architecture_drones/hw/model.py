"""Description unique de l'electronique des deux drones (source de verite).

Les schemas, la netlist, la nomenclature et le fichier de parametres ArduPilot sont generes a partir d'ici.
Les valeurs marquees « hypothese » sont des ordres de grandeur a confirmer sur la fiche du composant ;
les controles (hw/checks.py) disent lesquels de leurs resultats en dependent.
"""
from __future__ import annotations
from dataclasses import dataclass

FICHE, HYPOTHESE = "fiche", "hypothese"

# Role -> numero SERIALn d'ArduPilot. Source lue le 5 decembre 2026 : https://ardupilot.org/plane/docs/common-speedybeef405wing.html
#   SERIAL1 = USART1 (entree RC serie, ELRS en mode MAVLink 2 : RX1 et TX1 a relier), SERIAL2 = USART2 (utilisable comme UART ordinaire seulement
#   avec BRD_ALT_CONFIG = 1), SERIAL3 = UART3 (GPS), SERIAL4 = UART4 (libre), SERIAL5 = UART5 (libre, connecteur « DJI air unit »),
#   SERIAL6 = UART6 (module sans fil interne de la carte, non disponible).
# Les numeros restent a recouper avec le marquage Rn/Tn de la carte reelle avant de brancher.
FC_SERIAL = {"rc": 1, "balise": 2, "gps": 3, "companion": 4}   # SERIAL5 reste libre : plus de radio SiK (decision A-11)
BRD_ALT_CONFIG_REQUIRED = {"balise"}   # roles portes par SERIAL2 : demandent BRD_ALT_CONFIG 1


@dataclass(frozen=True)
class Pin:
    name: str
    direction: str            # in | out | io | pwr_in | pwr_out
    level: float = 0.0        # niveau logique (V) pour in/out/io ; tension nominale pour pwr_*
    vmin: float = 0.0         # pwr_in : plage de tension admise
    vmax: float = 0.0
    cap_a: float = 0.0        # pwr_out : courant maximal fourni


@dataclass(frozen=True)
class Part:
    ref: str
    label: str
    role: str
    pins: tuple
    i_typ_a: float = 0.0      # courant moyen sur la broche d'alimentation
    i_peak_a: float = 0.0
    supply: str = ""          # nom de la broche d'alimentation
    status: str = HYPOTHESE
    family: str = ""          # esp32 | esp32s3 | autre
    optional: bool = False
    note: str = ""

    def pin(self, name: str) -> Pin:
        for p in self.pins:
            if p.name == name:
                return p
        raise KeyError(f"{self.ref} n'a pas de broche {name}")


@dataclass(frozen=True)
class Net:
    name: str
    nodes: tuple              # ((ref, broche), ...) ; pour un reseau d'alimentation, le premier noeud est la source
    kind: str = "signal"      # signal | power
    proto: str = ""
    optional: bool = False


@dataclass
class Design:
    key: str
    title: str
    parts: dict
    nets: list
    layout: dict              # ref -> (x, y, largeur, hauteur) pour le schema de cablage


def P(name, d, level=0.0, vmin=0.0, vmax=0.0, cap=0.0):
    return Pin(name, d, level, vmin, vmax, cap)


def _uart(prefix, level=3.3):
    return (P(prefix + "_TX", "out", level), P(prefix + "_RX", "in", level))


def _part(ref, label, role, pins, **kw):
    return Part(ref, label, role, tuple(pins), **kw)


def _common_parts(drone: int):
    fc_pins = [P("VBAT", "pwr_in", 22.2, 9.0, 26.0), P("5V_OUT", "pwr_out", 5.0, cap=2.4), P("SRV_PWR", "pwr_in", 5.0, 4.5, 8.4),
               *_uart("UART_GPS"), *_uart("UART_RC"), *_uart("UART_CMP"), *_uart("UART_BAL"),
               P("I2C_SDA", "io", 3.3), P("I2C_SCL", "io", 3.3), P("PWM_MOT", "out", 3.3),
               P("SPI_IMU", "io", 0.0), P("PWM_S1", "out", 3.3), P("PWM_S2", "out", 3.3), P("PWM_S3", "out", 3.3), P("PWM_S4", "out", 3.3), P("PWM_S5", "out", 3.3)]
    parts = [
        _part("BAT", "Batterie LiPo 6S" + (" 5000 mAh" if drone == 1 else " 8000 mAh"), "energie",
              [P("V+", "pwr_out", 22.2, cap=100.0)], status=HYPOTHESE),
        _part("ESC1", "Variateur moteur (ESC) 60 A", "propulsion",
              [P("V_IN", "pwr_in", 22.2, 9.0, 26.0), P("SIG", "in", 3.3), P("PHASES", "io", 0.0)], supply="V_IN", i_typ_a=25.0, i_peak_a=50.0),
        _part("MOT1", "Moteur brushless (helice)", "propulsion", [P("PHASES", "io", 0.0)],
              note="Courant porte par le variateur ; chiffres a confirmer sur la fiche du moteur retenu."),
        _part("IMU1", "IMU ICM-42688P (integree au controleur de vol)", "acceleration et rotation, obligatoire au vol",
              [P("SPI", "io", 0.0)], note="Puce lue sur la page ArduPilot de la SpeedyBee F405 Wing ; liaison SPI interne a la carte."),
        _part("FC1", "SpeedyBee F405 Wing (ArduPilot)", "controleur de vol", fc_pins, supply="VBAT", i_typ_a=0.05, i_peak_a=0.1,
              note="Numerotation SERIALn a confirmer (hw/model.py, FC_SERIAL)."),
        _part("BECS", "BEC servos 5 V", "alimentation servos",
              [P("V_IN", "pwr_in", 22.2, 8.0, 26.0), P("V_OUT", "pwr_out", 5.0, cap=5.0)], supply="V_IN", i_typ_a=0.3, i_peak_a=1.5),
        _part("GPS1", "GPS u-blox M10 + boussole", "positionnement du pilote automatique",
              [P("V", "pwr_in", 5.0, 4.5, 5.5), *_uart("UART"), P("SDA", "io", 3.3), P("SCL", "io", 3.3)], supply="V", i_typ_a=0.06, i_peak_a=0.12),
        _part("RX1", "Recepteur ELRS 2,4 GHz", "commande radio",
              [P("V", "pwr_in", 5.0, 4.5, 5.5), *_uart("UART")], supply="V", i_typ_a=0.1, i_peak_a=0.3),
        _part("PIT1", "Capteur de vitesse air MS4525DO + pitot", "vitesse air",
              [P("V", "pwr_in", 5.0, 3.3, 5.5), P("SDA", "io", 3.3), P("SCL", "io", 3.3)], supply="V", i_typ_a=0.005, i_peak_a=0.01),
        _part("BAL1", "Balise ESP32 (signalement)", "signalement electronique",
              [P("VIN", "pwr_in", 5.0, 4.5, 6.0), P("GPIO25", "in", 3.3), P("GPIO2", "out", 3.3)],
              supply="VIN", i_typ_a=0.08, i_peak_a=0.35, family="esp32", note="GPIO2 : voyant integre. Position : celle du controleur de vol (decision A-08, lot 4), sans GNSS propre."),
        _part("LORA1", "Heltec WiFi LoRa 32 V3 (liaison inter-drones)", "liaison LoRa 869,525 MHz",
              [P("V", "pwr_in", 5.0, 4.5, 5.5), P("GPIO5", "in", 3.3), P("GPIO6", "out", 3.3)], supply="V", i_typ_a=0.12, i_peak_a=0.25,
              family="esp32s3"),
    ]
    for i in range(1, 5):
        parts.append(_part(f"SRV{i}", f"Servo {['aileron gauche', 'aileron droit', 'profondeur', 'direction'][i - 1]}", "gouverne",
                           [P("V", "pwr_in", 5.0, 4.5, 6.0), P("SIG", "in", 3.3)], supply="V", i_typ_a=0.2, i_peak_a=0.9))
    return parts


def _shift(layout, dx):
    return {k: (x + dx, y, w, h) for k, (x, y, w, h) in layout.items()}


def build_d1() -> Design:
    parts = _common_parts(1)
    parts.append(_part("CONV1", "Convertisseur 6S vers 5,1 V 5 A (compagnon)", "alimentation compagnon",
                       [P("V_IN", "pwr_in", 22.2, 8.0, 26.0), P("V_OUT", "pwr_out", 5.1, cap=5.0)], supply="V_IN", i_typ_a=0.45, i_peak_a=1.2))
    parts.append(_part("PI1", "Raspberry Pi 5 (compagnon)", "perception et planification",
                       [P("V", "pwr_in", 5.1, 4.75, 5.25), P("UART0_TX", "out", 3.3), P("UART0_RX", "in", 3.3),
                        P("UART2_TX", "out", 3.3), P("UART2_RX", "in", 3.3), P("CSI", "io", 0.0), P("PCIE", "io", 0.0)],
                       supply="V", i_typ_a=1.6, i_peak_a=4.0, note="Courants du Pi 5 avec le AI HAT+ en charge : hypothese a mesurer."))
    parts.append(_part("CAM1", "Camera MIPI IMX219 (1080p)", "vision pour l'IA", [P("CSI", "io", 0.0)],
                       note="Alimentee par le connecteur CSI du Pi ; hypothese de budget du 25 novembre."))
    parts.append(_part("AIH1", "AI HAT+ (Hailo-8L)", "acceleration de l'IA", [P("PCIE", "io", 0.0)],
                       note="Alimentee par le Pi : son courant est compte dans celui du Pi 5."))
    d = {p.ref: p for p in parts}
    N = Net
    nets = [
        N("VBAT", (("BAT", "V+"), ("ESC1", "V_IN"), ("FC1", "VBAT"), ("BECS", "V_IN"), ("CONV1", "V_IN")), "power"),
        N("5V_AV", (("FC1", "5V_OUT"), ("GPS1", "V"), ("RX1", "V"), ("PIT1", "V"), ("BAL1", "VIN")), "power"),
        N("5V_SRV", (("BECS", "V_OUT"), ("FC1", "SRV_PWR"), ("SRV1", "V"), ("SRV2", "V"), ("SRV3", "V"), ("SRV4", "V")), "power"),
        N("5V_CMP", (("CONV1", "V_OUT"), ("PI1", "V"), ("LORA1", "V")), "power"),
        N("GPS_TX", (("GPS1", "UART_TX"), ("FC1", "UART_GPS_RX")), proto="u-blox UBX"),
        N("GPS_RX", (("FC1", "UART_GPS_TX"), ("GPS1", "UART_RX")), proto="u-blox UBX"),
        N("I2C_SDA", (("FC1", "I2C_SDA"), ("GPS1", "SDA"), ("PIT1", "SDA")), proto="I2C"),
        N("I2C_SCL", (("FC1", "I2C_SCL"), ("GPS1", "SCL"), ("PIT1", "SCL")), proto="I2C"),
        N("RC_TX", (("RX1", "UART_TX"), ("FC1", "UART_RC_RX")), proto="MAVLink 2 (ELRS), 460800"),
        N("RC_RX", (("FC1", "UART_RC_TX"), ("RX1", "UART_RX")), proto="MAVLink 2 (ELRS), 460800"),
        N("CMP_TX", (("PI1", "UART0_TX"), ("FC1", "UART_CMP_RX")), proto="MAVLink 2, 460800"),
        N("CMP_RX", (("FC1", "UART_CMP_TX"), ("PI1", "UART0_RX")), proto="MAVLink 2, 460800"),
        N("LORA_TX", (("LORA1", "GPIO6"), ("PI1", "UART2_RX")), proto="MAVLink 2 TUNNEL, 115200"),
        N("LORA_RX", (("PI1", "UART2_TX"), ("LORA1", "GPIO5")), proto="MAVLink 2 TUNNEL, 115200"),
        N("CAM_CSI", (("PI1", "CSI"), ("CAM1", "CSI")), proto="MIPI CSI-2"),
        N("AIH_PCIE", (("PI1", "PCIE"), ("AIH1", "PCIE")), proto="PCIe 2.0 x1"),
        N("BAL_FC", (("FC1", "UART_BAL_TX"), ("BAL1", "GPIO25")), proto="MAVLink 2, 57600"),
        N("PWM_MOT", (("FC1", "PWM_MOT"), ("ESC1", "SIG")), proto="PWM"),
        N("MOT_PH", (("ESC1", "PHASES"), ("MOT1", "PHASES")), proto="puissance"),
        N("IMU_SPI", (("FC1", "SPI_IMU"), ("IMU1", "SPI")), proto="SPI, interne a la carte"),
        N("PWM_S1", (("FC1", "PWM_S1"), ("SRV1", "SIG")), proto="PWM"),
        N("PWM_S2", (("FC1", "PWM_S2"), ("SRV2", "SIG")), proto="PWM"),
        N("PWM_S3", (("FC1", "PWM_S3"), ("SRV3", "SIG")), proto="PWM"),
        N("PWM_S4", (("FC1", "PWM_S4"), ("SRV4", "SIG")), proto="PWM"),
    ]
    layout = {"BAT": (24, 40, 150, 56), "ESC1": (24, 130, 150, 56), "BECS": (24, 220, 150, 56), "CONV1": (24, 310, 150, 56),
              "FC1": (330, 150, 200, 190), "GPS1": (790, 40, 200, 56), "PIT1": (790, 120, 200, 56), "RX1": (790, 200, 200, 56),
              "BAL1": (790, 380, 200, 56),
              "SRV1": (24, 400, 150, 40), "SRV2": (24, 450, 150, 40), "SRV3": (24, 500, 150, 40), "SRV4": (24, 550, 150, 40),
              "PI1": (330, 440, 200, 56), "LORA1": (330, 540, 200, 56)}
    layout = _shift(layout, 300)
    layout.update({"MOT1": (24, 130, 150, 56), "IMU1": (630, 40, 200, 56), "CAM1": (1090, 540, 200, 56), "AIH1": (1090, 620, 200, 56)})
    return Design("D1", "Drone 1 (reconnaissance, SCOUT)", d, nets, layout)


def build_d2() -> Design:
    parts = _common_parts(2)
    parts.append(_part("SRV5", "Servo de largage", "trappe d'eau",
                       [P("V", "pwr_in", 5.0, 4.5, 6.0), P("SIG", "in", 3.3)], supply="V", i_typ_a=0.2, i_peak_a=0.9))
    # Drone 2 : pas de calculateur compagnon (decisions A-09 et A-12). Il n'a pas d'IA et le Pi 5 ne tient pas au budget ; un Pi Zero 2 W n'a
    # qu'un UART sur son connecteur, donc ne peut pas reprendre le cablage du drone 1. La carte LoRa est la meme que sur le drone 1 (meme module,
    # meme firmware, meme cadrage MAVLink 2) et se branche directement sur le port compagnon du controleur de vol.
    d = {p.ref: p for p in parts}
    N = Net
    nets = [
        N("VBAT", (("BAT", "V+"), ("ESC1", "V_IN"), ("FC1", "VBAT"), ("BECS", "V_IN")), "power"),
        N("5V_AV", (("FC1", "5V_OUT"), ("GPS1", "V"), ("RX1", "V"), ("PIT1", "V"), ("BAL1", "VIN"), ("LORA1", "V")), "power"),
        N("5V_SRV", (("BECS", "V_OUT"), ("FC1", "SRV_PWR"), ("SRV1", "V"), ("SRV2", "V"), ("SRV3", "V"), ("SRV4", "V"), ("SRV5", "V")), "power"),
        N("GPS_TX", (("GPS1", "UART_TX"), ("FC1", "UART_GPS_RX")), proto="u-blox UBX"),
        N("GPS_RX", (("FC1", "UART_GPS_TX"), ("GPS1", "UART_RX")), proto="u-blox UBX"),
        N("I2C_SDA", (("FC1", "I2C_SDA"), ("GPS1", "SDA"), ("PIT1", "SDA")), proto="I2C"),
        N("I2C_SCL", (("FC1", "I2C_SCL"), ("GPS1", "SCL"), ("PIT1", "SCL")), proto="I2C"),
        N("RC_TX", (("RX1", "UART_TX"), ("FC1", "UART_RC_RX")), proto="MAVLink 2 (ELRS), 460800"),
        N("RC_RX", (("FC1", "UART_RC_TX"), ("RX1", "UART_RX")), proto="MAVLink 2 (ELRS), 460800"),
        N("LORA_TX", (("LORA1", "GPIO6"), ("FC1", "UART_CMP_RX")), proto="MAVLink 2, 115200"),
        N("LORA_RX", (("FC1", "UART_CMP_TX"), ("LORA1", "GPIO5")), proto="MAVLink 2, 115200"),
        N("BAL_FC", (("FC1", "UART_BAL_TX"), ("BAL1", "GPIO25")), proto="MAVLink 2, 57600"),
        N("PWM_MOT", (("FC1", "PWM_MOT"), ("ESC1", "SIG")), proto="PWM"),
        N("MOT_PH", (("ESC1", "PHASES"), ("MOT1", "PHASES")), proto="puissance"),
        N("IMU_SPI", (("FC1", "SPI_IMU"), ("IMU1", "SPI")), proto="SPI, interne a la carte"),
        N("PWM_S1", (("FC1", "PWM_S1"), ("SRV1", "SIG")), proto="PWM"),
        N("PWM_S2", (("FC1", "PWM_S2"), ("SRV2", "SIG")), proto="PWM"),
        N("PWM_S3", (("FC1", "PWM_S3"), ("SRV3", "SIG")), proto="PWM"),
        N("PWM_S4", (("FC1", "PWM_S4"), ("SRV4", "SIG")), proto="PWM"),
        N("PWM_S5", (("FC1", "PWM_S5"), ("SRV5", "SIG")), proto="PWM"),
    ]
    layout = {"BAT": (24, 40, 150, 56), "ESC1": (24, 130, 150, 56), "BECS": (24, 220, 150, 56),
              "FC1": (330, 150, 200, 190), "GPS1": (790, 40, 200, 56), "PIT1": (790, 120, 200, 56), "RX1": (790, 200, 200, 56),
              "BAL1": (790, 380, 200, 56),
              "SRV1": (24, 320, 150, 40), "SRV2": (24, 370, 150, 40), "SRV3": (24, 420, 150, 40), "SRV4": (24, 470, 150, 40),
              "SRV5": (24, 520, 150, 40), "LORA1": (330, 440, 200, 56)}
    layout = _shift(layout, 300)
    layout.update({"MOT1": (24, 130, 150, 56), "IMU1": (630, 40, 200, 56)})
    return Design("D2", "Drone 2 (largage, TANKER)", d, nets, layout)


def designs():
    return {"D1": build_d1(), "D2": build_d2()}
