"""Identification directe europeenne (lot 2) : messages Open Drone ID, trame Wi-Fi Beacon, annonce Bluetooth 4.

Formats d'apres la bibliotheque de reference opendroneid-core-c (Apache-2.0, lue via ses fichiers opendroneid.h,
opendroneid.c et wifi.c) ; le code ci-dessous est ecrit ici, rien n'est copie. Les points non verifies dans une
source primaire sont signales par « A CONFIRMER » (voir docs/DECISIONS.md D-21).

Ce module ne transmet rien : il construit des octets. Aucun acces radio, aucun fichier ecrit.
"""
import math
import re
import struct

VERSION = 2                     # ODID_PROTOCOL_VERSION
MSG_SIZE = 25                   # ODID_MESSAGE_SIZE
ID_SIZE = 20                    # ODID_ID_SIZE
STR_SIZE = 23                   # ODID_STR_SIZE
PACK_MAX = 9                    # ODID_PACK_MAX_MESSAGES

T_BASIC, T_LOCATION, T_AUTH, T_SELF, T_SYSTEM, T_OPERATOR, T_PACK = 0, 1, 2, 3, 4, 5, 0xF

ID_SERIAL, ID_CAA = 1, 2        # types d'identifiant du Basic ID
UA_MULTIROTOR = 2
STATUS_UNDECLARED, STATUS_GROUND, STATUS_AIRBORNE = 0, 1, 2
OPLOC_TAKEOFF, OPLOC_DYNAMIC, OPLOC_FIXED = 0, 1, 2
CLASSIF_EU = 1

INV_DIR, INV_SPEED_H, INV_SPEED_V, INV_ALT, INV_TS = 361, 255, 63, -1000, 0xFFFF
MAX_SPEED_H, MAX_ALT = 254.25, 31767.5          # bornes de validation de la bibliotheque
MAX_TIMESTAMP_S = 3600
EPOCH_2019 = 1546300800                          # 2019-01-01T00:00:00Z ; origine de l'horodatage du message System (A CONFIRMER)


class OdidError(ValueError):
    pass


def _round(x):
    """Arrondi a l'entier le plus eloigne de zero en cas d'egalite (comme round() de la bibliotheque C)."""
    return int(math.copysign(math.floor(abs(x) + 0.5), x))


def _clamp(v, lo, hi):
    return max(lo, min(hi, v))


def _header(msg_type):
    return (msg_type << 4) | VERSION             # ProtoVersion dans le quartet bas, MessageType dans le haut


def _nibbles(lo, hi, name):
    for v in (lo, hi):
        if not 0 <= v <= 15:
            raise OdidError(f"{name} hors de 0..15 : {v}")
    return lo | (hi << 4)


def _text(s, size, name):
    try:
        b = s.encode("ascii") if isinstance(s, str) else bytes(s)
    except UnicodeEncodeError:
        raise OdidError(f"{name} : caracteres non ASCII") from None
    if len(b) > size:
        raise OdidError(f"{name} : {len(b)} octets, {size} au plus")
    if any(c < 0x20 or c > 0x7E for c in b):
        raise OdidError(f"{name} : caracteres non imprimables ou non ASCII")
    return b.ljust(size, b"\0")


# ---- champs ----
def enc_direction(deg):
    if not (0 <= deg <= 360 or deg == INV_DIR):
        raise OdidError(f"direction hors de 0..360 (361 = inconnue) : {deg}")
    d = _round(deg)
    if d == 360:
        d = 0
    ew = 1 if d >= 180 else 0
    if ew:
        d -= 180
    return _clamp(d, 0, 255), ew


def enc_speed_h(v):
    if not (0 <= v <= MAX_SPEED_H or v == INV_SPEED_H):
        raise OdidError(f"vitesse horizontale hors de 0..{MAX_SPEED_H} (255 = inconnue) : {v}")
    if v <= 255 * 0.25:
        return _round(v / 0.25), 0
    return _clamp(_round((v - 255 * 0.25) / 0.75), 0, 255), 1


def enc_speed_v(v):
    if not (-62 <= v <= 62 or v == INV_SPEED_V):
        raise OdidError(f"vitesse verticale hors de -62..62 (63 = inconnue) : {v}")
    return _clamp(_round(v / 0.5), -128, 127)


def enc_latlon(deg, limit):
    if not -limit <= deg <= limit:
        raise OdidError(f"coordonnee hors de +-{limit} : {deg}")
    return _clamp(_round(deg * 1e7), -180 * 10**7, 180 * 10**7)


def enc_alt(m):
    if not -1000 <= m <= MAX_ALT:
        raise OdidError(f"altitude hors de -1000..{MAX_ALT} : {m}")
    return _clamp(_round((m + 1000) / 0.5), 0, 65535)


def enc_timestamp(s):
    if s == INV_TS:
        return INV_TS
    if not 0 <= s <= MAX_TIMESTAMP_S:
        raise OdidError(f"horodatage hors de 0..{MAX_TIMESTAMP_S} s : {s}")
    return _clamp(_round(s * 10), 0, MAX_TIMESTAMP_S * 10)


# ---- messages (25 octets chacun) ----
def encode_basic_id(ua_type, id_type, uas_id):
    b = struct.pack("<BB", _header(T_BASIC), _nibbles(ua_type, id_type, "type")) + _text(uas_id, ID_SIZE, "UASID")   # UAType bas, IDType haut
    return b + b"\0\0\0"


def encode_location(status, direction, speed_h, speed_v, lat, lon, alt_baro, alt_geo, height_type, height,
                    h_acc=0, v_acc=0, baro_acc=0, speed_acc=0, timestamp=INV_TS, ts_acc=0):
    if not 0 <= status <= 15 or height_type not in (0, 1):
        raise OdidError("statut ou type de hauteur invalide")
    d, ew = enc_direction(direction)
    sp, mult = enc_speed_h(speed_h)
    b1 = mult | (ew << 1) | (height_type << 2) | (status << 4)
    return struct.pack("<BBBBbiiHHHBBHBB", _header(T_LOCATION), b1, d, sp, enc_speed_v(speed_v),
                       enc_latlon(lat, 90), enc_latlon(lon, 180), enc_alt(alt_baro), enc_alt(alt_geo), enc_alt(height),
                       _nibbles(h_acc, v_acc, "precision"), _nibbles(speed_acc, baro_acc, "precision"),
                       enc_timestamp(timestamp), _nibbles(ts_acc, 0, "precision"), 0)


def encode_system(op_lat, op_lon, op_loc_type=OPLOC_TAKEOFF, classification=CLASSIF_EU, area_count=1, area_radius=0,
                  area_ceiling=INV_ALT, area_floor=INV_ALT, category_eu=0, class_eu=0, op_alt_geo=INV_ALT, timestamp_s=0):
    if not (0 <= op_loc_type <= 3 and 0 <= classification <= 7):
        raise OdidError("type de position ou de classification invalide")
    if not 0 <= area_radius <= 2550 or not 0 <= area_count <= 0xFFFF or not 0 <= timestamp_s <= 0xFFFFFFFF:
        raise OdidError("rayon, nombre ou horodatage de zone hors bornes")
    b1 = op_loc_type | (classification << 2)
    return struct.pack("<BBiiHBHHBHIB", _header(T_SYSTEM), b1, enc_latlon(op_lat, 90), enc_latlon(op_lon, 180), area_count,
                       area_radius // 10, enc_alt(area_ceiling), enc_alt(area_floor), _nibbles(class_eu, category_eu, "categorie"),
                       enc_alt(op_alt_geo), timestamp_s, 0)


def encode_operator_id(operator_id, id_type=0):
    return struct.pack("<BB", _header(T_OPERATOR), id_type) + _text(operator_id, ID_SIZE, "OperatorId") + b"\0\0\0"


def encode_self_id(description, desc_type=0):
    return struct.pack("<BB", _header(T_SELF), desc_type) + _text(description, STR_SIZE, "description")


def encode_pack(messages):
    """Message Pack : en-tete 0xF2, taille d'un message (25), nombre, puis les messages. Au plus un Location,
    un Self-ID, un System et un Operator ID (regle de checkPackContent), jusqu'a 9 messages."""
    if not 1 <= len(messages) <= PACK_MAX:
        raise OdidError(f"un message pack contient 1 a {PACK_MAX} messages")
    kinds = []
    for m in messages:
        if len(m) != MSG_SIZE:
            raise OdidError("message de taille incorrecte")
        kinds.append(m[0] >> 4)
    for t in (T_LOCATION, T_SELF, T_SYSTEM, T_OPERATOR):
        if kinds.count(t) > 1:
            raise OdidError(f"deux messages de type {t} dans un meme pack")
    if T_PACK in kinds:
        raise OdidError("un pack ne peut pas contenir un pack")
    return bytes([_header(T_PACK), MSG_SIZE, len(messages)]) + b"".join(messages)


# ---- decodage (verification de coherence, pas de conformite) ----
def decode_message(m):
    if len(m) != MSG_SIZE or (m[0] & 0xF) != VERSION:
        raise OdidError("message de taille ou de version incorrecte")
    t = m[0] >> 4
    if t == T_BASIC:
        return {"type": t, "ua_type": m[1] & 15, "id_type": m[1] >> 4, "uas_id": m[2:22].rstrip(b"\0").decode("ascii")}
    if t == T_OPERATOR:
        return {"type": t, "id_type": m[1], "operator_id": m[2:22].rstrip(b"\0").decode("ascii")}
    if t == T_SELF:
        return {"type": t, "desc_type": m[1], "description": m[2:25].rstrip(b"\0").decode("ascii")}
    if t == T_LOCATION:
        _, b1, d, sp, svb, lat, lon, ab, ag, h, acc1, acc2, ts, acc3, _r = struct.unpack("<BBBBbiiHHHBBHBB", m)
        return {"type": t, "status": b1 >> 4, "height_type": (b1 >> 2) & 1,
                "direction": d + 180 * ((b1 >> 1) & 1),
                "speed_h": sp * 0.25 if not b1 & 1 else sp * 0.75 + 63.75, "speed_v": svb * 0.5,
                "lat": lat / 1e7, "lon": lon / 1e7, "alt_baro": ab * 0.5 - 1000, "alt_geo": ag * 0.5 - 1000, "height": h * 0.5 - 1000,
                "h_acc": acc1 & 15, "v_acc": acc1 >> 4, "speed_acc": acc2 & 15, "baro_acc": acc2 >> 4,
                "timestamp": None if ts == INV_TS else ts / 10, "ts_acc": acc3 & 15}
    if t == T_SYSTEM:
        _, b1, lat, lon, cnt, rad, ceil, flo, cl, alt, ts, _r = struct.unpack("<BBiiHBHHBHIB", m)
        return {"type": t, "op_loc_type": b1 & 3, "classification": (b1 >> 2) & 7, "op_lat": lat / 1e7, "op_lon": lon / 1e7,
                "area_count": cnt, "area_radius": rad * 10, "area_ceiling": ceil * 0.5 - 1000, "area_floor": flo * 0.5 - 1000,
                "class_eu": cl & 15, "category_eu": cl >> 4, "op_alt_geo": alt * 0.5 - 1000, "timestamp_s": ts}
    raise OdidError(f"type de message non gere : {t}")


def decode_pack(p):
    if len(p) < 3 or p[0] != _header(T_PACK) or p[1] != MSG_SIZE or p[2] < 1 or len(p) != 3 + MSG_SIZE * p[2]:
        raise OdidError("message pack incorrect")
    return [decode_message(p[3 + i * MSG_SIZE: 3 + (i + 1) * MSG_SIZE]) for i in range(p[2])]


# ---- transports ----
ASD_OUI = bytes([0xFA, 0x0B, 0xBC])              # OUI du Wi-Fi Beacon et NAN (wifi.c : asd_stan_oui)
ASD_OUI_TYPE = 0x0D
BT_SERVICE_UUID = 0xFFFA                         # confirme (Bluetooth assigned numbers, bibliotheque Rust remote-id)
BT_APP_CODE = 0x0D                               # confirme (recepteur Android d'Open Drone ID)


def build_wifi_beacon(mac, counter, timestamp_us, pack, ssid=b"RID", interval_tu=100, seq=0):
    """Trame Wi-Fi Beacon portant un message pack (element specifique du fabricant FA:0B:BC, type 0D).
    L'en-tete de service est suppose n'etre que le compteur de message (1 octet) : A CONFIRMER."""
    if len(mac) != 6 or not 1 <= len(ssid) <= 32 or not 0 <= counter <= 255:
        raise OdidError("adresse, SSID (1 a 32 octets) ou compteur invalide")
    ie_body = ASD_OUI + bytes([ASD_OUI_TYPE, counter]) + pack
    if len(ie_body) > 255:
        raise OdidError("element specifique trop long")
    header = struct.pack("<H H 6s 6s 6s H", 0x0080, 0, b"\xff" * 6, mac, mac, (seq & 0xFFF) << 4)
    fixed = struct.pack("<QHH", timestamp_us, interval_tu, 0x0420)      # capacite : slot court (0x0400) + preambule court (0x0020)
    ies = bytes([0x00, len(ssid)]) + ssid + bytes([0x01, 0x01, 0x8C]) + bytes([0xDD, len(ie_body)]) + ie_body
    return header + fixed + ies


def build_bt4_advert(counter, message):
    """Annonce Bluetooth 4 legacy (31 octets) : longueur 0x1E, type 0x16 (Service Data), UUID 0xFFFA en petit-boutiste,
    code d'application 0x0D, compteur, message de 25 octets. Disposition d'apres ma connaissance du format ; A CONFIRMER."""
    if len(message) != MSG_SIZE or not 0 <= counter <= 255:
        raise OdidError("message ou compteur invalide")
    return bytes([0x1E, 0x16, BT_SERVICE_UUID & 0xFF, BT_SERVICE_UUID >> 8, BT_APP_CODE, counter]) + message


# ---- numero d'exploitant : 16 caracteres publics + 3 secrets ----
_PUBLIC = re.compile(r"[A-Z]{3}[a-z0-9]{13}")           # pays (3 majuscules) + 12 caracteres + 1 caractere de controle
_FULL = re.compile(r"([A-Z]{3}[a-z0-9]{13})-[a-z0-9]{3}")      # utilises avec fullmatch : pas de saut de ligne final toleré


def operator_public_valid(public):
    """Verifie le format des 16 caracteres publics. L'algorithme du caractere de controle n'est PAS verifie
    (EN 4709-002 §4.5, non lu) : il est accepte tel quel. A CONFIRMER avant tout usage reel."""
    return bool(_PUBLIC.fullmatch(public))


def operator_public_part(full):
    """Extrait les 16 caracteres publics d'un numero complet « PUBLIC-SSS ». Le secret n'est ni renvoye, ni garde, ni
    journalise ; l'appelant doit l'oublier (ne pas le conserver dans une variable de longue duree)."""
    m = _FULL.fullmatch(full)
    if not m:
        raise OdidError("format attendu : 3 majuscules, 13 caracteres minuscules ou chiffres, tiret, 3 caracteres secrets")
    return m.group(1)


# ---- scene complete : miroir Python de odid_build_all() du firmware (comparaison octet par octet, sur PC et sur carte) ----
SCENE_DEFAULTS = dict(ua_type=2, id_type=1, uas_id="FICTIF0001", operator_id="ZZZfictif0000000", self_text="essai", ssid="RID-TEST",
                      status=2, direction=90, speed_h=10, speed_v=-1, lat=48.15278, lon=-2.5, alt_baro=120, alt_geo=125, height_type=0, height=80,
                      h_acc=10, v_acc=5, baro_acc=4, speed_acc=3, ts=12.3, ts_acc=2, op_lat=48.1, op_lon=-2.4, op_loc_type=0, classification=1,
                      area_count=1, area_radius=0, area_ceiling=-1000, area_floor=-1000, category_eu=0, class_eu=0, op_alt=-1000, sys_ts=0,
                      mac="02a1b2c3d4e5", counter=0, seq=0, ts_us=0)
SCENE_NAMES = ("basic", "location", "self", "system", "operator", "pack", "wifi", "bt4")


def build_scene(overrides=None):
    """Construit les huit sorties (hex) pour une scene ; les champs absents prennent SCENE_DEFAULTS. Leve OdidError si invalide."""
    d = dict(SCENE_DEFAULTS, **(overrides or {}))
    basic = encode_basic_id(d["ua_type"], d["id_type"], d["uas_id"])
    loc = encode_location(status=d["status"], direction=d["direction"], speed_h=d["speed_h"], speed_v=d["speed_v"], lat=d["lat"], lon=d["lon"],
                          alt_baro=d["alt_baro"], alt_geo=d["alt_geo"], height_type=d["height_type"], height=d["height"], h_acc=d["h_acc"],
                          v_acc=d["v_acc"], baro_acc=d["baro_acc"], speed_acc=d["speed_acc"], timestamp=d["ts"], ts_acc=d["ts_acc"])
    selfm = encode_self_id(d["self_text"])
    system = encode_system(d["op_lat"], d["op_lon"], d["op_loc_type"], d["classification"], d["area_count"], d["area_radius"], d["area_ceiling"],
                           d["area_floor"], d["category_eu"], d["class_eu"], d["op_alt"], d["sys_ts"])
    opm = encode_operator_id(d["operator_id"])
    pack = encode_pack([basic, loc, selfm, system, opm])
    beacon = build_wifi_beacon(bytes.fromhex(d["mac"]), d["counter"], d["ts_us"], pack, d["ssid"].encode("latin-1"), 100, d["seq"])
    bt = build_bt4_advert(d["counter"], loc)
    return dict(zip(SCENE_NAMES, (x.hex() for x in (basic, loc, selfm, system, opm, pack, beacon, bt))))
