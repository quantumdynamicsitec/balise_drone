"""Encodeur et decodeur de reference du signalement electronique francais.

Reference independante : le firmware C (firmware/src/fr_frame.c) est compare a ce module (test T5).
Valeurs issues du cadrage du projet ; a confirmer contre l'annexe de l'arrete du 27/12/2019
(voir docs/DECISIONS.md, D-02).
"""
import re
import struct

OUI = bytes.fromhex("6A5C35")
VENDOR_TYPE = 0x01
MAX_IE_PAYLOAD = 251

T_VERSION, T_ID, T_LAT, T_LON, T_ALT, T_HEIGHT = 1, 2, 4, 5, 6, 7
T_TO_LAT, T_TO_LON, T_SPEED, T_COURSE = 8, 9, 10, 11

_ID_RE = re.compile(r"^[A-Z0-9]{30}$")


def build_fr_id(manufacturer: str, model: str, serial: str) -> str:
    """Identifiant sur 30 caracteres : trigramme constructeur + trigramme modele + serie (24, zeros a gauche)."""
    manufacturer, model, serial = manufacturer.upper(), model.upper(), serial.upper()
    for name, v, n in (("constructeur", manufacturer, 3), ("modele", model, 3)):
        if not re.fullmatch(r"[A-Z0-9]{%d}" % n, v):
            raise ValueError(f"trigramme {name} invalide")
    if not re.fullmatch(r"[A-Z0-9]{1,24}", serial):
        raise ValueError("numero de serie invalide (1 a 24 caracteres alphanumeriques)")
    return manufacturer + model + serial.rjust(24, "0")


def encode_coord(deg: float, limit: float) -> bytes:
    if not -limit <= deg <= limit:
        raise ValueError(f"coordonnee hors bornes : {deg}")
    return struct.pack(">i", int(round(deg * 1e5)))


def decode_coord(b: bytes) -> float:
    return struct.unpack(">i", b)[0] / 1e5


def _tlv(t: int, v: bytes) -> bytes:
    return bytes([t, len(v)]) + v


def build_tlvs(fr_id, lat, lon, alt_m, height_m, to_lat, to_lon, speed_ms, course_deg) -> bytes:
    if not _ID_RE.fullmatch(fr_id):
        raise ValueError("identifiant FR invalide")
    if not -32768 <= alt_m <= 32767 or not -32768 <= height_m <= 32767:
        raise ValueError("altitude ou hauteur hors bornes")
    if not 0 <= speed_ms <= 255:
        raise ValueError("vitesse hors bornes")
    course = int(round(course_deg)) % 360
    return b"".join([
        _tlv(T_VERSION, b"\x01"),
        _tlv(T_ID, fr_id.encode("ascii")),
        _tlv(T_LAT, encode_coord(lat, 90)),
        _tlv(T_LON, encode_coord(lon, 180)),
        _tlv(T_ALT, struct.pack(">h", int(round(alt_m)))),
        _tlv(T_HEIGHT, struct.pack(">h", int(round(height_m)))),
        _tlv(T_TO_LAT, encode_coord(to_lat, 90)),
        _tlv(T_TO_LON, encode_coord(to_lon, 180)),
        _tlv(T_SPEED, bytes([int(round(speed_ms))])),
        _tlv(T_COURSE, struct.pack(">H", course)),
    ])


def build_beacon(mac: bytes, seq: int, timestamp_us: int, tlvs: bytes, ssid: bytes = b"") -> bytes:
    """Trame de gestion type 0 sous-type 8 (beacon), non chiffree."""
    if len(mac) != 6:
        raise ValueError("adresse MAC de 6 octets attendue")
    if 4 + len(tlvs) > MAX_IE_PAYLOAD:
        raise ValueError("element proprietaire trop long")
    hdr = b"\x80\x00" + b"\x00\x00" + b"\xff" * 6 + mac + mac + struct.pack("<H", (seq & 0xFFF) << 4)
    body = struct.pack("<QHH", timestamp_us, 100, 0x0401)
    body += bytes([0, len(ssid)]) + ssid
    body += bytes([1, 4, 0x82, 0x84, 0x8B, 0x96])
    body += bytes([3, 1, 6])
    ie = OUI + bytes([VENDOR_TYPE]) + tlvs
    body += bytes([0xDD, len(ie)]) + ie
    return hdr + body


def decode_beacon(frame: bytes) -> dict:
    """Decodeur independant : leve ValueError si la trame n'est pas conforme."""
    if len(frame) < 24 + 12 or frame[0] != 0x80:
        raise ValueError("pas un beacon")
    pos = 24 + 12
    found = None
    while pos + 2 <= len(frame):
        eid, ln = frame[pos], frame[pos + 1]
        body = frame[pos + 2:pos + 2 + ln]
        if len(body) != ln:
            raise ValueError("element tronque")
        if eid == 0xDD and body[:3] == OUI and body[3] == VENDOR_TYPE:
            if found is not None:
                raise ValueError("element proprietaire en double")
            found = body[4:]
        pos += 2 + ln
    if found is None:
        raise ValueError("element 6A:5C:35 absent")
    out, p = {}, 0
    while p < len(found):
        t, ln = found[p], found[p + 1]
        v = found[p + 2:p + 2 + ln]
        if len(v) != ln:
            raise ValueError("TLV tronque")
        out[t] = v
        p += 2 + ln
    return {
        "version": out[T_VERSION][0],
        "id": out[T_ID].decode("ascii"),
        "lat": decode_coord(out[T_LAT]), "lon": decode_coord(out[T_LON]),
        "alt": struct.unpack(">h", out[T_ALT])[0], "height": struct.unpack(">h", out[T_HEIGHT])[0],
        "to_lat": decode_coord(out[T_TO_LAT]), "to_lon": decode_coord(out[T_TO_LON]),
        "speed": out[T_SPEED][0], "course": struct.unpack(">H", out[T_COURSE])[0],
        "mac_src": frame[10:16].hex(":"),
    }
