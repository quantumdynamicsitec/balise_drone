"""Analyseurs NMEA (GGA, RMC, VTG, GSA) et UBX-NAV-PVT."""
import struct

KNOT = 0.514444


def nmea_checksum_ok(line: str) -> bool:
    line = line.strip()
    if not line.startswith("$") or "*" not in line:
        return False
    body, cs = line[1:].rsplit("*", 1)
    x = 0
    for ch in body:
        x ^= ord(ch)
    try:
        return x == int(cs[:2], 16)
    except ValueError:
        return False


def _deg(v, hemi):
    if not v:
        return None
    dot = v.index(".")
    d = float(v[:dot - 2]) + float(v[dot - 2:]) / 60.0
    return -d if hemi in ("S", "W") else d


def parse_nmea(line: str):
    """Retourne un dict (cle 'type') ou None si la phrase est invalide ou non geree."""
    if not nmea_checksum_ok(line):
        return None
    f = line.strip()[1:].split("*")[0].split(",")
    kind = f[0][-3:]
    try:
        if kind == "GGA":
            return {"type": "GGA", "quality": int(f[6] or 0), "lat": _deg(f[2], f[3]), "lon": _deg(f[4], f[5]),
                    "sats": int(f[7] or 0), "hdop": float(f[8]) if f[8] else None,
                    "alt_msl": float(f[9]) if f[9] else None, "geoid": float(f[11]) if f[11] else None}
        if kind == "RMC":
            return {"type": "RMC", "valid": f[2] == "A", "lat": _deg(f[3], f[4]), "lon": _deg(f[5], f[6]),
                    "speed_ms": float(f[7]) * KNOT if f[7] else None,
                    "course": float(f[8]) if f[8] else None, "time": f[1], "date": f[9]}
        if kind == "VTG":
            return {"type": "VTG", "course": float(f[1]) if f[1] else None,
                    "speed_ms": float(f[7]) / 3.6 if f[7] else None}
        if kind == "GSA":
            return {"type": "GSA", "fix": int(f[2] or 1), "pdop": float(f[15]) if f[15] else None,
                    "hdop": float(f[16]) if f[16] else None}
    except (ValueError, IndexError):
        return None
    return None


def ubx_frame(cls: int, mid: int, payload: bytes) -> bytes:
    msg = bytes([cls, mid]) + struct.pack("<H", len(payload)) + payload
    a = b = 0
    for c in msg:
        a = (a + c) & 0xFF
        b = (b + a) & 0xFF
    return b"\xb5\x62" + msg + bytes([a, b])


def parse_ubx_pvt(frame: bytes):
    """Decode un message UBX-NAV-PVT complet (92 octets de charge utile) ; None si invalide."""
    if len(frame) != 100 or frame[:2] != b"\xb5\x62" or frame[2:4] != b"\x01\x07":
        return None
    if struct.unpack("<H", frame[4:6])[0] != 92:
        return None
    a = b = 0
    for c in frame[2:-2]:
        a = (a + c) & 0xFF
        b = (b + a) & 0xFF
    if (a, b) != (frame[-2], frame[-1]):
        return None
    p = frame[6:-2]
    (itow,) = struct.unpack_from("<I", p, 0)
    fix, flags, nsv = p[20], p[21], p[23]
    lon, lat, h_ell, h_msl = struct.unpack_from("<iiii", p, 24)
    vn, ve, vd, gspeed, head = struct.unpack_from("<iiiii", p, 48)
    return {"itow_ms": itow, "fix": fix, "valid": fix >= 3 and bool(flags & 1), "sats": nsv,
            "lat": lat * 1e-7, "lon": lon * 1e-7, "alt_ellipsoid_m": h_ell / 1000.0, "alt_msl_m": h_msl / 1000.0,
            "speed_ms": gspeed / 1000.0, "vz_ms": -vd / 1000.0, "course": head * 1e-5 % 360}
