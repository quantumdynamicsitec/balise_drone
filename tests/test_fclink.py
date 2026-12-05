"""Lot 3 : decodeur HEARTBEAT MAVLink en C, compare a pymavlink (reference independante du code teste)."""
import os
import pathlib
import random
import shutil
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
SRC = [ROOT / "tests" / "c_fclink.c", ROOT / "firmware" / "src" / "fc_link.c"]

try:
    from pymavlink import mavutil
    from pymavlink.dialects.v20 import common as m2
    from pymavlink.dialects.v10 import common as m1
except Exception:  # pragma: no cover
    mavutil = None


def build():
    d = tempfile.mkdtemp(prefix="fclink_")
    exe = os.path.join(d, "c_fclink")
    subprocess.run(["gcc", "-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-o", exe, *map(str, SRC), "-lm"], check=True)
    return d, exe


def run(exe, lines):
    p = subprocess.run([exe], input="\n".join(lines) + "\n", capture_output=True, text=True, check=True)
    return p.stdout.strip().splitlines()


def x25(data, extra=None):
    crc = 0xFFFF
    for b in list(data) + ([extra] if extra is not None else []):
        t = (b ^ (crc & 0xFF)) & 0xFF
        t = (t ^ (t << 4)) & 0xFF
        crc = ((crc >> 8) ^ (t << 8) ^ (t << 3) ^ (t >> 4)) & 0xFFFF
    return crc


def v2_heartbeat(sysid, compid, typ, ap, base, status, custom, seq=0, trim=False):
    pl = custom.to_bytes(4, "little") + bytes([typ, ap, base, status, 3])
    if trim:
        pl = pl.rstrip(b"\x00")
    hdr = bytes([len(pl), 0, 0, seq, sysid, compid, 0, 0, 0])
    crc = x25(hdr + pl, 50)
    return bytes([0xFD]) + hdr + pl + crc.to_bytes(2, "little")


@unittest.skipUnless(shutil.which("gcc"), "gcc absent")
class FcLinkC(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.dir, cls.exe = build()

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir, ignore_errors=True)

    def one(self, frame, sys_exp=0):
        return run(self.exe, [f"S {sys_exp}", "F " + frame.hex()])[0]

    # --- vecteurs fixes, independants de pymavlink ---
    def test_hand_built_armed_and_disarmed(self):
        out = self.one(v2_heartbeat(1, 1, 1, 3, 0x80 | 0x01, 4, 0x01020304))
        self.assertEqual("ok n=1 sys=1 comp=1 type=1 ap=3 base=129 status=4 custom=16909060 armed=1", out)
        self.assertTrue(self.one(v2_heartbeat(1, 1, 1, 3, 0x01, 3, 0)).endswith("armed=0"))

    def test_truncated_payload_is_zero_extended(self):
        self.assertIn("armed=1", self.one(v2_heartbeat(1, 1, 1, 3, 0x80, 0, 0)))
        # charge reduite a 7 octets (custom, type, autopilot, base_mode) : CRC recalcule sur la charge reduite
        pl = (7).to_bytes(4, "little") + bytes([1, 3, 0x80])
        hdr = bytes([len(pl), 0, 0, 0, 1, 1, 0, 0, 0])
        frame = bytes([0xFD]) + hdr + pl + x25(hdr + pl, 50).to_bytes(2, "little")
        r = self.one(frame)
        self.assertIn("base=128 status=0 custom=7 armed=1", r)

    def test_crc_error_is_ignored(self):
        f = bytearray(v2_heartbeat(1, 1, 1, 3, 0x80, 4, 0))
        f[12] ^= 0x01
        self.assertTrue(self.one(bytes(f)).startswith("none crc=1"))

    def test_every_single_bit_flip_is_detected_or_changes_nothing_dangerous(self):
        f = v2_heartbeat(1, 1, 1, 3, 0x00, 4, 0)
        for i in range(1, len(f)):
            for bit in range(8):
                g = bytearray(f)
                g[i] ^= 1 << bit
                r = self.one(bytes(g))
                # une trame alteree ne doit jamais ressortir « armee »
                self.assertNotIn("armed=1", r, (i, bit))

    def test_other_component_ground_station_and_invalid_autopilot_are_rejected(self):
        self.assertEqual("rejected", self.one(v2_heartbeat(1, 191, 1, 3, 0x80, 4, 0)))      # composant 191 (compagnon)
        self.assertEqual("rejected", self.one(v2_heartbeat(255, 1, 6, 8, 0x80, 4, 0)))      # station sol
        self.assertEqual("rejected", self.one(v2_heartbeat(1, 1, 1, 8, 0x80, 4, 0)))        # autopilote invalide
        self.assertEqual("rejected", self.one(v2_heartbeat(2, 1, 1, 3, 0x80, 4, 0), sys_exp=1))
        self.assertTrue(self.one(v2_heartbeat(2, 1, 1, 3, 0x80, 4, 0), sys_exp=2).startswith("ok"))

    def test_unknown_incompat_flag_is_dropped(self):
        f = bytearray(v2_heartbeat(1, 1, 1, 3, 0x80, 4, 0))
        f[2] = 0x02
        self.assertTrue(self.one(bytes(f)).startswith("none"))

    def test_signed_frame_is_parsed_without_checking_the_signature(self):
        pl = (0).to_bytes(4, "little") + bytes([1, 3, 0x80, 4, 3])
        hdr = bytes([len(pl), 1, 0, 0, 1, 1, 0, 0, 0])
        frame = bytes([0xFD]) + hdr + pl + x25(hdr + pl, 50).to_bytes(2, "little") + bytes(range(13))
        self.assertTrue(self.one(frame).startswith("ok"))

    def test_garbage_and_other_messages_do_not_break_the_stream(self):
        hb1 = v2_heartbeat(1, 1, 1, 3, 0x00, 4, 0, seq=1)
        hb2 = v2_heartbeat(1, 1, 1, 3, 0x80, 4, 0, seq=2)
        other = bytes([0xFD, 4, 0, 0, 9, 1, 1, 30, 0, 0, 1, 2, 3, 4, 0, 0])   # un autre message, CRC non verifie
        stream = bytes([0x00, 0x55, 0xFD]) + hb1[:3] + b"\xff\xfe" + hb1 + other + hb2
        r = run(self.exe, ["S 0", "F " + stream.hex()])[0]
        self.assertTrue(r.startswith("ok"), r)

    def test_link_timeout_and_armed_logic(self):
        out = run(self.exe, ["Q 0", "U 128 1000", "Q 1500", "Q 4000", "Q 4001", "U 1 5000", "Q 5100"])
        self.assertEqual(["alive=0 armed=0", "alive=1 armed=1", "alive=1 armed=1", "alive=0 armed=0", "alive=1 armed=0"], out)

    # --- comparaison avec pymavlink ---
    @unittest.skipIf(mavutil is None, "pymavlink absent")
    def test_random_heartbeats_match_pymavlink(self):
        rnd = random.Random(1234)
        lines, expect = ["S 0"], []
        for _ in range(300):
            typ, ap = rnd.choice([1, 2, 10, 13]), rnd.choice([3, 12, 0])
            base, status, custom = rnd.randrange(256), rnd.randrange(10), rnd.randrange(2 ** 32)
            sysid = rnd.randrange(1, 255)
            for dialect, ver in ((m2, 2), (m1, 1)):
                mav = dialect.MAVLink(None, srcSystem=sysid, srcComponent=1)
                mav.robust_parsing = False
                msg = mav.heartbeat_encode(typ, ap, base, custom, status, 3)
                raw = msg.pack(mav)
                lines.append("F " + bytes(raw).hex())
                expect.append(f"ok n=1 sys={sysid} comp=1 type={typ} ap={ap} base={base} status={status} custom={custom} armed={1 if base & 0x80 else 0}")
        got = run(self.exe, lines)
        self.assertEqual(expect, got)

    @unittest.skipIf(mavutil is None, "pymavlink absent")
    def test_pymavlink_parses_what_the_test_builds(self):
        # garde-fou : les trames construites a la main par les tests sont bien du MAVLink valide
        f = v2_heartbeat(1, 1, 1, 3, 0x80, 4, 99)
        mav = m2.MAVLink(None)
        mav.robust_parsing = False
        msg = mav.parse_char(f)
        self.assertEqual("HEARTBEAT", msg.get_type())
        self.assertEqual(0x80, msg.base_mode)
        self.assertEqual(99, msg.custom_mode)


def v2_msg(msgid, payload, extra, sysid=1, compid=1, seq=0, trim=True):
    pl = payload.rstrip(b"\x00") if trim else payload
    hdr = bytes([len(pl), 0, 0, seq, sysid, compid]) + msgid.to_bytes(3, "little")
    return bytes([0xFD]) + hdr + pl + x25(hdr + pl, extra).to_bytes(2, "little")


def gpos_payload(lat, lon, alt, rel, vx, vy, vz, hdg, t=1000):
    import struct
    return struct.pack("<IiiiihhhH", t, lat, lon, alt, rel, vx, vy, vz, hdg)


def gps_payload(fix, sats=10):
    import struct
    return struct.pack("<QiiiHHHHBB", 0, 0, 0, 0, 0, 0, 0, 0, fix, sats)


def parse_pos(line):
    return {k: float(v) for k, v in (kv.split("=") for kv in line.split()[1:])}


@unittest.skipUnless(shutil.which("gcc"), "gcc absent")
class FcPositionC(unittest.TestCase):
    """Lot 4 : position du controleur de vol (GLOBAL_POSITION_INT et GPS_RAW_INT), reception seule."""

    @classmethod
    def setUpClass(cls):
        cls.dir, cls.exe = build()

    @classmethod
    def tearDownClass(cls):
        shutil.rmtree(cls.dir, ignore_errors=True)

    GP = (488566000, 23522000, 120000, 30500, 300, -400, -150, 18000)   # Paris, 120 m MSL, 30,5 m au-dessus du depart

    def feed(self, fix=3, gp=None, t_gpos=1000, t_gps=1000, now=1500, sys_exp=0, **kw):
        gp = gp or self.GP
        lines = ["S %d" % sys_exp, "Z",
                 "G %s %d" % (v2_msg(33, gpos_payload(*gp), 104, **kw).hex(), t_gpos),
                 "G %s %d" % (v2_msg(24, gps_payload(fix), 24, **kw).hex(), t_gps),
                 "R %d" % now]
        return run(self.exe, lines)[-1]

    def test_hand_built_position_is_decoded(self):
        p = parse_pos(self.feed())
        self.assertAlmostEqual(48.8566, p["lat"], 6)
        self.assertAlmostEqual(2.3522, p["lon"], 6)
        self.assertAlmostEqual(5.0, p["spd"], 3)         # 3-4-5 : (3 m/s nord, -4 m/s est)
        self.assertAlmostEqual(180.0, p["crs"], 2)
        self.assertAlmostEqual(120.0, p["alt"], 3)
        self.assertAlmostEqual(30.5, p["rel"], 3)
        self.assertAlmostEqual(1.5, p["vz"], 3)           # vz = -150 cm/s (vers le bas negatif = montee) : montee de 1,5 m/s

    def test_no_position_without_a_3d_fix(self):
        self.assertEqual("pos none", self.feed(fix=2))
        self.assertEqual("pos none", self.feed(fix=0))
        self.assertTrue(self.feed(fix=4).startswith("pos lat="))

    def test_stale_messages_are_not_used(self):
        self.assertEqual("pos none", self.feed(now=1000 + 2001))
        self.assertTrue(self.feed(now=1000 + 2000).startswith("pos lat="))
        self.assertEqual("pos none", self.feed(t_gps=0, now=2500))

    def test_zero_and_out_of_range_coordinates_are_refused(self):
        self.assertEqual("pos none", self.feed(gp=(0, 0, 0, 0, 0, 0, 0, 65535)))
        self.assertEqual("pos none", self.feed(gp=(900000001, 0, 0, 0, 0, 0, 0, 0)))
        self.assertEqual("pos none", self.feed(gp=(0, -1800000001, 0, 0, 0, 0, 0, 0)))

    def test_unknown_heading_gives_zero_course(self):
        p = parse_pos(self.feed(gp=(488566000, 23522000, 0, 0, 0, 0, 0, 65535)))
        self.assertEqual(0.0, p["crs"])

    def test_other_component_and_other_system_are_ignored(self):
        self.assertEqual("pos none", self.feed(compid=191))
        self.assertEqual("pos none", self.feed(sysid=2, sys_exp=1))
        self.assertTrue(self.feed(sysid=2, sys_exp=2).startswith("pos lat="))

    def test_bad_crc_is_ignored_and_never_yields_a_position(self):
        f = bytearray(v2_msg(33, gpos_payload(*self.GP), 104))
        g = v2_msg(24, gps_payload(3), 24)
        good = run(self.exe, ["S 0", "Z", "G %s 1000" % bytes(f).hex(), "G %s 1000" % g.hex(), "R 1200"])[-1]
        self.assertTrue(good.startswith("pos lat="))
        for i in range(1, len(f)):
            for bit in (0x01, 0x10, 0x80):
                h = bytearray(f)
                h[i] ^= bit
                r = run(self.exe, ["S 0", "Z", "G %s 1000" % bytes(h).hex(), "G %s 1000" % g.hex(), "R 1200"])[-1]
                # une trame alteree ne produit jamais une position differente de la bonne
                self.assertIn(r, ("pos none", good), (i, bit))

    def test_wrong_crc_extra_is_refused(self):
        bad = v2_msg(33, gpos_payload(*self.GP), 105)
        r = run(self.exe, ["S 0", "Z", "G %s 1000" % bad.hex(), "G %s 1000" % v2_msg(24, gps_payload(3), 24).hex(), "R 1200"])[-1]
        self.assertEqual("pos none", r)

    def test_position_does_not_disturb_heartbeat_decoding(self):
        hb = v2_heartbeat(1, 1, 1, 3, 0x80, 4, 0)
        stream = v2_msg(33, gpos_payload(*self.GP), 104) + hb + v2_msg(24, gps_payload(3), 24)
        self.assertTrue(run(self.exe, ["S 0", "F " + stream.hex()])[0].startswith("ok"))

    @unittest.skipIf(mavutil is None, "pymavlink absent")
    def test_random_positions_match_pymavlink(self):
        rnd = random.Random(99)
        for ver, dialect in ((2, m2), (1, m1)):
            for _ in range(150):
                lat, lon = rnd.randrange(-899000000, 899000000), rnd.randrange(-1799000000, 1799000000)
                if lat == 0 and lon == 0:
                    continue
                alt, rel = rnd.randrange(-50000, 4000000), rnd.randrange(-100000, 2000000)
                vx, vy, vz = (rnd.randrange(-3000, 3000) for _ in range(3))
                hdg = rnd.choice([rnd.randrange(0, 36000), 65535])
                fix, sats, sysid = rnd.randrange(3, 7), rnd.randrange(4, 20), rnd.randrange(1, 255)
                mav = dialect.MAVLink(None, srcSystem=sysid, srcComponent=1)
                mav.robust_parsing = False
                g1 = bytes(mav.global_position_int_encode(5000, lat, lon, alt, rel, vx, vy, vz, hdg).pack(mav))
                g2 = bytes(mav.gps_raw_int_encode(0, fix, lat, lon, alt, 100, 200, 300, 400, sats).pack(mav))
                out = run(self.exe, ["S 0", "Z", "G %s 100" % g1.hex(), "G %s 100" % g2.hex(), "R 200"])[-1]
                p = parse_pos(out)
                self.assertAlmostEqual(lat / 1e7, p["lat"], 6)
                self.assertAlmostEqual(lon / 1e7, p["lon"], 6)
                self.assertAlmostEqual(alt / 1000.0, p["alt"], 3)
                self.assertAlmostEqual(rel / 1000.0, p["rel"], 3)
                self.assertAlmostEqual(-vz / 100.0, p["vz"], 3)
                self.assertAlmostEqual(0.0 if hdg == 65535 else hdg / 100.0, p["crs"], 2)
                self.assertAlmostEqual(((vx / 100.0) ** 2 + (vy / 100.0) ** 2) ** 0.5, p["spd"], 2)


class NoEmission(unittest.TestCase):
    def test_module_has_no_radio_or_gate_dependency(self):
        for p in (ROOT / "firmware" / "src" / "fc_link.c", ROOT / "firmware" / "src" / "fc_link.h"):
            t = p.read_text(encoding="utf-8")
            for bad in ("emit_gate", "rf_enabled", "esp_wifi", "gate_", "WiFi", "Serial"):
                self.assertNotIn(bad, t, f"{p.name} : {bad}")


if __name__ == "__main__":
    unittest.main()
