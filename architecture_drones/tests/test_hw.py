import dataclasses
import pathlib
import sys
import unittest
import xml.etree.ElementTree as ET

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.dont_write_bytecode = True
sys.path.insert(0, str(ROOT))
from hw import ardupilot, checks, export, legal, linkbudget, render  # noqa: E402
from hw.model import FC_SERIAL, Net, Part, Pin, designs  # noqa: E402


def errors(design):
    return [f for f in checks.run_all(design) if f.level == "erreur"]


def with_part(design, ref, **kw):
    parts = dict(design.parts)
    parts[ref] = dataclasses.replace(parts[ref], **kw)
    return dataclasses.replace(design, parts=parts)


def with_nets(design, nets):
    return dataclasses.replace(design, nets=nets)


class Reference(unittest.TestCase):
    def test_designs_have_no_error(self):
        for k, d in designs().items():
            self.assertEqual([], errors(d), k)

    def test_every_powered_part_is_on_a_rail(self):
        for d in designs().values():
            self.assertEqual([], [f for f in checks.check_power(d) if "aucun reseau" in f.msg])

    def test_d2_has_the_same_lora_module_as_d1_and_no_companion_computer(self):
        d1, d2 = designs()["D1"], designs()["D2"]
        self.assertIn("SRV5", d2.parts)
        self.assertEqual(d1.parts["LORA1"], d2.parts["LORA1"])     # meme module, memes broches, memes courants
        for ref in ("PI1", "CONV1"):
            self.assertIn(ref, d1.parts)
            self.assertNotIn(ref, d2.parts)
        n2 = {n.name: n for n in d2.nets}
        self.assertEqual((("LORA1", "GPIO6"), ("FC1", "UART_CMP_RX")), n2["LORA_TX"].nodes)
        self.assertEqual((("FC1", "UART_CMP_TX"), ("LORA1", "GPIO5")), n2["LORA_RX"].nodes)
        self.assertEqual("MAVLink 2, 115200", n2["LORA_TX"].proto)
        n1 = {n.name: n for n in d1.nets}
        self.assertEqual(n1["LORA_TX"].nodes[0], n2["LORA_TX"].nodes[0])    # meme broche d'emission de la carte LoRa

    def test_required_blocks_are_in_the_drawings(self):
        d1, d2 = designs()["D1"], designs()["D2"]
        for ref in ("FC1", "IMU1", "MOT1", "ESC1", "RX1", "GPS1", "BAL1", "LORA1", "PI1", "AIH1", "CAM1"):
            self.assertIn(ref, d1.parts, ref)
        for ref in ("FC1", "IMU1", "MOT1", "ESC1", "RX1", "GPS1", "BAL1", "LORA1", "SRV5"):
            self.assertIn(ref, d2.parts, ref)
        for ref in ("PI1", "AIH1", "CAM1"):
            self.assertNotIn(ref, d2.parts, ref)
        for d in (d1, d2):
            nets = {n.name: n for n in d.nets}
            self.assertEqual((("FC1", "SPI_IMU"), ("IMU1", "SPI")), tuple(nets["IMU_SPI"].nodes))   # l'IMU reste reliee au controleur de vol
            self.assertEqual((("ESC1", "PHASES"), ("MOT1", "PHASES")), tuple(nets["MOT_PH"].nodes))
        self.assertIn("Hailo", d1.parts["AIH1"].label)

    def test_one_gps_only_and_balise_takes_the_position_from_the_flight_controller(self):
        for k, d in designs().items():
            self.assertNotIn("GNS2", d.parts, k)
            self.assertEqual(1, sum(1 for r in d.parts if r.startswith("GPS") or r.startswith("GNS")), k)
            nets = {n.name: n for n in d.nets}
            self.assertIn("BAL_FC", nets, k)
            self.assertFalse(nets["BAL_FC"].optional, k)               # sans ce lien, la balise n'aurait aucune position
            self.assertEqual((("FC1", "UART_BAL_TX"), ("BAL1", "GPIO25")), tuple(nets["BAL_FC"].nodes))

    def test_telemetry_goes_through_elrs_and_no_sik_radio_is_left(self):
        for k, d in designs().items():
            self.assertNotIn("SIK1", d.parts, k)
            self.assertFalse([n for n in d.nets if n.name.startswith("TEL_")], k)
            self.assertFalse([p for p in d.parts["FC1"].pins if p.name.startswith("UART_TEL")], k)
            rc = {n.name: n for n in d.nets}["RC_TX"]
            self.assertIn("MAVLink 2 (ELRS)", rc.proto)
        self.assertFalse((ROOT / "ardupilot" / "sik_433.txt").exists())

    def test_every_net_node_exists(self):
        for d in designs().values():
            for n in d.nets:
                for ref, pin in n.nodes:
                    d.parts[ref].pin(pin)


class FaultsAreCaught(unittest.TestCase):
    def setUp(self):
        self.d1 = designs()["D1"]

    def test_tx_to_tx(self):
        nets = [Net("GPS_TX", (("GPS1", "UART_TX"), ("FC1", "UART_GPS_TX")), proto="x") if n.name == "GPS_TX" else n for n in self.d1.nets]
        self.assertTrue(any(f.code == "pilote" for f in errors(with_nets(self.d1, nets))))

    def test_two_outputs_on_a_net(self):
        nets = [Net("RC_TX", (("RX1", "UART_TX"), ("FC1", "UART_RC_RX"), ("PI1", "UART0_TX")), proto="x") if n.name == "RC_TX" else n for n in self.d1.nets]
        self.assertTrue(any(f.code in ("pilote", "broche") for f in errors(with_nets(self.d1, nets))))

    def test_overvoltage_on_a_3v3_input(self):
        parts = dict(self.d1.parts)
        gps = parts["GPS1"]
        parts["GPS1"] = dataclasses.replace(gps, pins=tuple(dataclasses.replace(p, level=5.0) if p.name == "UART_TX" else p for p in gps.pins))
        self.assertTrue(any(f.code == "niveau" for f in errors(dataclasses.replace(self.d1, parts=parts))))

    def test_gpio_on_flash(self):
        bal = self.d1.parts["BAL1"]
        pins = tuple(dataclasses.replace(p, name="GPIO7") if p.name == "GPIO25" else p for p in bal.pins)
        d = with_part(self.d1, "BAL1", pins=pins)
        nets = [Net(n.name, tuple((r, "GPIO7" if (r, p) == ("BAL1", "GPIO25") else p) for r, p in n.nodes), n.kind, n.proto) for n in d.nets]
        self.assertTrue(any(f.code == "gpio" and "flash" in f.msg for f in errors(with_nets(d, nets))))

    def test_input_only_gpio_used_as_output(self):
        bal = self.d1.parts["BAL1"]
        pins = tuple(dataclasses.replace(p, name="GPIO35", direction="out") if p.name == "GPIO25" else p for p in bal.pins)
        d = with_part(self.d1, "BAL1", pins=pins)
        nets = [Net(n.name, tuple((r, "GPIO35" if (r, p) == ("BAL1", "GPIO25") else p) for r, p in n.nodes), n.kind, n.proto) for n in d.nets]
        self.assertTrue(any("entree seule" in f.msg for f in errors(with_nets(d, nets))))

    def test_heltec_pin_already_used_by_the_board(self):
        lo = self.d1.parts["LORA1"]
        pins = tuple(dataclasses.replace(p, name="GPIO12") if p.name == "GPIO6" else p for p in lo.pins)
        d = with_part(self.d1, "LORA1", pins=pins)
        nets = [Net(n.name, tuple((r, "GPIO12" if (r, p) == ("LORA1", "GPIO6") else p) for r, p in n.nodes), n.kind, n.proto) for n in d.nets]
        self.assertTrue(any("deja utilise par la carte" in f.msg for f in errors(with_nets(d, nets))))

    def test_rail_overload(self):
        d = with_part(self.d1, "PI1", i_peak_a=6.0)
        self.assertTrue(any(f.code == "alim" and "pointe" in f.msg for f in errors(d)))

    def test_part_not_powered(self):
        nets = [n for n in self.d1.nets if n.name != "5V_CMP"]
        self.assertTrue(any("aucun reseau" in f.msg for f in errors(with_nets(self.d1, nets))))

    def test_part_not_tolerating_a_6s_battery(self):
        parts = dict(self.d1.parts)
        c = parts["CONV1"]
        parts["CONV1"] = dataclasses.replace(c, pins=tuple(dataclasses.replace(p, vmax=12.6) if p.name == "V_IN" else p for p in c.pins))
        self.assertTrue(any("25,2 V" in f.msg for f in errors(dataclasses.replace(self.d1, parts=parts))))

    def test_wrong_supply_voltage(self):
        parts = dict(self.d1.parts)
        c = parts["PI1"]
        parts["PI1"] = dataclasses.replace(c, pins=tuple(dataclasses.replace(p, vmax=5.0) if p.name == "V" else p for p in c.pins))
        self.assertTrue(any("accepte" in f.msg for f in errors(dataclasses.replace(self.d1, parts=parts))))


class Legislation(unittest.TestCase):
    def test_no_link_violates_a_limit(self):
        self.assertEqual([], [m for m in legal.check_links() if m[0] == "erreur"])

    def test_elrs_receiver_telemetry_is_checked_too(self):
        rx = [l for l in legal.links() if l.name.startswith("Telemetrie ELRS du recepteur")]
        self.assertEqual(1, len(rx))
        self.assertTrue(all(lv != "erreur" for lv, _ in legal.evaluate(rx[0])))
        hot = legal.RadioLink("Recepteur a amplificateur 100 mW", "2400", 2400.4, 2479.0, 20.0, 2.0, None)
        self.assertTrue(any(lv == "erreur" for lv, _ in legal.evaluate(hot)))

    def test_elrs_100mw_with_antenna_gain_is_rejected(self):
        l = legal.RadioLink("ELRS 100 mW", "2400", 2400.4, 2479.0, 20.0, 2.0, None)
        self.assertTrue(any(lv == "erreur" for lv, _ in legal.evaluate(l)))

    def test_lora_duty_above_limit_is_rejected(self):
        l = legal.RadioLink("LoRa", "869", 869.4625, 869.5875, 14.0, 2.0, 25.0)
        self.assertTrue(any(lv == "erreur" for lv, _ in legal.evaluate(l)))

    def test_lora_outside_its_band_is_rejected(self):
        l = legal.RadioLink("LoRa mal centre", "869", 869.4, 869.7, 14.0, 2.0, 5.0)
        self.assertTrue(any(lv == "erreur" for lv, _ in legal.evaluate(l)))

    def test_lora_firmware_settings_match_the_model(self):
        cfg = (ROOT.parent / "protocole_lora" / "src" / "config.h")
        if not cfg.exists():
            self.skipTest("protocole_lora absent")
        t = cfg.read_text(encoding="utf-8")
        self.assertIn("LORA_FREQ_MHZ      869.525f", t)
        self.assertIn("LORA_BW_KHZ        125.0f", t)
        self.assertIn("LORA_POWER_DBM     14", t)
        self.assertIn("DUTY_LIMIT_PERCENT 10.0f", t)
        l = [x for x in legal.links() if "LoRa" in x.name][0]
        self.assertEqual(14.0, l.tx_dbm)
        self.assertAlmostEqual(869.525, (l.f_lo + l.f_hi) / 2, places=3)

    def test_lora_airtime_matches_the_figures_of_protocole_lora(self):
        self.assertAlmostEqual(205.0, legal.lora_airtime_ms(124), delta=1.0)    # DROP_PLAN dans une trame de 124 octets

    def test_two_second_resend_exceeds_the_duty_limit(self):
        lv, msg = legal.lora_demand_check(2.0, 124)
        self.assertEqual("avertissement", lv)
        self.assertIn("10.3", msg)
        self.assertEqual("info", legal.lora_demand_check(4.0, 124)[0])

    def test_hourly_duty_of_every_node_stays_under_the_limit_with_heartbeats(self):
        sc = legal.lora_hour_scenario()
        self.assertEqual({"drone 1", "drone 2", "station sol (relais)"}, set(sc))
        for node, pct in sc.items():
            self.assertLess(pct, 10.0, node)
            self.assertGreater(pct, 4.0, node)        # les heartbeats seuls pesent deja 4,1 %
        self.assertEqual([], [m for m in legal.lora_scenario_check() if m[0] == "erreur"])
        # sans limite de duree sur la reemission, le relais de la station sol depasserait la limite : le scenario le voit
        self.assertGreater(legal.lora_hour_scenario(burst_s=3600.0)["station sol (relais)"], 10.0)

    def test_balise_power_ceiling_keeps_eirp_under_20_dbm(self):
        b = [x for x in legal.links() if x.name.startswith("Balise")]
        self.assertEqual(1, len(b))
        self.assertLessEqual(b[0].tx_dbm + b[0].gain_dbi, 20.0)

    def test_sources_are_cited(self):
        for k, b in legal.BANDS.items():
            self.assertTrue(b.power_src.startswith("https://"), k)


class Outputs(unittest.TestCase):
    def test_svg_are_well_formed_and_clean(self):
        for k, d in designs().items():
            svg, geo = render.signal_svg(d)
            ET.fromstring(svg)
            ET.fromstring(render.power_svg(d))
            L, B = geo["labels"], list(geo["boxes"].values())
            for i, a in enumerate(L):
                self.assertTrue(0 <= a[0] and a[0] + a[2] <= geo["width"], (k, a[4]))
                for b in L[i + 1:]:
                    self.assertFalse(a[0] < b[0] + b[2] and b[0] < a[0] + a[2] and a[1] < b[1] + b[3] and b[1] < a[1] + a[3], (k, a[4], b[4]))
                for bx in B:
                    self.assertFalse(a[0] < bx["x"] + bx["w"] and bx["x"] < a[0] + a[2] and a[1] < bx["y"] + bx["h"] and bx["y"] < a[1] + a[3], (k, a[4], bx["ref"]))
            for i, a in enumerate(B):
                for b in B[i + 1:]:
                    self.assertFalse(a["x"] < b["x"] + b["w"] and b["x"] < a["x"] + a["w"] and a["y"] < b["y"] + b["h"] and b["y"] < a["y"] + a["h"], (k, a["ref"], b["ref"]))
        ds = designs()
        ET.fromstring(render.system_svg())
        ET.fromstring(render.pinout_svg(ds["D1"], "BAL1"))
        ET.fromstring(render.pinout_svg(ds["D1"], "LORA1"))

    def test_generated_files_are_up_to_date(self):
        ds = designs()
        for k, d in ds.items():
            self.assertEqual(render.signal_svg(d)[0], (ROOT / "out" / f"{k}_cablage_signaux.svg").read_text(encoding="utf-8"), k)
            self.assertEqual(render.power_svg(d), (ROOT / "out" / f"{k}_alimentation.svg").read_text(encoding="utf-8"), k)
            self.assertEqual(export.netlist_json(d), (ROOT / "out" / f"{k}_netlist.json").read_text(encoding="utf-8"), k)
            self.assertEqual(ardupilot.param_file(d), (ROOT / "ardupilot" / f"{k}_plane.param").read_text(encoding="utf-8"), k)
        self.assertEqual(render.system_svg(), (ROOT / "out" / "systeme_liaisons.svg").read_text(encoding="utf-8"))
        self.assertEqual(export.report_md(ds), (ROOT / "out" / "controles.md").read_text(encoding="utf-8"))
        self.assertEqual(linkbudget.report_md(), (ROOT / "out" / "bilan_liaison.md").read_text(encoding="utf-8"))

    def test_companion_serial_settings_follow_the_wiring(self):
        d1, d2 = ardupilot.param_file(designs()["D1"]), ardupilot.param_file(designs()["D2"])
        self.assertIn("SERIAL4_PROTOCOL 2\nSERIAL4_BAUD 460", d1)    # Raspberry Pi 5 : 460800
        self.assertIn("SERIAL4_PROTOCOL 2\nSERIAL4_BAUD 115", d2)    # carte LoRa : 115200, comme dans protocole_lora/src/config.h

    def test_serial_roles_are_unique(self):
        self.assertEqual(len(FC_SERIAL), len(set(FC_SERIAL.values())))

    def test_param_files_do_not_touch_the_regulatory_emission(self):
        for d in designs().values():
            t = ardupilot.param_file(d)
            self.assertNotIn("rf_enabled", t)
            self.assertIn("FS_LONG_ACTN 1", t)
            # la section a valider reste en commentaire
            for line in t.split("# --- A VALIDER")[1].splitlines()[1:]:
                self.assertTrue(line.startswith("#") or not line.strip(), line)

    def test_emergency_script_is_marked_untested_and_never_transmits(self):
        s = (ROOT / "ardupilot" / "scripts" / "arret_urgence.lua").read_text(encoding="utf-8")
        self.assertIn("NON ESSAYE", s)
        for bad in ("socket", "mavlink", "wifi", "rf_enabled", "io.open", "os.execute"):
            self.assertNotIn(bad, s.lower())

    def test_serial_numbers_follow_the_board_page(self):
        self.assertEqual({"rc": 1, "balise": 2, "gps": 3, "companion": 4}, FC_SERIAL)
        for d in designs().values():
            t = ardupilot.param_file(d)
            self.assertIn("BRD_ALT_CONFIG 1", t)
            self.assertIn("SERIAL1_PROTOCOL 2 ", t)          # ELRS en mode MAVLink
            self.assertIn("SERIAL1_BAUD 460", t)
            self.assertIn("RSSI_TYPE 5", t)
            self.assertIn("SR1_EXT_STAT 1", t)
            self.assertIn("SR1_ADSB 0", t)
            self.assertNotIn("SERIAL5_PROTOCOL", t)
            self.assertIn("SERIAL3_PROTOCOL 5", t)
            self.assertIn("SR2_POSITION 2", t)
            self.assertIn("SR2_EXT_STAT 2", t)

    def test_no_module_can_transmit(self):
        for p in (ROOT / "hw").glob("*.py"):
            t = p.read_text(encoding="utf-8")
            for bad in ("import socket", "import serial", "scapy", "subprocess", "requests"):
                self.assertNotIn(bad, t, p.name)


class LinkBudget(unittest.TestCase):
    def test_free_space_loss_reference_value(self):
        self.assertAlmostEqual(92.44, linkbudget.fspl_db(1000.0, 1000.0), places=2)

    def test_lora_sensitivity_formula(self):
        self.assertAlmostEqual(-124.5, linkbudget.lora_sensitivity_dbm(7, 125.0), delta=0.1)
        self.assertLess(linkbudget.lora_sensitivity_dbm(9, 125.0), linkbudget.lora_sensitivity_dbm(7, 125.0))

    def test_lora_holds_at_every_distance_and_nrf24_does_not(self):
        c = {x.name.split(" ")[0]: x for x in linkbudget.candidates()}
        for d in linkbudget.DISTANCES_M:
            self.assertTrue(linkbudget.holds(c["LoRa"], d), d)
        self.assertFalse(linkbudget.holds(c["nRF24L01+"], 150))
        self.assertGreater(c["LoRa"].payload_max, 124)           # un DROP_PLAN tient dans une trame
        self.assertLess(c["nRF24L01+"].payload_max, 124)         # il faudrait le fragmenter

    def test_lora_candidate_matches_the_radio_settings_checked_by_legal(self):
        l = [x for x in legal.links() if x.name.startswith("Liaison LoRa")][0]
        c = [x for x in linkbudget.candidates() if x.name.startswith("LoRa")][0]
        self.assertEqual(l.tx_dbm, c.tx_dbm)
        self.assertAlmostEqual(c.f_mhz, (l.f_lo + l.f_hi) / 2, places=3)

    def test_team_range_requirement_150_to_300_m(self):
        lora = [c for c in linkbudget.candidates() if c.name.startswith("LoRa")][0]
        sat, full = linkbudget.meets_team_requirement(lora)
        self.assertTrue(sat and full)
        self.assertGreaterEqual(linkbudget.margin_db(lora, 150, obstructed=True), 20.0)
        self.assertGreaterEqual(linkbudget.margin_db(lora, 300, obstructed=True), 20.0)
        for c in linkbudget.candidates():
            if not c.name.startswith("LoRa"):
                self.assertFalse(linkbudget.meets_team_requirement(c)[0], c.name)   # ni le nRF24 ni l'ESP-NOW ne tiennent 150 m en terrain encombre

    def test_obstructed_model_is_harsher_than_free_space(self):
        for c in linkbudget.candidates():
            self.assertLess(linkbudget.margin_db(c, 150, True), linkbudget.margin_db(c, 150, False))
            self.assertLess(linkbudget.range_at_required_margin_m(c, True), linkbudget.range_at_required_margin_m(c, False))

    def test_airtime_figures_in_the_report(self):
        t = linkbudget.report_md()
        self.assertIn("205 ms", t)
        self.assertIn("2.05 s pour 10 %", t)


if __name__ == "__main__":
    unittest.main()
