#!/usr/bin/env python3
import math, os, sys, unittest
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "tools"))
import approach_planner as ap


class Approach(unittest.TestCase):
    def test_no_wind_geometry(self):
        items = ap.plan_approach(48.8, 2.1, 90.0, 0.0, 18.0, 30.0)
        self.assertEqual([i["kind"] for i in items], [ap.WAYPOINT, ap.RELEASE, ap.WAYPOINT, ap.IMPACT])
        a, r, e, imp = items
        t = math.sqrt(2 * 30.0 / ap.G)
        d = ap.distance_m(r["lat"], r["lon"], imp["lat"], imp["lon"])
        self.assertAlmostEqual(d, 18.0 * t, delta=0.05)                       # 18 m/s pendant la chute
        # vent d'est (90) : on vole vers l'est, le largage est a l'ouest de l'impact
        self.assertAlmostEqual(ap.bearing_deg(r["lat"], r["lon"], imp["lat"], imp["lon"]), 90.0, delta=0.05)
        self.assertAlmostEqual(ap.distance_m(a["lat"], a["lon"], r["lat"], r["lon"]), 260.0, delta=0.5)
        self.assertAlmostEqual(ap.distance_m(imp["lat"], imp["lon"], e["lat"], e["lon"]), 120.0, delta=0.5)
        self.assertEqual((r["alt_m"], a["alt_m"], e["alt_m"], imp["alt_m"]), (30.0, 30.0, 30.0, 0.0))

    def test_headwind_shortens_lead(self):
        calm = ap.plan_approach(48.8, 2.1, 250.0, 0.0, 18.0, 30.0)
        windy = ap.plan_approach(48.8, 2.1, 250.0, 6.0, 18.0, 30.0)
        d0 = ap.distance_m(calm[1]["lat"], calm[1]["lon"], 48.8, 2.1)
        d1 = ap.distance_m(windy[1]["lat"], windy[1]["lon"], 48.8, 2.1)
        t = math.sqrt(2 * 30.0 / ap.G)
        self.assertAlmostEqual(d1, 12.0 * t, delta=0.05)                      # vitesse sol 12 m/s
        self.assertLess(d1, d0)
        self.assertAlmostEqual(ap.bearing_deg(windy[0]["lat"], windy[0]["lon"], 48.8, 2.1), 250.0, delta=0.1)   # on vole face au vent

    def test_axis_all_headings(self):
        for wf in range(0, 360, 45):
            items = ap.plan_approach(-33.9, 151.2, float(wf), 4.0, 20.0, 40.0)
            a, r, e, imp = items
            for p, q in ((a, r), (r, imp), (imp, e)):
                self.assertAlmostEqual(ap.bearing_deg(p["lat"], p["lon"], q["lat"], q["lon"]), float(wf), delta=0.2)

    def test_drag_factor_and_ground_alt(self):
        a = ap.plan_approach(48.8, 2.1, 0.0, 6.0, 18.0, 30.0, drag_factor=0.0)
        b = ap.plan_approach(48.8, 2.1, 0.0, 6.0, 18.0, 30.0, drag_factor=1.0)
        da = ap.distance_m(a[1]["lat"], a[1]["lon"], 48.8, 2.1)
        db = ap.distance_m(b[1]["lat"], b[1]["lon"], 48.8, 2.1)
        t = math.sqrt(2 * 30.0 / ap.G)
        self.assertAlmostEqual(db, 6.0 * t, delta=0.05)                       # eau emportee par le vent : recule de vent*t... du cote vent
        self.assertLess(db, da)
        c = ap.plan_approach(48.8, 2.1, 0.0, 0.0, 18.0, 30.0, ground_alt_m=12.0, cruise_agl_m=60.0)
        self.assertEqual((c[0]["alt_m"], c[1]["alt_m"], c[3]["alt_m"]), (72.0, 42.0, 12.0))

    def test_errors(self):
        bad = [dict(args=(95.0, 2.1, 0, 0, 18, 30)), dict(args=(48.8, 2.1, 0, 0, 18, 0)), dict(args=(48.8, 2.1, 0, 14, 18, 30)),
               dict(args=(48.8, 2.1, 0, -1, 18, 30)), dict(args=(48.8, 2.1, 0, 0, 0, 30))]
        for b in bad:
            with self.assertRaises(ap.PlanError):
                ap.plan_approach(*b["args"])
        with self.assertRaises(ap.PlanError):
            ap.plan_approach(48.8, 2.1, 0, 0, 18, 30, drag_factor=1.5)

    def test_pi_line_roundtrip(self):
        items = ap.plan_approach(48.8, 2.1, 250.0, 6.0, 18.0, 30.0)
        line = ap.to_pi_line(items)
        self.assertTrue(line.startswith("PLAN,4,0,") and "," + "1" + "," in line and line.endswith(",0.0"))
        back = ap.from_pi_line(line)
        for x, y in zip(items, back):
            self.assertEqual(x["kind"], y["kind"])
            self.assertAlmostEqual(x["lat"], y["lat"], places=6); self.assertAlmostEqual(x["lon"], y["lon"], places=6)
        self.assertLess(len(line), 400)
        with self.assertRaises(ap.PlanError):
            ap.to_pi_line(items[:1])


if __name__ == "__main__":
    unittest.main(verbosity=1)
