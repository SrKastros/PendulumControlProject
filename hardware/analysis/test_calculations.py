"""Compare exported engineering calculations with the controller's inputs (no hardware)."""
import json
import math
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import params as p  # noqa: E402


class CalculationsTest(unittest.TestCase):
    def test_elbow_idler_range(self):
        def can_fit(length):
            r = p.pitch_d(p.N_ELBOW) / 2
            back = p.IDLER["d"] / 2 + p.IDLER["back"]
            shortest, longest = (length + 2 * math.pi * r
                                 + 2 * p.belt_bend(p.IDLER[stop], r, back, length / 2)
                                 for stop in ("y1", "y0"))
            return shortest < p.BELT_ELBOW < longest

        self.assertTrue(can_fit(p.L1))
        self.assertTrue(can_fit(139.5))
        self.assertFalse(can_fit(139.4))
        self.assertFalse(can_fit(139.8))

    def test_consistent_dynamics(self):
        model = json.loads((HERE.parent / "generated/plant_parameters.json").read_text())
        masses = json.loads((HERE / "mass_properties.json").read_text())
        data = json.loads((HERE / "results/calculations.json").read_text())["plant"]
        upper, lower = model["upper"], model["lower"]
        reach = model["upper_length"]
        self.assertAlmostEqual(data["h"], reach * lower["mass"] * lower["joint_to_com"], 12)
        self.assertGreater(data["J1"] * data["J2"] - data["h"] ** 2, 0)
        for i, link in enumerate((upper, lower), 1):
            moment = link["mass"] * link["joint_to_com"]
            # CAD includes the small lateral centroid offset absent from the planar dynamics.
            y = masses[f"link{i}"]["com_mm"][1] * 1e-3
            inertia = (link["inertia_about_com"] + link["drive_inertia"]
                       + link["mass"] * (link["joint_to_com"] ** 2 + y ** 2))
            if i == 1:
                moment += reach * lower["mass"]
                inertia += reach ** 2 * lower["mass"]
            self.assertAlmostEqual(data[f"G{i}"], moment * model["gravity"], 12)
            self.assertAlmostEqual(data[f"J{i}"], inertia, 12)


if __name__ == "__main__":
    unittest.main()
