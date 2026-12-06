# SPDX-License-Identifier: GPL-2.0-or-later
"""Run with: python3 -m unittest discover -s tests (requires jsbsim)."""

import copy
import math
from pathlib import Path
import tempfile
import unittest
import xml.etree.ElementTree as ET

import jsbsim


ROOT = Path(__file__).resolve().parents[1]
OPTION = "/sim/model/c172p/automatic-mixture"
LEVER = "/controls/engines/current-engine/mixture"


class AutomaticMixtureTest(unittest.TestCase):
    def setUp(self):
        # Execute the production mixture channels with the real piston engines,
        # without requiring FlightGear's scenery, GUI or unrelated systems.
        source = ET.parse(ROOT / "c172p.xml").getroot()
        model = ET.Element("fdm_config", name="mixture-test", version="2.0")
        for section in ("metrics", "mass_balance", "ground_reactions", "propulsion"):
            model.append(copy.deepcopy(source.find(section)))
        control = ET.SubElement(model, "flight_control", name="Mixture test")
        system = ET.SubElement(model, "system", name="Density altitude")
        density = ET.SubElement(system, "channel", name="Density altitude")
        engine = ET.parse(ROOT / "Systems/c172p-engine.xml").getroot()
        for name in ("density-altitude-ft", "auto-engine-mixture"):
            density.append(copy.deepcopy(engine.find(f".//fcs_function[@name='{name}']")))
        control.append(copy.deepcopy(source.find("./flight_control/channel[@name='Mixture']")))
        aerodynamics = ET.SubElement(model, "aerodynamics")
        for axis in ("DRAG", "SIDE", "LIFT", "ROLL", "PITCH", "YAW"):
            ET.SubElement(aerodynamics, "axis", name=axis)

        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        ET.ElementTree(model).write(Path(self.directory.name) / "mixture-test.xml")
        self.fdm = jsbsim.FGFDMExec(None)
        self.fdm.set_debug_level(0)
        self.fdm.set_aircraft_path(self.directory.name)
        self.fdm.set_engine_path(str(ROOT / "Engines"))
        defaults = ET.parse(ROOT / "c172p-main.xml")
        self.fdm[OPTION] = (
            defaults.findtext("./sim/model/c172p/automatic-mixture") == "true"
        )
        for prop, value in {
            LEVER: 0.0,
            "/environment/pressure-inhg": 29.92,
            "/environment/temperature-degc": 15.0,
            "/position/altitude-ft": 0.0,
            "/controls/engines/engine/primer": 3.0,
            "/controls/engines/current-engine/throttle": 0.2,
            "/controls/engines/engine/use-primer": 0.0,
            "/engines/engine[0]/oil-temperature-degf": 100.0,
            "/engines/engine[1]/oil-temperature-degf": 100.0,
        }.items():
            self.fdm[prop] = value
        self.assertTrue(self.fdm.load_model("mixture-test", False))
        self.assertTrue(self.fdm.run_ic())

    def step(self):
        self.assertTrue(self.fdm.run())

    def assert_mixture(self, expected):
        self.assertAlmostEqual(self.fdm[LEVER], expected)
        for index in (0, 1):
            self.assertAlmostEqual(
                self.fdm[f"fcs/mixture-pos-norm[{index}]"],
                1.27 * math.sqrt(expected),
            )

    def test_automatic_mixture_overrides_manual_input_and_tracks_altitude(self):
        for altitude, temperature, expected in (
            (0, 15, 1.0),
            (3000, 15 - 3000 * 0.0019812, 0.7),
            (6000, 15 - 6000 * 0.0019812, 0.5),
            (15000, 15 - 15000 * 0.0019812, 0.25),
            (20000, 15 - 20000 * 0.0019812, 0.25),
            (-1000, 15 + 1000 * 0.0019812, 1.0),
            (0, 40, 0.7),
            (0, 15, 1.0),
        ):
            for manual in (0.0, 0.2, 1.0):
                with self.subTest(altitude=altitude, temperature=temperature, manual=manual):
                    self.fdm["/position/altitude-ft"] = altitude
                    self.fdm["/environment/temperature-degc"] = temperature
                    self.fdm[LEVER] = manual
                    self.step()
                    self.assert_mixture(expected)

    def test_disabling_restores_manual_control_and_cutoff(self):
        self.fdm[OPTION] = 0
        for manual in (0.4, 1.0, 0.0):
            self.fdm[LEVER] = manual
            self.step()
            self.assert_mixture(manual)
        self.fdm[OPTION] = 1
        self.step()
        self.assert_mixture(1.0)

    def test_reset_restores_automatic_mixture_but_preserves_disabled_option(self):
        for enabled in (1, 0):
            with self.subTest(enabled=enabled):
                self.fdm[OPTION] = enabled
                self.fdm[LEVER] = 0
                self.fdm.reset_to_initial_conditions(0)
                self.assertEqual(self.fdm[OPTION], enabled)
                self.assert_mixture(float(enabled))

    def test_primer_logic_is_preserved(self):
        self.fdm["/controls/engines/engine/use-primer"] = 1
        self.fdm["/controls/engines/engine/primer"] = 0
        for index in (0, 1):
            self.fdm[f"/engines/engine[{index}]/oil-temperature-degf"] = 50
        self.step()
        self.assertEqual(self.fdm[LEVER], 1.0)
        for index in (0, 1):
            self.assertEqual(self.fdm[f"fcs/mixture-pos-norm[{index}]"], 0.0)

        self.fdm["/controls/engines/engine/primer"] = 3
        self.step()
        self.assert_mixture(1.0)


if __name__ == "__main__":
    unittest.main()
