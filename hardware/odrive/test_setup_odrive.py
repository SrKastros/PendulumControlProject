"""Tests for setup_odrive.py with a stand-in board. No hardware and no odrive package needed.

    python3 -m unittest discover -s hardware/odrive
"""
import itertools
import math
import unittest

import setup_odrive as s


class Node:
    """Object tree that rejects any attribute it was not built with."""

    def __init__(self, paths):
        children = {}
        for path, value in paths.items():
            head, _, rest = path.partition(".")
            children.setdefault(head, {})[rest] = value
        for head, inner in children.items():
            object.__setattr__(self, head, inner[""] if "" in inner else Node(inner))

    def __setattr__(self, name, value):
        if name not in self.__dict__:
            raise AttributeError(name)
        object.__setattr__(self, name, value)


def board(firmware=(0, 5, 1), variant=24, volts=24.0, minor=6):
    paths = {path: 0 for path in s.settings(firmware, 2.0, "first", False)}
    paths.update({
        "fw_version_major": firmware[0], "fw_version_minor": firmware[1],
        "fw_version_revision": firmware[2], "hw_version_major": 3, "hw_version_minor": minor,
        "hw_version_variant": variant, "vbus_voltage": volts,
        "axis0.current_state": 1, "axis1.current_state": 1, "can.config.baud_rate": 250000,
        "can.set_baud_rate": None, "save_configuration": None, "reboot": None,
        **{s.thermistor_path(axis, firmware) + ".temperature": 21.0 for axis in s.AXES},
    })
    node = Node(paths)
    calls = []
    node.can.set_baud_rate = lambda rate: setattr(node.can.config, "baud_rate", rate)
    node.save_configuration = lambda: calls.append("save")
    node.reboot = lambda: calls.append("reboot")
    return node, calls


class SetupTest(unittest.TestCase):
    def test_nonfinite_voltage_never_passes_identification(self):
        for value in (math.nan, math.inf, -math.inf):
            for bus, meter in ((value, 24.0), (24.0, value)):
                with self.subTest(bus=bus, meter=meter), self.assertRaises(s.Refused):
                    s.identify(board(volts=bus)[0], meter)

    def test_save_rejection_and_link_failure_are_not_success(self):
        def lost_link():
            raise ConnectionError("injected disconnection")

        for firmware in ((0, 5, 1), (0, 5, 6)):
            for save in (lambda: False, lost_link):
                node, calls = board(firmware)
                node.save_configuration = save
                with self.assertRaises(s.Refused):
                    s.write(node, firmware, s.settings(firmware, 2.0, "first", False))
                self.assertNotIn("reboot", calls)

        node, calls = board()
        node.reboot = lost_link
        with self.assertRaisesRegex(s.Refused, "unconfirmed"):
            s.write(node, (0, 5, 1), s.settings((0, 5, 1), 2.0, "first", False))
        self.assertEqual(calls, ["save"])

    def test_wrong_board_voltage_build_is_refused(self):
        for reading in (24.0 * 19 / 11, 24.0 * 11 / 19):
            with self.assertRaises(s.Refused):
                s.identify(board(volts=reading)[0], 24.0)

    def test_unknown_firmware_or_board_is_refused(self):
        for odd in (board(firmware=(0, 5, 1), minor=4)[0], self.with_firmware((0, 5, 4))):
            with self.assertRaises(s.Refused):
                s.identify(odd, 24.0)

    @staticmethod
    def with_firmware(version):
        node, _ = board()
        node.fw_version_revision = version[2]
        return node

    def test_any_board_can_be_described(self):
        node, _ = board()
        node.axis0.current_state = 8
        found = dict(line.split(": ", 1) for line in s.describe(node))
        self.assertEqual(found["fw_version_minor"], "5")
        self.assertEqual(found["axis0.current_state"], "8")
        self.assertEqual(found["axis1.motor.error"], "not in this firmware")

    def test_moving_axis_is_refused(self):
        node, _ = board()
        node.axis0.current_state = 8
        with self.assertRaises(s.Refused):
            s.identify(node, 24.0)

    def test_write_then_check(self):
        for firmware, expected in (((0, 5, 1), ["save", "reboot"]), ((0, 5, 6), ["save"])):
            node, calls = board(firmware)
            wanted = s.settings(firmware, 2.0, "first", False)
            self.assertTrue(s.differences(node, wanted))
            s.write(node, s.identify(node, 24.0), wanted)
            self.assertEqual(calls, expected)
            self.assertEqual(s.differences(node, wanted), [])

    def test_thermistor_polynomial_matches_the_sensor(self):
        for celsius, b in itertools.product(range(0, 91, 5), (3950, 3984)):
            ohms = 10e3 * math.exp(b * (1 / (celsius + 273.15) - 1 / 298.15))
            x = 3300 / (3300 + ohms)
            found = sum(c * x**i for i, c in enumerate(s.THERMISTOR_POLYNOMIAL))
            self.assertAlmostEqual(found, celsius, delta=1.5)

    def test_broken_or_shorted_thermistor_is_refused(self):
        for firmware in ((0, 5, 1), (0, 5, 6)):
            for axis in s.AXES:
                node, _ = board(firmware)
                s.check_thermistors(node, firmware)
                parent, leaf = s.resolve(node, s.thermistor_path(axis, firmware) + ".temperature")
                for celsius in (s.THERMISTOR_POLYNOMIAL[0], sum(s.THERMISTOR_POLYNOMIAL), math.nan):
                    setattr(parent, leaf, celsius)
                    with self.assertRaises(s.Refused):
                        s.check_thermistors(node, firmware)

    def test_both_axes_get_the_same_limits_and_their_own_pins(self):
        for firmware in ((0, 5, 1), (0, 5, 6)):
            wanted = s.settings(firmware, 2.0, "final", True)
            different = {path.split(".", 1)[1] for path, value in wanted.items()
                         if path.startswith("axis0.") and wanted["axis1." + path[6:]] != value}
            self.assertTrue(all("node_id" in p or "gpio" in p or "bus_vi" in p or "vel_gain" in p
                                or "vel_integrator_gain" in p for p in different),
                            different)
            self.assertEqual(len([p for p in different if "node_id" in p or "gpio" in p]), 3)

    def test_speed_limit_lets_the_links_reach_the_trip_of_the_supervisor(self):
        for current, speed in s.STAGES.values():
            # The drive caps the torque at (limit - speed) * gain, even at rest.
            for loop in s.LOOPS["axes"]:
                self.assertGreater(speed * loop["vel_gain"], current * 8.27 / 360)
        self.assertGreater(s.STAGES["final"][1] * 2 * math.pi / 3.75, 16.0)

    def test_the_loops_of_the_drive_come_from_the_file_of_the_simulations(self):
        wanted = s.settings((0, 5, 6), 2.0, "final", True)
        for axis, loop in zip(s.AXES, s.LOOPS["axes"]):
            for name, value in loop.items():
                self.assertEqual(wanted[f"{axis}.controller.config.{name}"], value)

    def test_nothing_starts_a_motor(self):
        for firmware in ((0, 5, 1), (0, 5, 6)):
            for path, value in s.settings(firmware, 2.0, "final", True).items():
                self.assertNotIn("requested_state", path)
                if "startup" in path:
                    self.assertIs(value, False)


if __name__ == "__main__":
    unittest.main()
