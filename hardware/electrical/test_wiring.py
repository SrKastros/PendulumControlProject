"""Checks the wire list against the pin tables, the software settings and the parts list.

    python3 -m unittest discover -s hardware/electrical
"""
import csv
import json
import pathlib
import re
import unittest

HERE = pathlib.Path(__file__).parent
CABLES = HERE / "../generated/cables.md"  # Lengths, generated from the 3D model.

# Raspberry Pi header, only the pins that are used here.
PI = {2: "5V", 4: "5V", 6: "GND", 14: "GND", 17: "3V3", 19: "SPI0_MOSI", 20: "GND",
      21: "SPI0_MISO", 23: "SPI0_SCLK", 24: "SPI0_CE0", 37: "GPIO26", 39: "GND"}
# Header pins that the CAN board drives or listens to: SPI1, its three chip selects, two interrupts.
CAN_HAT_PINS = {35, 38, 40, 12, 11, 36, 15, 33}
# ODrive J3, from the Makerbase 3.6 schematic.
J3 = {1: "3V3", 2: "GND", 3: "CAN_H", 4: "CAN_L", 5: "GND", 6: "AVCC", 7: "AGND", 8: "SCK",
      9: "MISO", 10: "MOSI", 13: "GPIO3", 14: "GPIO4", 16: "GPIO6", 19: "GND", 20: "GND"}
SIGNALS = {  # What the signal column must meet at a Pi or J3 pin.
    "5 V": {"5V"}, "3.3 V": {"3V3"}, "0 V Pi": {"GND"}, "0 V drive": {"GND"},
    "CAN ground": {"GND"}, "clock": {"SPI0_SCLK", "SCK"}, "data in": {"SPI0_MOSI", "MOSI"},
    "data out": {"SPI0_MISO", "MISO"}, "chip select": {"SPI0_CE0", "GPIO4"},
    "stop to Pi": {"GPIO26"}, "pull-up": {"GPIO26"}, "stop to drive": {"GPIO6"},
    "motor temperature": {"GPIO3"}, "3.3 V analog": {"AVCC"}, "analog ground": {"AGND"},
    "CAN high": {"CAN_H"}, "CAN low": {"CAN_L"}}


def rows(name):
    with open(HERE / name, newline="", encoding="utf-8") as file:
        return list(csv.DictReader(file))


class WiringTest(unittest.TestCase):
    def setUp(self):
        self.wires = rows("wires.csv")

    def ends(self, block):
        """Yields (pin number, signal) for each wire end on a numbered header."""
        for wire in self.wires:
            for end in (wire["from"], wire["to"]):
                if end.startswith(block + ":"):
                    yield int(end.split(":")[1]), wire["signal"]

    def test_each_wire_has_its_own_id(self):
        ids = [wire["id"] for wire in self.wires]
        self.assertEqual(len(ids), len(set(ids)))

    def test_header_pins_carry_the_right_signal(self):
        for block, table in (("PI", PI), ("J3", J3)):
            for pin, signal in self.ends(block):
                self.assertIn(table[pin], SIGNALS[signal], f"{block} pin {pin}")

    def test_no_pin_is_shared_with_the_can_board(self):
        self.assertFalse({pin for pin, _ in self.ends("PI")} & CAN_HAT_PINS)

    def test_terminals_are_not_overfilled(self):
        shared = {"W1": 3, "W2": 5, "W3": 3, "PSU:FG": 2, "STUD": 4, "U5:+Vo": 2, "U5:-Vo": 2, "PI:37": 2}
        used = {}
        for wire in self.wires:
            for end in (wire["from"], wire["to"]):
                used[end] = used.get(end, 0) + 1
        for end, count in used.items():
            on_own_board = end.split(":")[0] in ("A", "B", "SHOULDER")
            if not on_own_board:
                self.assertLessEqual(count, shared.get(end, 1), end)

    def test_the_two_grounds_never_meet(self):
        """The Pi and the drive are isolated from each other; only the CAN board sees both."""
        parent = {}

        def find(node):
            while parent.setdefault(node, node) != node:
                node = parent[node]
            return node

        for wire in self.wires:
            parent[find(wire["from"])] = find(wire["to"])
        self.assertNotEqual(find("PI:39"), find("ODRIVE:DC-"))
        self.assertNotEqual(find("PI:39"), find("J3:5"))
        self.assertNotEqual(find("PSU:FG"), find("PSU:-V"))

    def test_stop_button_opens_three_separate_circuits(self):
        contacts = {wire["to"] for wire in self.wires} | {wire["from"] for wire in self.wires}
        self.assertEqual({c for c in contacts if c.startswith("STOP:")},
                         {f"STOP:{n}{side}" for n in (1, 2, 3) for side in "ab"})

    def test_software_uses_the_same_pins(self):
        config = json.loads((HERE / "../../config/drive.json").read_text(encoding="utf-8"))
        self.assertEqual(f"GPIO{config['stop_button']['gpio_line']}", PI[37])
        self.assertEqual(config["elbow_encoder"]["spi_device"], "/dev/spidev0.0")
        setup = (HERE / "../odrive/setup_odrive.py").read_text(encoding="utf-8")
        for setting, pin in (("abs_spi_cs_gpio_pin", 14), ("min_endstop.config.gpio_num", 16),
                             (r"thermistor\}\.config\.gpio_pin", 13)):
            number = re.search(setting + r'": (\d+)', setup).group(1)
            self.assertEqual(f"GPIO{number}", J3[pin])

    @unittest.skipUnless(CABLES.exists(), "the 3D model has no cable list")
    def test_cable_names_match_the_3d_model(self):
        table = CABLES.read_text(encoding="utf-8")
        drawn = set(re.findall(r"^\| ([\w]+) \|", table, re.MULTILINE)) - {"Cable"}
        named = {name for wire in self.wires for name in wire["cable"].split(" + ") if name}
        self.assertEqual(named, drawn - {"network"})  # The network cable is a finished patch cable.

    def test_blocks_in_the_wire_list_are_in_the_parts_list(self):
        parts = {ref for part in rows("parts.csv") for ref in part["ref"].split("/")}
        own = {"ODRIVE", "J3", "MOTOR", "ELBOW", "SHOULDER",  # Parts that the owner already has.
               "PANEL", "DOOR"}  # Metal parts of the box, listed with the 3D model.
        for wire in self.wires:
            for end in (wire["from"], wire["to"]):
                self.assertIn(end.split(":")[0], parts | own)


if __name__ == "__main__":
    unittest.main()
