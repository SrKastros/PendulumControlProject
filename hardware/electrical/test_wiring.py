"""Checks the wire list against the pin tables, the software settings and the parts list.

    python3 -m unittest discover -s hardware/electrical
"""
import csv
import json
import pathlib
import re
import sys
import unittest

HERE = pathlib.Path(__file__).parent
sys.path.insert(0, str(HERE / "../odrive"))
import setup_odrive  # noqa: E402

# Raspberry Pi header, only the pins that are used here.
PI = {4: "5V", 6: "GND", 37: "GPIO26", 39: "GND"}
# Header pins that the CAN board drives or listens to in its default setting (SPI0, CE0, GPIO25) and
# its RS485 half (UART, GPIO4). The board itself takes power from pins 1, 2, 6 and others.
CAN_HAT_PINS = {19, 21, 23, 24, 22, 8, 10, 7}
# ODrive J3, from the Makerbase 3.6 schematic.
J3 = {1: "3V3", 2: "GND", 3: "CAN_L", 4: "CAN_H", 5: "GND", 6: "AVCC", 7: "AGND", 8: "SCK",
      9: "MISO", 12: "GPIO2", 13: "GPIO3", 14: "GPIO4", 15: "GPIO5"}
SIGNALS = {  # What the signal column must meet at a Pi or J3 pin.
    "5 V": {"5V"}, "3.3 V": {"3V3"}, "0 V": {"GND"}, "shield": {"GND"}, "clock": {"SCK"},
    "data out": {"MISO"}, "chip select 1": {"GPIO4"}, "chip select 2": {"GPIO5"},
    "stop to Pi": {"GPIO26"}, "temperature 1": {"GPIO3"}, "temperature 2": {"GPIO2"},
    "3.3 V analog": {"AVCC"}, "CAN high": {"CAN_H"}, "CAN low": {"CAN_L"},
    "3.3 kohm to analog ground": {"GPIO3", "GPIO2", "AGND"}}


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

    def reach(self, start, without=()):
        """Terminals joined to one, through wires and through closed contacts and passive parts."""
        inner = [("RELAY:30", "RELAY:87"), ("FUSE:in", "FUSE:out"), ("NTC:1", "NTC:2"),
                 ("STOP:11", "STOP:12"), ("CUTOUT:1", "CUTOUT:2")]
        links = [(w["from"], w["to"]) for w in self.wires if w["id"] != "S5"]
        links += [pair for pair in inner if pair not in without]
        found, todo = {start}, [start]
        while todo:
            here = todo.pop()
            for a, b in links:
                for near, far in ((a, b), (b, a)):
                    if near == here and far not in found:
                        found.add(far)
                        todo.append(far)
        return found

    def test_each_wire_has_its_own_id(self):
        ids = [wire["id"] for wire in self.wires]
        self.assertEqual(len(ids), len(set(ids)))

    def test_header_pins_carry_the_right_signal(self):
        for block, table in (("PI", PI), ("J3", J3)):
            for pin, signal in self.ends(block):
                self.assertIn(table[pin], SIGNALS[signal], f"{block} pin {pin}")

    def test_no_pin_is_shared_with_the_can_board(self):
        self.assertFalse({pin for pin, _ in self.ends("PI")} & CAN_HAT_PINS)

    def test_plus_and_minus_never_meet(self):
        plus = self.reach("JACK:+")
        self.assertIn("ODRIVE:DC+", plus)
        self.assertIn("CONVERTER:in+", plus)
        self.assertNotIn("JACK:-", plus)
        self.assertTrue({"ODRIVE:DC-", "CONVERTER:in-", "RELAY:85"} <= self.reach("JACK:-"))
        self.assertNotIn("PI:4", plus)

    def test_everything_on_24_v_is_behind_the_fuse(self):
        self.assertEqual(self.reach("JACK:+", without=[("FUSE:in", "FUSE:out")]),
                         {"JACK:+", "FUSE:in"})

    def test_stop_button_and_hot_resistor_each_cut_the_relay_coil(self):
        for contact in (("STOP:11", "STOP:12"), ("CUTOUT:1", "CUTOUT:2")):
            self.assertNotIn("RELAY:86", self.reach("JACK:+", without=[contact]))
        self.assertNotIn("ODRIVE:DC+", self.reach("JACK:+", without=[("RELAY:30", "RELAY:87")]))

    def test_the_pi_keeps_its_supply_when_the_relay_opens(self):
        self.assertIn("CONVERTER:in+", self.reach("JACK:+", without=[("RELAY:30", "RELAY:87")]))

    def test_welded_contact_survives_both_coil_trips(self):
        # A closed 30-87 is forced in this counterexample even after de-energising the coil.
        for opened in (("STOP:11", "STOP:12"), ("CUTOUT:1", "CUTOUT:2")):
            powered = self.reach("JACK:+", without=[opened])
            self.assertNotIn("RELAY:86", powered)
            self.assertIn("ODRIVE:DC+", powered)

    def test_each_motor_uses_its_own_drive_output_and_encoder(self):
        paths = {(wire["from"], wire["to"], wire["cable"]) for wire in self.wires}
        for number in (1, 2):
            for pin, phase in enumerate("ABC", 1):
                self.assertIn((f"MOTOR{number}:{pin}", f"ODRIVE:M{number - 1}{phase}",
                               f"W{number}"), paths)
            self.assertIn((f"ENC{number}:CS", f"J3:{13 + number}", f"W{number + 2}"), paths)

    def test_service_loops_and_both_guides(self):
        totals = {}
        for row in rows("cables.csv"):
            key = row["id"]
            extra = 100 if key in ("W1", "W2", "W3", "W4", "W10", "W11") else 0
            totals[key] = int(row["total_mm"])
            self.assertEqual(int(row["service_mm"]), extra, key)
            self.assertEqual(totals[key], int(row["cut_mm"]) + extra, key)
        for guide in ("wiring.md", "es/construir.md"):
            text = (HERE / "../../docs" / guide).read_text(encoding="utf-8")
            table = re.findall(r"^\| (W\w+) \|.*\| (\d+) mm \|$", text, re.MULTILINE)
            self.assertEqual({name: int(length) for name, length in table}, totals, guide)
        item = next(part for part in rows("../parts.csv") if part["model"] == "W1/W2")
        stock = re.search(r"(\d+(?:\.\d+)?) m,", item["exact type"])
        self.assertIsNotNone(stock)
        self.assertGreaterEqual(1000 * float(stock[1]), 3 * (totals["W1"] + totals["W2"]))

    def test_software_uses_the_same_pins(self):
        config = json.loads((HERE / "../../config/drive.json").read_text(encoding="utf-8"))
        self.assertEqual(f"GPIO{config['stop_button']['gpio_line']}", PI[37])
        self.assertFalse(config["stop_button"]["normally_closed"])  # Contact 13-14 is normally open.
        self.assertEqual([a["node"] for a in setup_odrive.AXES.values()],
                         config["odrive"]["node_ids"])
        for number, axis in enumerate(setup_odrive.AXES.values(), 1):
            for what, key in (("chip select", "chip_select"), ("temperature", "thermistor")):
                pins = {pin for pin, signal in self.ends("J3") if signal == f"{what} {number}"}
                self.assertEqual({J3[pin] for pin in pins}, {f"GPIO{axis[key]}"})

    def test_cable_names_match_the_3d_model(self):
        drawn = {cable["id"] for cable in rows("cables.csv")}
        self.assertEqual({wire["cable"] for wire in self.wires if wire["cable"]}, drawn)

    def test_blocks_in_the_wire_list_are_in_the_parts_list(self):
        parts = {ref for part in rows("../parts.csv") for ref in part["ref"].split("/")}
        for wire in self.wires:
            for end in (wire["from"], wire["to"]):
                block = end.split(":")[0]
                if not (block == "J3" or block.startswith("W")):  # The drive's connector; a cable.
                    self.assertIn(block, parts)


if __name__ == "__main__":
    unittest.main()
