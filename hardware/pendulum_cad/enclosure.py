"""The electronics box behind the motor: a bought steel box, its contents and the cables.

Places inside the box are (a, y, h): a is the distance behind the front wall, y is to
the right as seen from the front, and h is the height above the mounting plate.
Bought parts are drawn as their outer sizes, to check that everything fits.
"""

import math

import cadquery as cq

from .model import (BLACK, COPPER, GREEN, GREY, ORANGE, SILVER, STEEL, WHITE, YELLOW,
                    Part, box, cable, cable_tunnel, corner_screws, cyl, fixed_encoder_cable,
                    stations, zcyl)

RED, BLUE, BROWN = (0.8, 0.1, 0.1), (0.15, 0.3, 0.8), (0.45, 0.25, 0.12)
BOX, WOOD = (0.84, 0.85, 0.84), (0.8, 0.65, 0.45)
WALL_HOLE = 32.0  # for the rubber grommet behind the motor
STOP_A, STOP_Z = 230.0, 0.0  # stop button on the right-hand side wall
INLET_Y, INLET_H = -112.0, 45.0
NET_Y, NET_H = 100.0, 50.0
COVER = dict(a0=276.0, a1=376.0, y0=-164.5, y1=-56.0, h=82.0, t=2.4)


class Inside:
    """Turns places inside the box into the model's coordinates."""

    def __init__(self, p, s):
        self.front = s["wall_front"]
        self.wall = self.front - p.box_t
        self.bottom = -p.box_depth / 2
        self.plate = self.bottom + p.box_t + p.mount_plate_gap + p.mount_plate_t

    def at(self, a, y, h):
        return self.wall - a, y, self.plate + h

    def block(self, a0, a1, y0, y1, h0, h1):
        return box(self.wall - a1, self.wall - a0, y0, y1, self.plate + h0, self.plate + h1)

    def post(self, a, y, h0, h1, d):
        x, y, _ = self.at(a, y, 0)
        return zcyl(self.plate + h0, self.plate + h1, d, x=x, y=y)


# --- The box ---------------------------------------------------------------

def steel_box(p, s, i):
    half, x1 = p.box_size / 2, i.front
    x0, top = x1 - p.box_size, p.box_depth / 2 - p.door_t
    body = box(x0, x1, -half, half, i.bottom, top)
    body = body.cut(box(x0 + p.box_t, i.wall, p.box_t - half, half - p.box_t,
                        i.bottom + p.box_t, top))
    body = body.cut(cyl(i.wall, x1, WALL_HOLE))
    for y, z in corner_screws(p):
        body = body.cut(cyl(i.wall, x1, 4.5, y, z))
    # Stop button, and a rough opening for the mains inlet in the gland plate.
    x = i.wall - STOP_A
    body = body.cut(cq.Workplane("XZ", origin=(x, half + 1, STOP_Z)).circle(11.25).extrude(5))
    z = i.plate + INLET_H
    body = body.cut(box(x0, x0 + p.box_t, INLET_Y - 27, INLET_Y + 27, z - 18, z + 18))
    for y in (-37, 37):
        body = body.cut(cyl(x0, x0 + p.box_t, 4.5, INLET_Y + y, z))
    # Network socket: a closed steel box blocks the computer's wireless link.
    z = i.plate + NET_H
    body = body.cut(cyl(x0, x0 + p.box_t, 24, NET_Y, z))
    for side in (-1, 1):
        body = body.cut(cyl(x0, x0 + p.box_t, 3.2, NET_Y + 9.5 * side, z - 12 * side))
    return body


def drill_template(p, s):
    """Printed drill guide for the front wall: four 4.5 mm holes and the 32 mm hole's centre."""
    w = p.frame_half_w
    body = box(0, 4, -w, w, -w, w).cut(cyl(0, 4, 3))
    for y, z in corner_screws(p):
        body = body.cut(cyl(0, 4, 4.5, y, z))
    ring = cyl(0, 0.6, WALL_HOLE + 1).cut(cyl(0, 0.6, WALL_HOLE))
    return body.cut(ring)


def mains_cover(p, i):
    """Closed cap over the inlet's tabs and the supply's terminals (UL94 V-0 print)."""
    c, t = COVER, COVER["t"]
    body = i.block(c["a0"], c["a1"], c["y0"], c["y1"], 0, c["h"])
    body = body.cut(i.block(c["a0"] + t, c["a1"], c["y0"] + t, c["y1"] - t, 0, c["h"] - t))
    body = body.cut(i.block(c["a0"], c["a0"] + t, -160.4, -62.6, 0, 30.4))  # the supply
    # A strip closes the gap between the mounting plate and the box's rear wall.
    body = body.union(i.block(366, c["a1"], c["y0"], c["y1"], 0, t))
    # One close hole for each 24 V wire and for the earth wire.
    for a, h in ((300, 50), (308, 50), (316, 50), (324, 50), (332, 50)):
        x, _, z = i.at(a, 0, h)
        body = body.cut(cq.Workplane("XZ", origin=(x, c["y1"], z)).circle(2).extrude(t))
    for a in (330, 362):
        tab = i.block(a - 6, a + 6, c["y1"], c["y1"] + 12, 0, 3)
        body = body.union(tab.cut(i.post(a, c["y1"] + 6, 0, 3, 4.5)))
    return body


def tray(i, a0, a1, y0, y1, slots):
    """Printed base plate with slots, so a board of another size still fits."""
    body = i.block(a0, a1, y0, y1, 0, 4)
    for a, y in ((a0 + 5, y0 + 5), (a0 + 5, y1 - 5), (a1 - 5, y0 + 5), (a1 - 5, y1 - 5)):
        body = body.cut(i.post(a, y, 0, 4, 4.5))
    for b0, b1, y in slots:
        body = body.cut(i.block(b0, b1, y - 1.7, y + 1.7, 0, 4))
    return body


# --- Cables ----------------------------------------------------------------

def over(i, start, end, lane, first="a"):
    """Up from the start, across at height lane, and down to the end."""
    (a0, y0, h0), (a1, y1, h1) = start, end
    corner = (a1, y0, lane) if first == "a" else (a0, y1, lane)
    points = [(a0, y0, h0), (a0, y0, lane), corner, (a1, y1, lane), (a1, y1, h1)]
    clean = [points[0]]
    for q in points[1:]:
        if sum(abs(u - v) for u, v in zip(q, clean[-1])) > 0.01:
            clean.append(q)
    return [i.at(*q) for q in clean]


def cables(p, s, i):
    """Every fixed cable: (name, from, to, wire, points, diameter, colour)."""
    runs = []

    def run(name, start, end, wire, points, d, color):
        runs.append((name, start, end, wire, points, d, color))

    # Behind the encoder each cable bends in its own plane.
    behind = s["wall_front"] + 4.5
    motor = "motor's own wire, cut to length"
    for k in range(3):
        y0, y, z = (-3.5, 0, 3.5)[k], (-8, -4.7, -1.4)[k], 6.5
        x = s["motor_rear"] + 2.2
        a, yo, _ = 62 + 6 * k, -14, 0
        lane = 78 + 3.5 * k
        points = [(x, y0, 14.5), (x, y0, 22.7), (behind, y0, 22.7), (behind, y, z),
                  i.at(8 + 4 * k, y, z - i.plate), i.at(8 + 4 * k, y, lane),
                  i.at(a, y, lane), i.at(a, yo, lane), i.at(a, yo, 39)]
        run(f"motor_{'ABC'[k]}", "Motor", "ODrive M0", motor, points, 2.6, BLACK)
    x = s["board_front"] + 1.55
    run("shoulder_encoder", "Shoulder encoder, SPI pads", "Board B, socket",
        "6 x 30 AWG silicone in a 3 mm copper braid",
        [(x, 1, 11.5), (x, 1, 15), (behind + 4.5, 1, 15), (behind + 4.5, 6.5, 2),
         i.at(20, 6.5, 2 - i.plate), i.at(20, 32, 2 - i.plate), i.at(20, 32, 16)],
        3.0, GREY)
    y, z = cable_tunnel(p)
    run("elbow_encoder", "Cable drum", "Board A, socket", "6 x 30 AWG silicone",
        fixed_encoder_cable(p, s)[:2] + [(behind + 10, y, z), (behind + 10, 3, -8),
         i.at(10, 3, -8 - i.plate), i.at(10, 125, -8 - i.plate), i.at(150, 125, -8 - i.plate),
         i.at(150, 125, 16)], p.cable_d, YELLOW)
    run("thermistor", "Motor base", "Board B", "2 x 0.14 mm2",
        [(s["motor_rear"] + 2, 6, 14), (s["motor_rear"] + 2, 6, 23), (behind + 7.5, 6, 23),
         (behind + 7.5, 8, 6), i.at(28, 8, 6 - i.plate), i.at(28, 40, 6 - i.plate),
         i.at(28, 40, 16)], 1.6, WHITE)

    mains = "1.0 mm2, mains rated"
    for name, y, term, color in (("mains_L", -122, -154, BROWN), ("mains_N", -112, -146, BLUE),
                                 ("mains_earth", -102, -138, GREEN)):
        run(name, "Mains inlet", "24 V supply", mains,
            [i.at(332, y, 45), i.at(312 - (y + 122) * 0.5, y, 45),
             i.at(312 - (y + 122) * 0.5, term, 45), i.at(312 - (y + 122) * 0.5, term, 12),
             i.at(296, term, 12)], 2.6, color)
    power = "1.5 mm2"

    run("supply_plus", "24 V supply, +V", "Fuse F1", power,
        [i.at(296, -78, 12), i.at(300, -78, 12), i.at(300, -78, 50), i.at(300, 30, 50),
         i.at(257, 30, 50), i.at(257, 30, 13), i.at(257, 16, 13)], 3, RED)
    run("supply_minus", "24 V supply, -V", "ODrive, minus", power,
        [i.at(296, -94, 12), i.at(308, -94, 12), i.at(308, -94, 50), i.at(308, -52, 50),
         i.at(308, -52, 23), i.at(124.5, -52, 23), i.at(124.5, -134, 23), i.at(124.5, -134, 45),
         i.at(62, -134, 45), i.at(62, -134, 39)], 3, BLACK)
    run("supply_plus_2", "24 V supply, +V", "Fuse F2", power,
        [i.at(296, -70, 12), i.at(324, -70, 12), i.at(324, -70, 50), i.at(324, -40, 50),
         i.at(324, -40, 13), i.at(292, -46, 13), i.at(292, -41, 13)], 3, RED)
    run("converter_minus", "24 V supply, -V", "5 V converter", power,
        [i.at(296, -86, 12), i.at(332, -86, 12), i.at(332, -86, 50), i.at(332, -48, 50),
         i.at(332, -48, 78), i.at(225, -48, 78), i.at(225, -8, 78), i.at(225, -8, 63)],
        3, BLACK)
    run("fuse_to_contactor", "Fuse F1", "Contactor", power,
        [i.at(257, -47.5, 13), i.at(257, -47.5, 74), i.at(214, -47.5, 74),
         i.at(214, -31, 74), i.at(214, -31, 69)], 3, RED)
    run("contactor_to_inrush", "Contactor", "Resistor 1 ohm", power,
        over(i, (158, -36, 69), (309, 70, 10), 84), 3, RED)
    run("inrush_to_drive", "Resistor 1 ohm", "ODrive, plus", power,
        [i.at(309, 152, 10), i.at(309, 152, 18), i.at(329, 152, 18), i.at(329, 44, 18),
         i.at(123, 44, 18), i.at(123, -146, 18), i.at(123, -146, 45), i.at(74, -146, 45),
         i.at(74, -146, 39)], 3, RED)
    run("brake", "ODrive AUX", "Resistor 2 ohm", "2 x 1.5 mm2",
        [i.at(84, -120, 39), i.at(84, -120, 45), i.at(129.5, -120, 45), i.at(129.5, -120, 12),
         i.at(129.5, 50, 12), i.at(349, 50, 12), i.at(349, 72, 12)], 5, BROWN)
    run("converter_feed", "Fuse F2", "5 V converter", power,
        over(i, (292, 20, 13), (225, 8, 63), 68), 3, RED)
    run("pi_supply", "5 V converter", "Raspberry Pi, 5 V", "2 x 0.75 mm2",
        over(i, (145, 0, 63), (108, 70, 45), 71), 4, RED)
    run("can", "ODrive J3", "CAN board", "twisted pair",
        over(i, (52, -40, 39), (60, 70, 63), 67.5, "y"), 3, YELLOW)
    run("elbow_to_pi", "Board A", "Raspberry Pi, SPI", "6 x 0.14 mm2",
        over(i, (142, 110, 16), (112, 110, 45), 52), 2.4, YELLOW)
    run("shoulder_to_drive", "Board B", "ODrive J3", "Lapp 0034306",
        over(i, (62, 32, 16), (48, -30, 39), 60), 4.9, GREY)
    run("shoulder_to_drive_2", "Board B", "ODrive J3", "Lapp 0034306",
        over(i, (62, 25, 16), (54, -30, 39), 60), 4.9, GREY)
    run("stop_button", "Stop button", "Contactor, Pi and ODrive", "Lapp 0034306",
        [i.at(230, 104.5, 72), i.at(230, 98, 72), i.at(230, 98, 90), i.at(196, 98, 90),
         i.at(196, -31, 90), i.at(196, -31, 69)], 4.9, GREY)
    run("network", "Raspberry Pi, network", "Network socket, rear wall", "Cat 5e patch cable, unshielded",
        [i.at(70, 147, 20), i.at(70, 172, 20), i.at(270, 172, 20), i.at(270, 172, NET_H),
         i.at(270, NET_Y, NET_H), i.at(347, NET_Y, NET_H)], 5.5, BLUE)
    run("earth_box", "24 V supply, earth", "Earth stud of the box and resistor plate", mains,
        [i.at(296, -134, 6), i.at(316, -134, 6), i.at(316, -130, 50), i.at(316, -45, 50),
         i.at(316, 55, 50), i.at(316, 63.5, 50), i.at(316, 63.5, 3)], 2.6, GREEN)
    return runs


def path_length(points):
    return sum(sum((u - v) ** 2 for u, v in zip(a, b)) ** 0.5 for a, b in zip(points, points[1:]))


def cable_table(p, parts):
    """Every cable with its route's length and the length to cut."""
    s = stations(p)
    i = Inside(p, s)
    named = {q.name: q.solid.val().Volume() for q in parts if "cable" in q.name}
    rows = [(name, a, b, wire, path_length(points))
            for name, a, b, wire, points, _, _ in cables(p, s, i)]
    wire = "6 x 30 AWG silicone"
    rows += [("spiral", "Cable drum", "Breakaway plug", wire + ", side by side",
              named["cable_spiral"] / (p.ribbon_w * p.ribbon_t)),
             ("upper_link", "Breakaway plug", "Elbow encoder, SPI pads", wire,
              named["upper_cable"] / (math.pi * p.cable_d**2 / 4))]
    lines = ["| Cable | From | To | Wire | Route (mm) | Cut (mm) |", "|---|---|---|---|---|---|"]
    for name, a, b, wire, length in rows:
        # A tenth more for the bends, and 80 mm to strip and to reach the terminals.
        cut = math.ceil((1.1 * length + 80) / 10) * 10
        lines.append(f"| {name} | {a} | {b} | {wire} | {length:.0f} | {cut} |")
    return "\n".join(lines) + "\n"


# --- Everything ------------------------------------------------------------

def enclosure_parts(p, s):
    i, parts = Inside(p, s), []
    steel, alu, plastic, v0 = p.density_steel, p.density_aluminium, p.density_petg, p.density_petg

    def add(name, solid, density, made, color, mass_g=None):
        parts.append(Part(name, solid, density, "base", made, color, mass_g))

    half, x0 = p.box_size / 2, i.front - p.box_size
    add("steel_box", steel_box(p, s, i), steel, "buy", BOX)
    door = box(x0, i.front, -half, half, p.box_depth / 2 - p.door_t, p.box_depth / 2)
    add("box_door", door, steel, "buy", BOX)
    plate = i.block(12, 12 + p.mount_plate_l, -p.mount_plate_w / 2, p.mount_plate_w / 2,
                    -p.mount_plate_t, 0)
    add("mounting_plate", plate, steel, "buy", SILVER)
    board_t = p.baseboard_t
    add("baseboard", box(x0 - 60, i.front, -half - 60, half + 60, i.bottom - board_t, i.bottom),
        600, "cut", WOOD)
    grommet = cyl(i.wall - 2, i.front + 2, 38).cut(cyl(i.wall - 2, i.front + 2, 25))
    grommet = grommet.cut(cyl(i.wall, i.front, 40).cut(cyl(i.wall, i.front, 31.8)))
    add("wall_grommet", grommet, 1300, "buy", BLACK)
    for k, (y, z) in enumerate(corner_screws(p)):
        screw = cyl(i.wall - 1, i.wall + 39, 4, y, z).union(cyl(i.wall - 5, i.wall - 1, 7, y, z))
        washer = cyl(i.wall - 1, i.wall, 9, y, z).cut(cyl(i.wall - 1, i.wall, 4.3, y, z))
        add(f"wall_screw_{k}", screw, steel, "buy", STEEL)
        add(f"wall_washer_{k}", washer, steel, "buy", STEEL)

    # Mains side
    add("supply_24v", i.block(135, 294, -160, -63, 0, 30), 1000, "buy", SILVER, 480)
    add("mains_cover", mains_cover(p, i), v0, "print", ORANGE)
    z = i.plate + INLET_H
    panel = box(x0 - 2, x0, INLET_Y - 45, INLET_Y + 45, z - 30, z + 30)
    panel = panel.cut(box(x0 - 2, x0, INLET_Y - 23.55, INLET_Y + 23.55, z - 14.05, z + 14.05))
    for y in (-37, 37):
        panel = panel.cut(cyl(x0 - 2, x0, 4.5, INLET_Y + y, z))
    add("inlet_panel", panel, alu, "cut", SILVER)
    inlet = box(x0 - 2, x0 + 45, INLET_Y - 23, INLET_Y + 23, z - 13.5, z + 13.5).union(
        box(x0 - 6, x0 - 2, INLET_Y - 28, INLET_Y + 28, z - 16, z + 16))
    add("mains_inlet", inlet, 1300, "buy", BLACK)

    z = i.plate + NET_H
    socket = box(x0 - 2, x0, NET_Y - 13, NET_Y + 13, z - 15.5, z + 15.5)
    add("network_socket", socket.union(cyl(x0, x0 + 30, 23.6, NET_Y, z)), 1500, "buy", BLACK)

    # Drive, computer and small boards
    slots = [(35, 110, y) for y in (-150, -130, -30, -10)]
    add("drive_tray", tray(i, 25, 120, -160, 0, slots), plastic, "print", GREY)
    drive = i.block(45, 95, -150, -10, 10, 11.6)
    drive = drive.union(i.block(48, 92, -146, -14, 11.6, 38))
    add("motor_drive", drive, 900, "buy", BLUE)
    for k, (a, y) in enumerate(((49, -130), (91, -130), (49, -30), (91, -30))):
        add(f"drive_post_{k}", i.post(a, y, 4, 10, 6), plastic, "buy", WHITE)
    add("pi_tray", tray(i, 20, 120, 55, 155, [(30, 110, 65.5), (30, 110, 123.5)]), plastic,
        "print", GREY)
    add("raspberry_pi", i.block(42, 98, 62, 147, 10, 27), 900, "buy", GREEN)
    add("terminal_board", i.block(25, 115, 60, 150, 30, 44), 900, "buy", GREEN)
    add("can_board", i.block(42, 98, 62, 127, 48, 62), 900, "buy", BLUE)
    for k, (a, y) in enumerate(((45.5, 65.5), (94.5, 65.5), (45.5, 123.5), (94.5, 123.5))):
        add(f"pi_post_{k}", i.post(a, y, 4, 10, 5), plastic, "buy", WHITE)
    add("board_a", i.block(135, 165, 100, 150, 3, 15), 900, "buy", GREEN)
    add("board_b", i.block(22, 72, 17, 47, 3, 15), 900, "buy", GREEN)

    # Power parts
    add("din_rail", i.block(167.5, 202.5, -48, 52, 0, 7.5), 1500, "buy", SILVER)
    add("contactor", i.block(155, 216, -40, -22.5, 7.5, 68.3), 900, "buy", WHITE)
    add("converter_5v", i.block(140, 230, -15, 20, 7.5, 62), 700, "buy", WHITE)
    add("resistor_plate", i.block(286, 372, 59, 159, 0, 2), alu, "cut", SILVER)
    for name, a in (("inrush_resistor", 309), ("brake_resistor", 349)):
        body = i.block(a - 14, a + 14, 86, 136, 2, 16.8)
        body = body.union(i.block(a - 2, a + 2, 74.5, 147, 8, 12))
        add(name, body, alu, "buy", COPPER)
    add("fuse_f1", i.block(245, 270, -45, 15, 1, 26), 1200, "buy", BLACK)
    add("fuse_f2", i.block(280, 305, -40, 18, 1, 26), 1200, "buy", BLACK)

    # Stop button
    x = i.wall - STOP_A
    inner = box(x - 22, x + 22, half - 82, half - p.box_t, STOP_Z - 22, STOP_Z + 22)
    inner = inner.union(cq.Workplane("XZ", origin=(x, half, STOP_Z)).circle(11).extrude(2))
    head = cq.Workplane("XZ", origin=(x, half + 32, STOP_Z)).circle(20).extrude(32)
    add("stop_button", inner.union(head), 1300, "buy", RED)

    for name, _, _, _, points, d, color in cables(p, s, i):
        add(f"cable_{name}", cable(points, d), p.density_cable, "buy", color)
    return parts
