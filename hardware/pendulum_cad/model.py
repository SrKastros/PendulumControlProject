"""Build every part of the pendulum in its assembled position.

Frame, in mm: the origin is on the motor axis at the front face of the frame.
X points out of the front, along the axis. Y is to the right as seen from the
front. Z is up. The arm is drawn hanging down, at angle zero, and a positive
angle is a right-handed rotation about X: counter-clockwise from the front.
"""

from dataclasses import dataclass

import cadquery as cq

M3_CLEAR, M4_CLEAR = 3.4, 4.3
M3_INSERT = 4.2  # hole for a heat-set insert
HOLDER_NUT = (5.5, 8.1)  # radial slot for the magnet holder's captive nuts
COLLAR_FLAT = 7.5  # half distance between the collar's flats, where its bolt bears


@dataclass
class Part:
    name: str
    solid: cq.Workplane
    density: float  # kg/m^3
    moving: bool
    made: str  # "print", "cut" or "buy"
    color: tuple = (0.7, 0.7, 0.7)
    mass_g: float | None = None  # published mass, where it replaces the density


def cyl(x0, x1, d, y=0.0, z=0.0):
    """Cylinder of diameter d along X, from x0 to x1."""
    return cq.Workplane("YZ", origin=(x0, y, z)).circle(d / 2).extrude(x1 - x0)


def zcyl(z0, z1, d, x=0.0, y=0.0):
    """Cylinder of diameter d along Z, from z0 to z1."""
    return cq.Workplane("XY", origin=(x, y, z0)).circle(d / 2).extrude(z1 - z0)


def ycyl(y0, y1, d, x=0.0, z=0.0):
    """Cylinder of diameter d along Y, from y0 to y1."""
    return zcyl(y0, y1, d).rotate((0, 0, 0), (1, 0, 0), -90).translate((x, 0, z))


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(
        x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def hexagon(x0, x1, flats, y=0.0, z=0.0):
    return (cq.Workplane("YZ", origin=(x0, y, z))
            .polygon(6, flats / 0.8660254).extrude(x1 - x0))


def stations(p):
    """Positions along X that several parts share."""
    s = {}
    s["motor_front"] = -p.front_plate_t
    s["motor_rear"] = s["motor_front"] - p.motor_length
    s["front_shaft_end"] = s["motor_front"] + p.motor_front_shaft_l
    s["coupling_back"] = s["front_shaft_end"] - p.coupling_length
    s["carrier_front"] = s["front_shaft_end"] + p.carrier_t
    s["arm"] = s["front_shaft_end"] + p.carrier_t / 2
    s["rear_shaft_end"] = s["motor_rear"] - p.motor_rear_shaft_l
    s["magnet_face"] = s["rear_shaft_end"] - p.magnet_web - p.magnet_t
    s["chip_face"] = s["magnet_face"] - p.encoder_air_gap
    s["board_front"] = s["chip_face"] - p.encoder_chip_h
    s["board_back"] = s["board_front"] - p.encoder_board_t
    # The magnet ends just inside the encoder plate's pocket.
    s["frame_rear"] = s["magnet_face"] + 0.5
    s["plate_rear"] = s["frame_rear"] - p.encoder_plate_t
    return s


def frame(p, s):
    """One-piece guard and foot. It prints on its front face, without support."""
    w, rear = p.frame_half_w, s["frame_rear"]
    bore = p.motor_diameter + 2 * p.motor_clearance
    body = box(rear, 0, -w, w, -p.axis_height, w)
    foot = box(rear, 0, -p.foot_half_w, p.foot_half_w,
               -p.axis_height, -p.axis_height + p.foot_t)
    body = body.union(foot).cut(cyl(rear, s["motor_front"], bore))
    body = body.cut(cyl(s["motor_front"], 0, 14))
    # Radial slots take any four-hole motor pattern inside the slot range.
    mean = (p.motor_bolt_circle_min + p.motor_bolt_circle_max) / 4
    length = (p.motor_bolt_circle_max - p.motor_bolt_circle_min) / 2 + M4_CLEAR
    for angle in (45, 135, 225, 315):
        slot = (cq.Workplane("YZ", origin=(s["motor_front"], 0, 0))
                .center(mean, 0).slot2D(length, M4_CLEAR).extrude(p.front_plate_t)
                .rotate((0, 0, 0), (1, 0, 0), angle))
        body = body.cut(slot)
    # Way out for the motor leads, then narrow vents that keep fingers out.
    body = body.cut(box(s["motor_front"] - 14, s["motor_front"], -9, 9, 0, w))
    for i in range(4):
        x = s["motor_front"] - 26 - 10 * i
        body = body.cut(box(x - 4, x, -14, 14, 0, w))
    # Sight slot over the magnet holder's alignment mark and the bare shaft.
    body = body.cut(box(s["rear_shaft_end"] + 1, s["motor_rear"] + 0.5, -2.5, 2.5, 0, w))
    for y, z in corner_screws(p):
        body = body.cut(cyl(rear, rear + 10, M3_INSERT, y, z))
    for x in (-20, rear + 20):
        for y in (-(p.foot_half_w - 14), p.foot_half_w - 14):
            body = body.cut(zcyl(-p.axis_height, 0, 5.5, x, y))
    return body


def corner_screws(p):
    c = p.frame_half_w - 5.5
    return [(sy * c, sz * c) for sy in (-1, 1) for sz in (-1, 1)]


def encoder_holes(p):
    y = p.encoder_board_l / 2 - p.encoder_hole_inset
    z = p.encoder_board_w / 2 - p.encoder_hole_inset
    return [(sy * y, sz * z) for sy in (-1, 1) for sz in (-1, 1)]


def encoder_plate(p, s):
    """Rear cover that holds the AS5048A board square to the magnet."""
    w, front, rear = p.frame_half_w, s["frame_rear"], s["plate_rear"]
    fit = 0.2  # each side of the board
    l, h = p.encoder_board_l / 2 + fit, p.encoder_board_w / 2 + fit
    body = box(rear, front, -w, w, -p.axis_height + p.foot_t + 0.5, w)
    body = body.cut(box(s["board_back"], front, -l, l, -h, h))
    body = body.cut(box(rear, front, -l + 3, l - 3, -5, 5))  # header and wires
    for y, z in encoder_holes(p):
        angle = 45 if y * z > 0 else -45
        slot = (cq.Workplane("YZ", origin=(rear, y, z))
                .transformed(rotate=(0, 0, angle)).slot2D(4.0, 2.7)
                .extrude(s["board_back"] - rear))
        body = body.cut(slot)
    # Oversize holes: slide the plate up to 0.8 mm to centre the chip.
    for y, z in corner_screws(p):
        body = body.cut(cyl(rear, front, 4.6, y, z))
    return body


def magnet_holder(p, s):
    back, end = s["magnet_face"], s["motor_rear"] - 2
    body = cyl(back, end, p.holder_od)
    body = body.cut(cyl(s["rear_shaft_end"], end, p.motor_shaft_d + 0.05))
    body = body.cut(cyl(back, back + p.magnet_t, p.magnet_d + 0.1))
    # Two opposed bosses, each with a captive M3 nut, let set screws lock the
    # holder to the shaft. The nuts slide in from the motor side.
    x, shaft_end = holder_screw_x(p, s), s["rear_shaft_end"]
    for side in (-1, 1):
        def across(y0, y1):
            return sorted((side * y0, side * y1))
        boss = box(shaft_end, end, *across(p.holder_od / 2 - 1, 10.5), -5, 5)
        body = body.union(boss)
        body = body.cut(box(x - 3.3, end, *across(*HOLDER_NUT), -2.85, 2.85))
        body = body.cut(ycyl(*across(3, 11), M3_CLEAR, x))
    # Alignment mark: paint a line along this groove and on to the bare shaft.
    return body.cut(box(back, end, -0.5, 0.5, p.holder_od / 2 - 0.6, p.holder_od))


def holder_screw_x(p, s):
    return s["motor_rear"] - 7


def coupling(p, s):
    back, end = s["coupling_back"], s["front_shaft_end"]
    body = cyl(back, end, p.coupling_boss_od)
    body = body.union(cyl(end - p.coupling_flange_t, end, p.coupling_flange_od))
    body = body.cut(cyl(back, end, p.motor_shaft_d))
    for y, z in coupling_bolts(p):
        body = body.cut(cyl(back, end, 4.5, y, z))
    return body


def coupling_bolts(p):
    c = p.coupling_bolt_circle / 2 * 0.70710678
    return [(sy * c, sz * c) for sy in (-1, 1) for sz in (-1, 1)]


def carrier(p, s):
    x0, x1, half = s["front_shaft_end"], s["carrier_front"], p.carrier_half_l
    body = (box(x0, x1, -p.carrier_width / 2, p.carrier_width / 2, -half, half)
            .edges("|X").fillet(10))
    body = body.cut(zcyl(-half, half, p.tube_od + p.slide_clearance, x=s["arm"]))
    for y, z in coupling_bolts(p):
        body = body.cut(cyl(x0, x1, M4_CLEAR, y, z))
        body = body.cut(cyl(x1 - 3, x1, 8, y, z))
    for z in (-p.carrier_bolt_r, p.carrier_bolt_r):
        body = body.cut(cyl(x0, x1, M3_CLEAR, 0, z))
    return body


def weight_stations(p):
    """Z limits of the lower collar, washer stack and upper collar."""
    z0 = -p.arm_length + p.collar_end_gap
    z1 = z0 + p.collar_l
    z2 = z1 + p.washer_count * p.washer_t
    return z0, z1, z2, z2 + p.collar_l


def tube(p, s):
    body = zcyl(-p.arm_length, p.arm_tail, p.tube_od, x=s["arm"])
    body = body.cut(zcyl(-p.arm_length, p.arm_tail, p.tube_id, x=s["arm"]))
    z0, z1, z2, z3 = weight_stations(p)
    for z in (-p.carrier_bolt_r, p.carrier_bolt_r, (z0 + z1) / 2, (z2 + z3) / 2):
        body = body.cut(cyl(s["arm"] - 8, s["arm"] + 8, 3.2, 0, z))
    return body


def collar(p, s, z0):
    body = zcyl(z0, z0 + p.collar_l, p.collar_od, x=s["arm"])
    body = body.cut(zcyl(z0, z0 + p.collar_l, p.tube_od + p.slide_clearance, x=s["arm"]))
    x0, x1 = s["arm"] - COLLAR_FLAT, s["arm"] + COLLAR_FLAT
    body = body.intersect(box(x0, x1, -p.collar_od, p.collar_od, z0, z0 + p.collar_l))
    return body.cut(cyl(x0, x1, M3_CLEAR, 0, z0 + p.collar_l / 2))


def cap_screw(x_head, length, d, head_d, y, z):
    """Socket screw along X, head on the +X side, shank running towards -X."""
    return cyl(x_head - length, x_head, d, y, z).union(
        cyl(x_head, x_head + d, head_d, y, z))


def nut(x_back, flats, thickness, bore, y, z):
    return hexagon(x_back, x_back + thickness, flats, y, z).cut(
        cyl(x_back, x_back + thickness, bore, y, z))


def build(p):
    """Return every part of the assembly."""
    s = stations(p)
    petg, steel = p.density_petg, p.density_steel
    grey, metal, orange = (0.75, 0.78, 0.8), (0.55, 0.57, 0.6), (0.95, 0.45, 0.1)
    parts = []

    def add(name, solid, density, moving, made, color, mass_g=None):
        parts.append(Part(name, solid, density, moving, made, color, mass_g))

    # Fixed parts
    add("frame", frame(p, s), petg, False, "print", grey)
    add("encoder_plate", encoder_plate(p, s), petg, False, "print", grey)
    motor = cyl(s["motor_rear"], s["motor_front"], p.motor_diameter)
    motor = motor.union(cyl(s["rear_shaft_end"], s["front_shaft_end"], p.motor_shaft_d))
    add("motor", motor, steel, False, "buy", (0.15, 0.15, 0.17), p.motor_mass)
    c = p.motor_bolt_circle / 2 * 0.70710678
    for i, (y, z) in enumerate([(c, c), (-c, c), (c, -c), (-c, -c)]):
        # Only the length outside the motor is drawn, so nothing overlaps.
        add(f"motor_screw_{i}", cap_screw(0, p.front_plate_t, 4, 7, y, z),
            steel, False, "buy", metal)
    l, w = p.encoder_board_l / 2, p.encoder_board_w / 2
    add("encoder_board", box(s["board_back"], s["board_front"], -l, l, -w, w),
        p.density_fr4, False, "buy", (0.1, 0.4, 0.2))
    add("encoder_chip", box(s["board_front"], s["chip_face"], -2.5, 2.5, -2.2, 2.2),
        p.density_fr4, False, "buy", (0.05, 0.05, 0.05))

    # Moving parts
    add("coupling", coupling(p, s), p.density_aluminium, True, "buy", metal)
    add("carrier", carrier(p, s), petg, True, "print", orange)
    add("tube", tube(p, s), p.density_aluminium, True, "cut", (0.8, 0.82, 0.85))
    z0, z1, z2, _ = weight_stations(p)
    add("collar_lower", collar(p, s, z0), petg, True, "print", orange)
    add("collar_upper", collar(p, s, z2), petg, True, "print", orange)
    washers = zcyl(z1, z2, p.washer_od, x=s["arm"]).cut(
        zcyl(z1, z2, p.washer_id, x=s["arm"]))
    add("washers", washers, steel, True, "buy", metal)
    for i, (y, z) in enumerate(coupling_bolts(p)):
        x = s["carrier_front"] - 3
        add(f"coupling_screw_{i}", cap_screw(x, 20, 4, 7, y, z), steel, True, "buy", metal)
        add(f"coupling_nut_{i}",
            nut(s["front_shaft_end"] - p.coupling_flange_t - 3.2, 7, 3.2, 4, y, z),
            steel, True, "buy", metal)
    for i, z in enumerate((-p.carrier_bolt_r, p.carrier_bolt_r)):
        add(f"carrier_screw_{i}", cap_screw(s["carrier_front"], 20, 3, 5.5, 0, z),
            steel, True, "buy", metal)
        add(f"carrier_nut_{i}", nut(s["front_shaft_end"] - 2.4, 5.5, 2.4, 3, 0, z),
            steel, True, "buy", metal)
    for i, z in enumerate((z0 + p.collar_l / 2, z2 + p.collar_l / 2)):
        add(f"collar_screw_{i}", cap_screw(s["arm"] + COLLAR_FLAT, 20, 3, 5.5, 0, z),
            steel, True, "buy", metal)
        add(f"collar_nut_{i}", nut(s["arm"] - COLLAR_FLAT - 2.4, 5.5, 2.4, 3, 0, z),
            steel, True, "buy", metal)
    add("magnet_holder", magnet_holder(p, s), petg, True, "print", orange)
    x, r = holder_screw_x(p, s), p.motor_shaft_d / 2
    for i, side in enumerate((-1, 1)):
        screw = ycyl(*sorted((side * r, side * (r + 6))), 3, x)
        add(f"holder_screw_{i}", screw, steel, True, "buy", metal)
        captive = (cq.Workplane("XY").polygon(6, 5.5 / 0.8660254).circle(1.5).extrude(2.4)
                   .rotate((0, 0, 0), (1, 0, 0), -90)
                   .translate((x, HOLDER_NUT[0] + 0.1 if side > 0
                               else -HOLDER_NUT[0] - 2.5, 0)))
        add(f"holder_nut_{i}", captive, steel, True, "buy", metal)
    add("magnet", cyl(s["magnet_face"], s["magnet_face"] + p.magnet_t, p.magnet_d),
        p.density_ndfeb, True, "buy", (0.8, 0.8, 0.85))
    return parts
