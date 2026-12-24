"""Build every part of the pendulum in its assembled position.

Frame, in mm: the origin is on the motor axis at the front face of the frame.
X points out of the front, along the axis. Y is to the right as seen from the
front. Z is up. The arm is drawn hanging down, at angle zero, and a positive
angle is a right-handed rotation about X: counter-clockwise from the front.
"""

from dataclasses import dataclass

import cadquery as cq

M3_CLEAR = 3.4
M3_INSERT = 4.2  # hole for a heat-set insert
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


def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane("XY").box(
        x1 - x0, y1 - y0, z1 - z0, centered=False).translate((x0, y0, z0))


def hexagon(x0, x1, flats, y=0.0, z=0.0):
    return (cq.Workplane("YZ", origin=(x0, y, z))
            .polygon(6, flats / 0.8660254).extrude(x1 - x0))


def stations(p):
    """Positions along X that several parts share."""
    s = {}
    s["bell_front"] = p.bell_proud
    s["motor_rear"] = s["bell_front"] - p.motor_length
    s["frame_rear"] = s["motor_rear"] - p.motor_plate_t
    s["carrier_back"] = s["bell_front"] + p.adapter_flange_t
    s["carrier_front"] = s["carrier_back"] + p.carrier_t
    s["arm"] = s["carrier_back"] + p.carrier_t / 2
    s["shaft_end"] = s["motor_rear"] - p.motor_rear_shaft_l
    s["magnet_face"] = s["shaft_end"] - p.magnet_web - p.magnet_t
    s["chip_face"] = s["magnet_face"] - p.encoder_air_gap
    s["board_front"] = s["chip_face"] - p.encoder_chip_h
    s["board_back"] = s["board_front"] - p.encoder_board_t
    s["plate_rear"] = s["frame_rear"] - p.encoder_plate_t
    return s


HUB_HOLE = 10.4  # through the motor plate, for the magnet holder


def motor_slot(p, x0, x1, width, angle):
    """Radial slot that takes a screw at either hole spacing."""
    r0, r1 = p.motor_hole_spacing_min / 2, p.motor_hole_spacing_max / 2
    return (cq.Workplane("YZ", origin=(x0, 0, 0)).center((r0 + r1) / 2, 0)
            .slot2D(r1 - r0 + width, width).extrude(x1 - x0)
            .rotate((0, 0, 0), (1, 0, 0), angle))


def frame(p, s):
    """One-piece motor plate, bell guard and foot. Prints on its front face."""
    w, rear = p.frame_half_w, s["frame_rear"]
    body = box(rear, 0, -w, w, -p.axis_height, w)
    foot = box(-p.foot_depth, 0, -p.foot_half_w, p.foot_half_w,
               -p.axis_height, -p.axis_height + p.foot_t)
    body = body.union(foot)
    body = body.cut(cyl(s["motor_rear"], 0, p.motor_diameter + 2 * p.motor_clearance))
    body = body.cut(cyl(rear, 0, HUB_HOLE))
    # All four slots take either spacing, so the motor fits in any quarter turn.
    for angle in range(0, 360, 90):
        body = body.cut(motor_slot(p, rear, s["motor_rear"], M3_CLEAR, angle))
        body = body.cut(motor_slot(p, rear, rear + p.screw_recess, 6.2, angle))
    # Way out for the motor leads.
    body = body.cut(box(s["motor_rear"], s["motor_rear"] + 10, -9, 9, 0, w))
    for y, z in corner_screws(p):
        body = body.cut(cyl(rear, rear + 10, M3_INSERT, y, z))
    for x in (-20, -p.foot_depth + 15):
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
    """Post glued to the end of the motor shaft, with the magnet at its far end."""
    back, end = s["magnet_face"], s["shaft_end"]
    body = cyl(back, end - p.holder_nose_l, p.holder_od)
    body = body.union(cyl(back, end, p.motor_shaft_d))
    return body.cut(cyl(back, back + p.magnet_t, p.magnet_d + 0.1))


def magnet_jig(p, s):
    """Tool, not part of the assembly: centres the holder while the glue sets."""
    length = p.motor_plate_t + 4
    body = cyl(0, length, HUB_HOLE - 0.15).union(cyl(p.motor_plate_t, length, 16))
    return body.cut(cyl(0, length, p.holder_od + 0.15))


def adapter(p, s):
    """The motor's own propeller adapter, simplified."""
    flange_end = s["carrier_back"]
    return cyl(s["bell_front"], flange_end, p.adapter_flange_od).union(
        cyl(flange_end, flange_end + p.adapter_stud_l, p.adapter_stud_d))


def carrier(p, s):
    x0, x1, half = s["carrier_back"], s["carrier_front"], p.carrier_width / 2
    body = (box(x0, x1, -half, half, -p.carrier_length, half)
            .edges("|X").fillet(8))
    body = body.cut(cyl(x0, x1, p.adapter_stud_d + 0.2))
    body = body.cut(cyl(x0 + p.carrier_web, x1, 18))  # room for the nut and a socket
    body = body.cut(zcyl(-p.carrier_length, -p.tube_start,
                         p.tube_od + p.slide_clearance, x=s["arm"]))
    for z in (-p.carrier_bolt_1, -p.carrier_bolt_2):
        body = body.cut(cyl(x0, x1, M3_CLEAR, 0, z))
        body = body.cut(hexagon(x0, x0 + 3, 5.7, 0, z))
    return body


def weight_stations(p):
    """Z limits of the lower collar, washer stack and upper collar."""
    z0 = -p.arm_length + p.collar_end_gap
    z1 = z0 + p.collar_l
    z2 = z1 + p.washer_count * p.washer_t
    return z0, z1, z2, z2 + p.collar_l


def tube(p, s):
    body = zcyl(-p.arm_length, -p.tube_start, p.tube_od, x=s["arm"])
    body = body.cut(zcyl(-p.arm_length, -p.tube_start, p.tube_id, x=s["arm"]))
    z0, z1, z2, z3 = weight_stations(p)
    for z in (-p.carrier_bolt_1, -p.carrier_bolt_2, (z0 + z1) / 2, (z2 + z3) / 2):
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
    add("motor", cyl(s["motor_rear"], s["bell_front"], p.motor_diameter),
        steel, False, "buy", (0.15, 0.15, 0.17), p.motor_mass)
    # One pair of screws at each spacing. Only the length outside the motor is
    # drawn, so nothing overlaps.
    r0, r1 = p.motor_hole_spacing_min / 2, p.motor_hole_spacing_max / 2
    head = s["frame_rear"] + p.screw_recess
    for i, (y, z) in enumerate([(r0, 0), (-r0, 0), (0, r1), (0, -r1)]):
        screw = cyl(head, s["motor_rear"], 3, y, z).union(cyl(head - 3, head, 5.5, y, z))
        add(f"motor_screw_{i}", screw, steel, False, "buy", metal)
    l, w = p.encoder_board_l / 2, p.encoder_board_w / 2
    add("encoder_board", box(s["board_back"], s["board_front"], -l, l, -w, w),
        p.density_fr4, False, "buy", (0.1, 0.4, 0.2))
    add("encoder_chip", box(s["board_front"], s["chip_face"], -2.5, 2.5, -2.2, 2.2),
        p.density_fr4, False, "buy", (0.05, 0.05, 0.05))

    # Moving parts
    add("adapter", adapter(p, s), p.density_aluminium, True, "buy", metal)
    nut_back = s["carrier_back"] + p.carrier_web
    add("adapter_nut", nut(nut_back, 10, 5, p.adapter_stud_d, 0, 0),
        steel, True, "buy", metal)
    add("carrier", carrier(p, s), petg, True, "print", orange)
    add("tube", tube(p, s), p.density_aluminium, True, "cut", (0.8, 0.82, 0.85))
    z0, z1, z2, _ = weight_stations(p)
    add("collar_lower", collar(p, s, z0), petg, True, "print", orange)
    add("collar_upper", collar(p, s, z2), petg, True, "print", orange)
    washers = zcyl(z1, z2, p.washer_od, x=s["arm"]).cut(
        zcyl(z1, z2, p.washer_id, x=s["arm"]))
    add("washers", washers, steel, True, "buy", metal)
    for i, z in enumerate((-p.carrier_bolt_1, -p.carrier_bolt_2)):
        add(f"carrier_screw_{i}", cap_screw(s["carrier_front"], 20, 3, 5.5, 0, z),
            steel, True, "buy", metal)
        add(f"carrier_nut_{i}", nut(s["carrier_back"] + 0.6, 5.5, 2.4, 3, 0, z),
            steel, True, "buy", metal)
    for i, z in enumerate((z0 + p.collar_l / 2, z2 + p.collar_l / 2)):
        add(f"collar_screw_{i}", cap_screw(s["arm"] + COLLAR_FLAT, 20, 3, 5.5, 0, z),
            steel, True, "buy", metal)
        add(f"collar_nut_{i}", nut(s["arm"] - COLLAR_FLAT - 2.4, 5.5, 2.4, 3, 0, z),
            steel, True, "buy", metal)
    add("magnet_holder", magnet_holder(p, s), petg, True, "print", orange)
    add("magnet", cyl(s["magnet_face"], s["magnet_face"] + p.magnet_t, p.magnet_d),
        p.density_ndfeb, True, "buy", (0.8, 0.8, 0.85))
    return parts
