"""Build every part of the double pendulum in its assembled position.

Frame, in mm: the origin is on the motor axis at the front face of the frame.
X points out of the front, along the axis. Y is to the right as seen from the
front. Z is up. Both links are drawn hanging down, at angle zero, and a positive
angle is a right-handed rotation about X: counter-clockwise from the front.

The motor turns the upper link. The lower link swings freely on the elbow. The
elbow's encoder board sits on the upper link and only its magnet turns with the
lower one, so no wire crosses the elbow.
"""

import math
from dataclasses import dataclass

import cadquery as cq

M3_CLEAR = 3.4
M3_INSERT = 4.2  # hole for a heat-set insert
HUB_HOLE = 10.4  # through the motor plate, for the magnet holder
NUT_WEB = 5  # height of the M6 nut on the propeller adapter

GREY, ORANGE = (0.75, 0.78, 0.8), (0.95, 0.45, 0.1)
SILVER, STEEL = (0.86, 0.87, 0.89), (0.5, 0.52, 0.55)
BLACK, COPPER, GREEN = (0.1, 0.1, 0.11), (0.78, 0.45, 0.2), (0.05, 0.35, 0.2)
YELLOW, WHITE = (0.95, 0.8, 0.15), (0.95, 0.95, 0.92)


@dataclass
class Part:
    name: str
    solid: cq.Workplane
    density: float  # kg/m^3
    body: str  # "base", "rotor", "upper" or "lower"
    made: str  # "print", "cut" or "buy"
    color: tuple = GREY
    mass_g: float | None = None  # published mass, where it replaces the density


# --- Basic shapes ----------------------------------------------------------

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


def cap_screw(x_head, length, y, z, d=3):
    """Socket screw along X, head on the +X side, shank running towards -X."""
    return cyl(x_head - length, x_head, d, y, z).union(
        cyl(x_head, x_head + d, 5.5, y, z))


def nut(x_back, flats, thickness, bore, y, z):
    return hexagon(x_back, x_back + thickness, flats, y, z).cut(
        cyl(x_back, x_back + thickness, bore, y, z))


def cable(points, d, bend=4.0):
    """Round cable through the points, with a smooth bend at each corner."""
    v = [cq.Vector(*q) for q in points]
    edges, start = [], v[0]
    for a, b, c in zip(v, v[1:], v[2:]):
        r = min(bend, 0.49 * (b - a).Length, 0.49 * (c - b).Length)
        back, on = (a - b).normalized(), (c - b).normalized()
        entry, leave = b + back * r, b + on * r
        # The arc's middle, for a circle that touches both sides at entry and leave.
        half = back.getAngle(on) / 2
        toward = (back + on).normalized()
        middle = b + toward * (r * (1 / math.cos(half) - math.tan(half)))
        edges += [cq.Edge.makeLine(start, entry), cq.Edge.makeThreePointArc(entry, middle, leave)]
        start = leave
    edges.append(cq.Edge.makeLine(start, v[-1]))
    plane = cq.Plane(origin=v[0], normal=v[1] - v[0])
    path = cq.Workplane(cq.Wire.assembleEdges(edges))
    return cq.Workplane(plane).circle(d / 2).sweep(path)


# --- Positions -------------------------------------------------------------

def stations(p):
    """Positions along X that several parts share."""
    s = {}
    # Motor and its encoder
    s["bell_front"] = -p.bell_inset
    s["motor_rear"] = s["bell_front"] - p.motor_length
    s["frame_rear"] = s["motor_rear"] - p.motor_plate_t
    s["magnet_face"] = s["motor_rear"] - p.motor_rear_shaft_l - p.magnet_web - p.magnet_t
    s["chip_face"] = s["magnet_face"] - p.encoder_air_gap
    s["board_front"] = s["chip_face"] - p.encoder_chip_h
    s["board_back"] = s["board_front"] - p.board_t
    s["plate_rear"] = s["frame_rear"] - p.encoder_plate_t
    # Cable drum and carrier
    s["carrier_back"] = s["bell_front"] + p.adapter_flange_t
    s["lid_back"], s["drum_front"] = 12.0, 13.6
    s["arm_back"] = s["drum_front"] + 1.4
    s["clamp_back"] = p.upper_x - p.clamp_t / 2
    s["clamp_front"] = p.upper_x + p.clamp_t / 2
    # Elbow, from front to back
    s["hub_back"] = s["clamp_front"] + 1
    s["hub_front"] = p.lower_x + p.clamp_t / 2
    s["e_axle_end"] = s["clamp_back"] - 4
    s["e_holder_front"] = s["clamp_back"] - 1
    s["e_magnet_front"] = s["e_axle_end"] - 2
    s["e_magnet_face"] = s["e_magnet_front"] - p.magnet_t
    s["e_chip_face"] = s["e_magnet_face"] - p.encoder_air_gap
    s["e_board_front"] = s["e_chip_face"] - p.encoder_chip_h
    s["e_board_back"] = s["e_board_front"] - p.board_t
    s["e_cover_inner"] = s["e_board_back"] - 3.3
    s["e_cover_outer"] = s["e_cover_inner"] - 1.5
    return s


def corner_screws(p):
    c = p.frame_half_w - 5.5
    return [(sy * c, sz * c) for sy in (-1, 1) for sz in (-1, 1)]


def spiral_radii(p):
    """Inner and outer radius of the cable spiral at rest, at the ribbon's middle."""
    return p.drum_inner_r + 0.7, p.drum_outer_r - 1.8


def spiral_travel(p):
    """Turns each way that the cable spiral allows, keeping a quarter in hand."""
    r0, r1, t = p.drum_inner_r, p.drum_outer_r, p.ribbon_t
    a, b = spiral_radii(p)
    area = math.pi * (a + b) * p.ribbon_turns * t / math.pi
    wound_in = (math.sqrt(r0**2 + area) - r0) / t
    wound_out = (r1 - math.sqrt(r1**2 - area)) / t
    rest = p.ribbon_turns
    return 0.75 * min(wound_in - rest, rest - wound_out)


# --- Motor -----------------------------------------------------------------

def motor_parts(p, s):
    """Silver open-frame 5010, drawn from published sizes, not from a maker's file.

    Returns the fixed aluminium, the windings and the bell.
    """
    rear, front, r = s["motor_rear"], s["bell_front"], p.motor_diameter / 2
    base = cyl(rear, rear + 4, 28).union(cyl(rear + 4, rear + 18, 16))
    for i in range(4):
        base = base.union(box(rear, rear + 3, -3.5, 3.5, 12, 19)
                          .rotate((0, 0, 0), (1, 0, 0), 45 + 90 * i))
    for y, z in motor_screw_places(p):
        base = base.cut(cyl(rear, rear + 4, 3, y, z))
    base = base.cut(cyl(rear, rear + 18, p.motor_shaft_d))
    # Twelve coils on the stator teeth.
    windings = cyl(rear + 6, rear + 16, 22).cut(cyl(rear + 6, rear + 16, 16))
    for i in range(12):
        tooth = box(rear + 6, rear + 16, -2.4, 2.4, 9.5, 21.6)
        windings = windings.union(tooth.rotate((0, 0, 0), (1, 0, 0), 30 * i))
    windings = windings.cut(cyl(rear + 6, rear + 16, 16))
    # Bell: rim, face with four cooling holes, hub and shaft.
    bell = cyl(rear + 5, front, 2 * r).cut(cyl(rear + 5, front - 3, 2 * r - 6))
    for i in range(4):
        hole = (cq.Workplane("YZ", origin=(front - 3, 0, 0)).center(0, 14)
                .slot2D(15, 7).extrude(3)
                .rotate((0, 0, 0), (1, 0, 0), 45 + 90 * i))
        bell = bell.cut(hole)
    bell = bell.edges(">X").edges("%CIRCLE").edges(cq.selectors.RadiusNthSelector(-1)).chamfer(1)
    bell = bell.union(cyl(rear + 18.5, front - 3, 12))
    bell = bell.union(cyl(rear - p.motor_rear_shaft_l, front, p.motor_shaft_d - 0.02))
    return base, windings, bell


def motor_screw_places(p):
    """One pair of screws at each hole spacing."""
    r0, r1 = p.motor_hole_spacing_min / 2, p.motor_hole_spacing_max / 2
    return [(r0, 0), (-r0, 0), (0, r1), (0, -r1)]


# --- Fixed parts -----------------------------------------------------------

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
        body = body.cut(cyl(-10, 0, M3_INSERT, y, z))
    for x in (-20, -p.foot_depth + 15):
        for y in (-(p.foot_half_w - 14), p.foot_half_w - 14):
            body = body.cut(zcyl(-p.axis_height, 0, 5.5, x, y))
    return body


def board(p, front, z=0.0):
    """AS5048A board: round, with a flat edge for the wire pads on the +Z side."""
    r = p.board_d / 2
    return cyl(front - p.board_t, front, p.board_d, 0, z).intersect(
        box(front - p.board_t, front, -r, r, z - r, z + p.board_flat))


def encoder_plate(p, s):
    """Rear cover with a pocket for the shoulder's AS5048A board."""
    w, front, rear = p.frame_half_w, s["frame_rear"], s["plate_rear"]
    body = box(rear, front, -w, w, -p.axis_height + p.foot_t + 0.5, w)
    body = body.cut(cyl(s["board_back"], front, p.board_d + 0.4))
    body = body.cut(cyl(rear, front, p.board_d - 6))  # room for the wire joints
    # Oversize holes: slide the plate up to 0.8 mm to centre the chip.
    for y, z in corner_screws(p):
        body = body.cut(cyl(rear, front, 4.6, y, z))
    for x, y in saddle_screws(s):
        body = body.cut(zcyl(w - 7, w, M3_INSERT, x, y))
    # Two holes and a groove for a cable tie around the board's cable.
    for z in (1.2, 8.8):
        body = body.cut(box(rear, front, -21.5, -18.5, z - 1, z + 1))
    return body.cut(box(front - 1.6, front, -21.5, -18.5, 0.2, 9.8))


def board_ring(p, s):
    """Ring that the frame presses on to the board's rim, so no board holes are needed."""
    return cyl(s["board_front"], s["frame_rear"], p.board_d + 0.2).cut(
        cyl(s["board_front"], s["frame_rear"], p.board_d - 3))


def motor_magnet_holder(p, s):
    """Post glued to the end of the motor shaft, with the magnet at its far end."""
    back, end = s["magnet_face"], s["motor_rear"] - p.motor_rear_shaft_l
    body = cyl(back, end - p.holder_nose_l, p.holder_od)
    body = body.union(cyl(back, end, p.motor_shaft_d))
    return body.cut(cyl(back, back + p.magnet_t, p.magnet_d + 0.1))


def magnet_jig(p, s):
    """Tool, not part of the assembly: centres the holder while the glue sets."""
    length = p.motor_plate_t + 4
    body = cyl(0, length, HUB_HOLE - 0.15).union(cyl(p.motor_plate_t, length, 16))
    return body.cut(cyl(0, length, p.holder_od + 0.15))


def drum(p, s):
    """Fixed cup around the hub, in which the cable spiral winds and unwinds."""
    w = p.frame_half_w
    body = box(0, s["lid_back"], -w, w, -w, w)
    body = body.cut(cyl(1.6, s["lid_back"], 2 * p.drum_outer_r))
    body = body.cut(cyl(0, 1.6, 2 * p.drum_inner_r + 1.8))
    body = body.cut(box(3.2, s["lid_back"], -2.2, 2.2, p.drum_outer_r - 3, w))
    for y, z in corner_screws(p):
        body = body.cut(cyl(0, s["lid_back"], M3_CLEAR, y, z))
    return body


def drum_lid(p, s):
    w = p.frame_half_w
    body = box(s["lid_back"], s["drum_front"], -w, w, -w, w)
    body = body.cut(cyl(s["lid_back"], s["drum_front"], 2 * p.drum_inner_r + 2.8))
    for y, z in corner_screws(p):
        body = body.cut(cyl(s["lid_back"], s["drum_front"], M3_CLEAR, y, z))
    return body


# --- Upper link ------------------------------------------------------------

def adapter(p, s):
    """The motor's own propeller adapter, simplified."""
    end = s["carrier_back"]
    return cyl(s["bell_front"], end, p.adapter_flange_od).union(
        cyl(end, end + p.adapter_stud_l, p.adapter_stud_d))


def tube_clamp(p, x, z0, z1, side=1):
    """Cuts for a split clamp on a tube along Z, closed by bolts beside the tube.

    side is 1 for bolts on the +Y side and -1 for bolts on the -Y side.
    """
    bore = zcyl(z0, z1, p.tube_od + p.slide_clearance, x=x)
    return bore.union(box(x - 0.75, x + 0.75, *sorted((0, 20 * side)), z0, z1))


def clamp_bolt_cuts(p, x, z, side=1):
    back, front, y = x - p.clamp_t / 2, x + p.clamp_t / 2, side * p.clamp_bolt_y
    return cyl(back, front, M3_CLEAR, y, z).union(hexagon(back, back + 3, 5.7, y, z))


UPPER_CLAMP_TOP, UPPER_CLAMP_END = -17.0, -48.0
CARRIER_BOLTS = (-26.0, -40.0)


def carrier(p, s):
    """Hub on the propeller adapter, and the clamp for the upper tube."""
    front = s["clamp_front"]
    body = cyl(s["carrier_back"], s["arm_back"], 2 * p.drum_inner_r - 1.2)
    body = body.union(cyl(s["arm_back"], front, 26))
    body = body.union(box(s["arm_back"], front, -8, 8, -17, 0))
    body = body.union(box(s["clamp_back"], front, -7, 13, UPPER_CLAMP_END, -8))
    body = body.cut(cyl(s["carrier_back"], front, p.adapter_stud_d + 0.2))
    body = body.cut(cyl(s["carrier_back"] + p.carrier_web, front, 15))
    body = body.cut(tube_clamp(p, p.upper_x, UPPER_CLAMP_END, UPPER_CLAMP_TOP))
    # Pocket for the breakaway plug, then a wire way into the open end of the tube.
    x = RIBBON_X + p.ribbon_w / 2
    body = body.cut(box(x - 4, x + 4, -12, 7, -14, PLUG_TOP + 0.1))
    body = body.cut(box(x - 1.5, x + 1.5, -7, -2.4, -10, -8.6))
    body = body.cut(cyl(x - 3, p.upper_x, 4, -6, -9.8))
    body = body.cut(box(p.upper_x - 2.4, p.upper_x + 2.4, -8, 2.4, -17.5, PLUG_TOP))
    for z in CARRIER_BOLTS:
        body = body.cut(clamp_bolt_cuts(p, p.upper_x, z))
    return body


def upper_tube(p, s):
    z0, z1 = -p.upper_length + 14, UPPER_CLAMP_TOP
    return zcyl(z0, z1, p.tube_od, x=p.upper_x).cut(zcyl(z0, z1, p.tube_id, x=p.upper_x))


def elbow_housing(p, s):
    """Tube clamp, bearing seats and sensor cup in one piece."""
    e, back, front = -p.upper_length, s["clamp_back"], s["clamp_front"]
    seat = p.bearing_od + p.bearing_fit
    body = cyl(back, front, 16, 0, e).union(box(back, front, -7, 7, e, e + 16))
    body = body.union(box(back, front, -13, 7, e + 14, e + 32))
    # Sensor cup behind the bearings.
    cup, rim = 30, p.board_d + 7
    body = body.union(cyl(s["e_board_front"], back, cup, 0, e))
    body = body.union(cyl(s["e_cover_inner"], s["e_board_front"] + 1.5, rim, 0, e))
    body = body.cut(cyl(s["e_board_front"], back - 1.5, p.board_d - 4, 0, e))
    body = body.cut(cyl(s["e_cover_inner"], s["e_board_front"], p.board_d + 0.4, 0, e))
    body = body.cut(cyl(back - 1.5, front, p.bearing_od - 2, 0, e))
    body = body.cut(cyl(back, back + p.bearing_t, seat, 0, e))
    body = body.cut(cyl(front - p.bearing_t, front, seat, 0, e))
    body = body.cut(tube_clamp(p, p.upper_x, e + 14, e + 32, -1))
    body = body.cut(clamp_bolt_cuts(p, p.upper_x, e + 23, -1))
    # Wire way from the tube back into the cup, past the board's flat edge.
    body = body.cut(cyl(s["e_cover_inner"], p.upper_x + 1.5, 3.4, 0, e + 11.3))
    body = body.cut(zcyl(e + 9.8, e + 15, 5, x=p.upper_x))
    body = body.cut(zero_pin(p, s))
    for y, z in cover_screws(p):
        body = body.cut(cyl(s["e_cover_inner"], s["e_board_front"] + 1.5, 1.6, y, z))
    return body


def zero_pin(p, s):
    """Hole for a 2.5 mm drill or pin that holds the elbow straight at zero."""
    return cyl(s["clamp_front"] - 4, s["hub_front"], 2.6, -5.2, -p.upper_length + 11.5)


def cover_screws(p):
    r, e = p.board_d / 2 + 1.8, -p.upper_length
    return [(r * math.cos(a), e + r * math.sin(a))
            for a in (math.radians(d) for d in (0, 180, 270))]


def elbow_cover(p, s):
    """Lid of the sensor cup. Its rim holds the board against the ledge."""
    e = -p.upper_length
    body = cyl(s["e_cover_outer"], s["e_cover_inner"], p.board_d + 7, 0, e)
    lip = cyl(s["e_cover_inner"], s["e_board_back"], p.board_d, 0, e).cut(
        cyl(s["e_cover_inner"], s["e_board_back"], p.board_d - 3, 0, e))
    lip = lip.cut(box(s["e_cover_inner"], s["e_board_back"], -7, 7, e + 5, e + 20))
    body = body.union(lip)
    for y, z in cover_screws(p):
        body = body.cut(cyl(s["e_cover_outer"], s["e_cover_inner"], 2.2, y, z))
    return body


# --- Lower link ------------------------------------------------------------

def elbow_magnet_holder(p, s):
    e, front, end = -p.upper_length, s["e_holder_front"], s["e_axle_end"]
    body = cyl(s["e_magnet_face"], front, p.holder_od - 0.6, 0, e)
    body = body.union(cyl(front, front + 0.9, 6.4, 0, e))  # touches the inner race only
    body = body.cut(cyl(end, front + 0.9, p.axle_d + 0.05, 0, e))
    return body.cut(cyl(s["e_magnet_face"], s["e_magnet_front"], p.magnet_d + 0.1, 0, e))


def lower_hub(p, s):
    """Clamps the axle with a set screw and the lower tube with a split clamp."""
    e, back, front = -p.upper_length, s["hub_back"], s["hub_front"]
    clamp_back = p.lower_x - p.clamp_t / 2
    body = cyl(back, front, 15, 0, e).union(cyl(back - 0.9, back, 6.4, 0, e))
    body = body.union(box(clamp_back, front, -7, 7, e - 10, e))
    body = body.union(box(clamp_back, front, -11, 13, e - 27, e - 9))
    body = body.union(box(back, back + 5, -7.5, 0, e, e + 14))  # lug for the zero pin
    body = body.cut(cyl(back - 0.9, s["hub_front"] - 1.5, p.axle_d + 0.05, 0, e))
    body = body.cut(zcyl(e, e + 10, M3_INSERT, x=p.lower_x))
    body = body.cut(tube_clamp(p, p.lower_x, e - 27, e - 9))
    body = body.cut(clamp_bolt_cuts(p, p.lower_x, e - 18))
    return body.cut(zero_pin(p, s))


def weight_stations(p):
    """Z of the outer bolt, both faces of the washer stack and the inner bolt."""
    outer = -p.upper_length - p.lower_length + 6
    z0 = outer + 3.3  # clear of the screw heads and nuts
    z1 = z0 + p.washer_count * p.washer_t
    return outer, z0, z1, z1 + 3.3


def lower_tube(p, s):
    z0, z1 = -p.upper_length - p.lower_length, -p.upper_length - 9
    body = zcyl(z0, z1, p.tube_od, x=p.lower_x).cut(zcyl(z0, z1, p.tube_id, x=p.lower_x))
    outer, _, _, inner = weight_stations(p)
    for z in (outer, inner):
        body = body.cut(cyl(p.lower_x - 8, p.lower_x + 8, 3, 0, z))
    return body


# --- Cables ----------------------------------------------------------------

RIBBON_X = 4.4  # back edge of the ribbon in the drum
ENCODER_LANE, TOP = -14.0, 37.0  # where the cables run over the frame


PLUG_TOP, PLUG_T = -9.3, 2.5  # upper face and thickness of the breakaway plug


def breakaway(p, y0, y1):
    """One half of the six-way 1.27 mm plug, lying along the ribbon's pull.

    Both halves turn with the hub. If the spiral runs out, the ribbon pulls its half
    out, so the wires do not tear.
    """
    x = RIBBON_X + p.ribbon_w / 2
    return box(x - 3.8, x + 3.8, y0, y1, PLUG_TOP - PLUG_T, PLUG_TOP)


def hub_wire_way(p):
    """From the breakaway plug, along the hub, to the open end of the upper tube."""
    x = RIBBON_X + p.ribbon_w / 2
    return [(x, -2.8, -10.2), (x, -6, -9.8), (p.upper_x, -6, -9.8),
            (p.upper_x, 0, -14)]


def ribbon(p, s):
    """Flat cable wound as a loose spiral. Its inner end meets the breakaway plug."""
    (a, b), turns = spiral_radii(p), p.ribbon_turns
    steps = 270

    def edge(offset):
        points = []
        for i in range(steps + 1):
            f = i / steps
            r, angle = a + (b - a) * f + offset, math.pi / 2 - 2 * math.pi * turns * (1 - f)
            points.append((r * math.cos(angle), r * math.sin(angle)))
        return points

    h = p.ribbon_t / 2
    outline = edge(-h) + edge(h)[::-1]
    return (cq.Workplane("YZ", origin=(RIBBON_X, 0, 0)).polyline(outline).close()
            .extrude(p.ribbon_w))


def upper_cable(p, s):
    """From the drum along the hub, inside the upper tube, to the elbow board."""
    e, back = -p.upper_length, (s["e_cover_inner"] + s["e_board_back"]) / 2 - 0.05
    return cable([*hub_wire_way(p), (p.upper_x, 0, e + 11.3), (back, 0, e + 11.3), (back, 0, e + 7.5)], p.cable_d)


def fixed_encoder_cable(p, s):
    """From the drum, over the frame, to the plug at the back."""
    x = RIBBON_X + p.ribbon_w / 2
    return cable([(x, 0, p.drum_outer_r - 1), (x, 0, TOP), (x, ENCODER_LANE, TOP),
                  (-60, ENCODER_LANE, TOP)], p.cable_d)


def shoulder_encoder_cable(p, s):
    back = s["board_back"] - 0.1
    lane = s["plate_rear"] - p.cable_d / 2
    return cable([(back, 0, 5), (lane, 0, 5), (lane, -26, 5), (-60, -26, 5)], p.cable_d)


def motor_lead(p, s, i):
    y0, y = (-3.5, 0, 3.5)[i], (1, 6, 11)[i]
    x = s["motor_rear"] + 2.2  # between the motor plate and the bell
    return cable([(x, y0, 14.5), (x, y0, TOP), (x - 7, y, TOP), (-56, y, TOP)], 2.6, 3)


def plug(p, x, y, z):
    """Six-way JST XH housing, 2.5 mm pitch."""
    return box(x - 10, x, y - 7.5, y + 7.5, z - 2.9, z + 2.9)


def saddle_screws(s):
    x = (s["plate_rear"] + s["frame_rear"]) / 2
    return [(x, -20.5), (x, 18)]


def cable_saddle(p, s, cables):
    """Clip on top of the encoder plate that holds the cables against a pull."""
    body = box(s["plate_rear"], s["frame_rear"], -24.5, 22, p.frame_half_w + 0.4, TOP + 4)
    for x, y in saddle_screws(s):
        body = body.cut(zcyl(p.frame_half_w, TOP + 4, M3_CLEAR, x, y))
    for y, d in cables:  # slots open at the bottom, so the cables drop in
        body = body.cut(cyl(s["plate_rear"], s["frame_rear"], d, y, TOP))
        body = body.cut(box(s["plate_rear"], s["frame_rear"], y - d / 2, y + d / 2,
                            p.frame_half_w, TOP))
    return body


# --- Assembly --------------------------------------------------------------

def build(p):
    """Return every part of the assembly."""
    s = stations(p)
    petg, steel, aluminium = p.density_petg, p.density_steel, p.density_aluminium
    e = -p.upper_length
    parts = []

    def add(name, solid, density, body, made, color, mass_g=None):
        parts.append(Part(name, solid, density, body, made, color, mass_g))

    # Fixed parts
    base, windings, bell = motor_parts(p, s)
    add("frame", frame(p, s), petg, "base", "print", GREY)
    add("encoder_plate", encoder_plate(p, s), petg, "base", "print", GREY)
    add("board_ring", board_ring(p, s), petg, "base", "print", ORANGE)
    add("cable_drum", drum(p, s), petg, "base", "print", GREY)
    add("drum_lid", drum_lid(p, s), petg, "base", "print", GREY)
    # The three motor parts share the published mass by estimate.
    add("motor_base", base, aluminium, "base", "buy", SILVER, 0.18 * p.motor_mass)
    add("motor_windings", windings, p.density_copper, "base", "buy", COPPER, 0.37 * p.motor_mass)
    add("motor_bell", bell, aluminium, "rotor", "buy", SILVER, 0.45 * p.motor_mass)
    head = s["frame_rear"] + p.screw_recess
    for i, (y, z) in enumerate(motor_screw_places(p)):
        screw = cyl(head, head + p.motor_screw_l, 3, y, z).union(cyl(head - 3, head, 5.5, y, z))
        add(f"motor_screw_{i}", screw, steel, "base", "buy", STEEL)
    for i, (y, z) in enumerate(corner_screws(p)):
        add(f"drum_screw_{i}", cap_screw(s["drum_front"], 20, y, z), steel, "base", "buy", STEEL)
        rear = cyl(s["plate_rear"], s["plate_rear"] + 14, 3, y, z).union(
            cyl(s["plate_rear"] - 3, s["plate_rear"], 5.5, y, z))
        add(f"plate_screw_{i}", rear, steel, "base", "buy", STEEL)
    add("shoulder_board", board(p, s["board_front"]), p.density_fr4, "base", "buy", GREEN)
    add("shoulder_chip", box(s["board_front"], s["chip_face"], -2.5, 2.5, -2.2, 2.2),
        p.density_fr4, "base", "buy", BLACK)
    add("shoulder_magnet_holder", motor_magnet_holder(p, s), petg, "upper", "print", ORANGE)
    add("shoulder_magnet", cyl(s["magnet_face"], s["magnet_face"] + p.magnet_t, p.magnet_d),
        p.density_ndfeb, "upper", "buy", STEEL)

    # Cables on the fixed side
    add("cable_spiral", ribbon(p, s), p.density_cable, "base", "buy", YELLOW)
    add("elbow_cable_fixed", fixed_encoder_cable(p, s), p.density_cable, "base", "buy", YELLOW)
    add("shoulder_cable", shoulder_encoder_cable(p, s), p.density_cable, "base", "buy", YELLOW)
    add("elbow_plug", plug(p, -60, ENCODER_LANE, TOP), p.density_petg, "base", "buy", WHITE)
    add("shoulder_plug", plug(p, -60, -26, 5), p.density_petg, "base", "buy", WHITE)
    for i in range(3):
        y = (1, 6, 11)[i]
        add(f"motor_lead_{i}", motor_lead(p, s, i), p.density_cable, "base", "buy", BLACK)
        add(f"motor_bullet_{i}", cyl(-74, -56, 4.4, y, TOP), p.density_copper, "base", "buy", YELLOW)

    lanes = [(ENCODER_LANE, p.cable_d), (1, 2.6), (6, 2.6), (11, 2.6)]
    add("cable_saddle", cable_saddle(p, s, lanes), petg, "base", "print", ORANGE)
    for i, (x, y) in enumerate(saddle_screws(s)):
        screw = zcyl(TOP - 6, TOP + 4, 3, x, y).union(zcyl(TOP + 4, TOP + 7, 5.5, x, y))
        add(f"saddle_screw_{i}", screw, steel, "base", "buy", STEEL)

    # Upper link
    add("adapter", adapter(p, s), aluminium, "upper", "buy", SILVER)
    add("adapter_nut", nut(s["carrier_back"] + p.carrier_web, 10, NUT_WEB, p.adapter_stud_d, 0, 0),
        steel, "upper", "buy", STEEL)
    add("carrier", carrier(p, s), petg, "upper", "print", ORANGE)
    add("upper_tube", upper_tube(p, s), aluminium, "upper", "cut", SILVER)
    add("elbow_housing", elbow_housing(p, s), petg, "upper", "print", ORANGE)
    add("elbow_cover", elbow_cover(p, s), petg, "upper", "print", GREY)
    # The elbow clamp faces the other way, which balances the link sideways.
    c = p.clamp_bolt_y
    for i, (y, z) in enumerate([(c, z) for z in CARRIER_BOLTS] + [(-c, e + 23)]):
        add(f"upper_screw_{i}", cap_screw(s["clamp_front"], 16, y, z),
            steel, "upper", "buy", STEEL)
        add(f"upper_nut_{i}", nut(s["clamp_back"] + 0.6, 5.5, 2.4, 3, y, z),
            steel, "upper", "buy", STEEL)
    for i, x in enumerate((s["clamp_back"], s["clamp_front"] - p.bearing_t)):
        ring = cyl(x, x + p.bearing_t, p.bearing_od, 0, e).cut(
            cyl(x, x + p.bearing_t, p.axle_d, 0, e))
        add(f"bearing_{i}", ring, 0.8 * steel, "upper", "buy", STEEL)
    add("elbow_board", board(p, s["e_board_front"], e), p.density_fr4, "upper", "buy", GREEN)
    add("elbow_chip", box(s["e_board_front"], s["e_chip_face"], -2.5, 2.5, e - 2.2, e + 2.2),
        p.density_fr4, "upper", "buy", BLACK)
    add("breakaway_fixed_half", breakaway(p, -2.5, 2), petg, "upper", "buy", BLACK)
    add("breakaway_loose_half", breakaway(p, 2, 6.5), petg, "upper", "buy", WHITE)
    add("upper_cable", upper_cable(p, s), p.density_cable, "upper", "buy", YELLOW)
    for i, (y, z) in enumerate(cover_screws(p)):
        x = s["e_cover_outer"]
        add(f"cover_screw_{i}", cyl(x, x + 5, 1.6, y, z).union(cyl(x - 1, x, 3.4, y, z)),
            steel, "upper", "buy", STEEL)

    # Lower link
    add("axle", cyl(s["e_axle_end"], s["hub_front"] - 1.5, p.axle_d, 0, e),
        aluminium, "lower", "cut", SILVER)
    add("elbow_magnet_holder", elbow_magnet_holder(p, s), petg, "lower", "print", GREY)
    add("elbow_magnet", cyl(s["e_magnet_face"], s["e_magnet_front"], p.magnet_d, 0, e),
        p.density_ndfeb, "lower", "buy", STEEL)
    add("lower_hub", lower_hub(p, s), petg, "lower", "print", ORANGE)
    add("hub_set_screw", zcyl(e + p.axle_d / 2, e + 7.5, 3, x=p.lower_x),
        steel, "lower", "buy", STEEL)
    add("lower_tube", lower_tube(p, s), aluminium, "lower", "cut", SILVER)
    add("hub_screw", cap_screw(s["hub_front"], 16, p.clamp_bolt_y, e - 18),
        steel, "lower", "buy", STEEL)
    add("hub_nut", nut(p.lower_x - p.clamp_t / 2 + 0.6, 5.5, 2.4, 3, p.clamp_bolt_y, e - 18),
        steel, "lower", "buy", STEEL)
    outer, z0, z1, inner = weight_stations(p)
    add("washers", zcyl(z0, z1, p.washer_od, x=p.lower_x).cut(
        zcyl(z0, z1, p.washer_id, x=p.lower_x)), steel, "lower", "buy", STEEL)
    r = p.tube_od / 2
    for i, z in enumerate((outer, inner)):
        add(f"tip_screw_{i}", cap_screw(p.lower_x + r, 12, 0, z), steel, "lower", "buy", STEEL)
        add(f"tip_nut_{i}", nut(p.lower_x - r - 2.4, 5.5, 2.4, 3, 0, z),
            steel, "lower", "buy", STEEL)
    return parts
