"""The complete robot: every body with its group (what it moves with), material and mass, every screw and every cable.

Groups: base (does not move), link1 (turns by q1 about the shoulder), inner (turns by a2 about the shoulder),
link2 (turns by a2 about the elbow), rotor1 and rotor2 (turn with the motors).
"""
import math
from dataclasses import dataclass

from bd_warehouse.open_builds import VSlotLinearRail
from build123d import (Axis, Box, Circle, Compound, Cone, Cylinder, Edge, Location, Plane, Pos, RegularPolygon, Rot, Torus,
                       Transition, Vector, Wire, chamfer, extrude, fillet, sweep)

import boards
import params as p
import parts as P
from parts import bx, cx, cy, cz, motor_loc, pol, ring

COL = dict(petg="#2b2e33", accent="#f26a1b", black="#1b1d20", alu="#b9c0c7", steel="#7f868d", belt="#1b1b1b", motor="#4a4f55",
           pcb="#1f6f43", mag="#c8b04a", rubber="#3a3a3a", wood="#c9a877", wire="#23262b", brass="#c9a227", red="#d22222",
           yellow="#f2c200", blue="#2f6fb5", grey="#8a9097", orange="#d9822b")


@dataclass
class Item:
    id: str
    name: str
    group: str
    shape: object
    mat: str
    color: str
    mass: float = None               # g; None = volume x density
    kind: str = "part"               # part, elec, mount, fastener, wire
    basis: str = "CAD volume"
    looks: list = None               # (shape, colour) of its bodies, for the pictures; None = one body, one colour

    def grams(self):
        return self.mass if self.mass is not None else self.shape.volume * p.DENSITY[self.mat]


ITEMS, FASTENERS, HARNESS = [], [], []


def add(id, name, group, shape, mat, color, mass=None, kind="part", basis="CAD volume"):
    ITEMS.append(Item(id, name, group, shape, mat, COL.get(color, color), mass, kind, basis if mass is None else basis))


def placed_button_solid(solid):
    """OCCT can report an invalid LAY37 cap only after translation into the base."""
    if solid.is_valid:
        return solid
    old = solid.bounding_box()
    volume, faces = solid.volume, len(solid.faces())
    fixed = solid.fix()
    new = fixed.bounding_box()
    if not (fixed.is_valid and len(fixed.solids()) == 1 and len(fixed.faces()) == faces
            and abs(volume - fixed.volume) < 1e-6
            and (new.min - old.min).length < 1e-6 and (new.max - old.max).length < 1e-6):
        raise ValueError("Invalid LAY37 solid or unexpected change to the placed button")
    return fixed


def add_bought(id, name, looks, loc, mass, basis, mat="petg"):
    """A bought electronic part from boards.py, moved to its place."""
    looks = [(loc * shape, colour) for shape, colour in looks]
    if id == "E09":
        looks = [(placed_button_solid(shape), colour) for shape, colour in looks]
    solids = [q for shape, _ in looks for q in shape.solids()]
    ITEMS.append(Item(id, name, "base", Compound(children=solids), mat, looks[0][1], mass, "elec", basis, looks))


# --- screws -------------------------------------------------------------------------------------------------
HEAD = {"button": {2: (3.5, 1.3), 2.5: (4.5, 1.6), 3: (5.7, 1.65), 4: (7.6, 2.2), 5: (9.5, 2.75)},
        "cap": {2: (3.8, 2.0), 2.5: (4.5, 2.5), 3: (5.5, 3.0), 4: (7.0, 4.0), 5: (8.5, 5.0)}}
CORE = {2: 1.55, 2.5: 2.0, 3: 2.4, 4: 3.2, 5: 4.1}
WASHER = {2: (5, .3), 2.5: (6, .5), 3: (7, .5), 4: (9, .8), 5: (10, 1.0)}


def screw(d, length, origin, direction, group, where, into, head="cap", loc=None, washer=False):
    """origin: under the head (cap, button; below any washer) or on the head's face (csk). direction: where the tip points."""
    core = Pos(0, 0, length / 2) * Cylinder(CORE[d] / 2, length)
    if head == "csk":
        r = d * 1.0
        g = core + Pos(0, 0, (r - d / 2) / 2) * Cone(r, d / 2, r - d / 2)
        w = 0
    else:
        hd, hh = HEAD[head][d]
        w = washer if isinstance(washer, float) else WASHER[d][1] if washer else 0         # a number is the height of the stack
        g = Pos(0, 0, -w) * (core + Pos(0, 0, -hh / 2) * Cylinder(hd / 2, hh))
        if washer:
            g += Pos(0, 0, -w / 2) * (Cylinder(WASHER[d][0] / 2, w) - Cylinder(CORE[d] / 2, 2 * w))
    pl = Plane(origin=origin, z_dir=direction)
    place = Location(pl) if loc is None else loc * Location(pl)
    q = Plane(place)
    o = q.origin - q.z_dir * w
    FASTENERS.append(dict(size=f"M{d:g}", length=length, head=head, group=group, where=where, into=into, washer=washer,
                          origin=tuple(o), dir=tuple(q.z_dir)))
    add(f"F{len(FASTENERS):03d}", f"M{d:g}x{length:g} {head}", group, place * g, "steel", "steel", kind="fastener")


def nut(d, where, group, origin, direction, corner=(1, 0, 0)):
    af, high = {3: (5.5, 2.4), 5: (p.NUT5["af"], p.NUT5["h"])}[d]
    g = extrude(RegularPolygon(af / math.sqrt(3), 6), high) - Cylinder(d / 2 - .25, 10)
    n = sum(i.id[0] == "N" for i in ITEMS) + 1
    add(f"N{n:02d}", f"M{d} nut", group, Location(Plane(origin=origin, x_dir=corner, z_dir=direction)) * g, "steel", "steel", kind="fastener0", basis=where)


# --- cables -------------------------------------------------------------------------------------------------------
def wire(points, d, r=12.0):
    """Straight runs joined by tangent arcs. Returns (solid, length, smallest bend radius)."""
    pts = [Vector(*q[:3]) for q in points]
    keep = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b = pts[i] - keep[-1], pts[i + 1] - pts[i]
        if a.length > 1e-6 and b.length > 1e-6 and a.normalized().cross(b.normalized()).length > 1e-4:
            keep.append(pts[i])
    pts = keep + [pts[-1]]
    edges, start, r_min = [], pts[0], float("inf")
    for i in range(1, len(pts) - 1):
        u, v = (pts[i] - pts[i - 1]).normalized(), (pts[i + 1] - pts[i]).normalized()
        half = math.acos(max(-1.0, min(1.0, u.dot(v)))) / 2
        fa, fb = (0.95 if i == 1 else 0.48), (0.95 if i == len(pts) - 2 else 0.48)
        room = min(fa * (pts[i] - pts[i - 1]).length, fb * (pts[i + 1] - pts[i]).length)
        rr = min(r, room / math.tan(half))
        r_min = min(r_min, rr)
        tl = rr * math.tan(half)
        p0, p1 = pts[i] - u * tl, pts[i] + v * tl
        mid = pts[i] + (v - u).normalized() * (rr / math.cos(half) - rr)
        if (p0 - start).length > 1e-5:
            edges.append(Edge.make_line(start, p0))
        edges.append(Edge.make_three_point_arc(p0, mid, p1))
        start = p1
    edges.append(Edge.make_line(start, pts[-1]))
    path = Wire(edges)
    prof = Plane(origin=path @ 0, z_dir=path % 0) * Circle(d / 2)
    return sweep(prof, path=path, transition=Transition.ROUND), path.length, r_min


def harness(id, name, pts, d, color, ends, spec, extra=80):
    s, length, bend = wire(pts, d, r=max(5 * d, 8))
    add(id, name, "base", s, "petg", color, mass=length * d * d * math.pi / 4 * 2.6e-3, kind="wire", basis="estimate, 2.6 g/cm3 of copper and silicone")
    HARNESS.append(dict(id=id, name=name, route_mm=round(length), cut_mm=int(math.ceil((length * 1.1 + extra) / 10) * 10), od=d,
                        bend_mm=round(bend, 1), ends=ends, spec=spec))


# ================================================================================================================
def build_tower():
    add("P01", "Tower", "base", P.p01_tower(), "petg", "petg")
    add("P02", "Rear cover", "base", P.p02_cover(), "petg", "petg")
    for y, z in P.COVER_SCREWS:
        screw(3, 10, (p.TOWER_X - 3, y, z), (1, 0, 0), "base", "rear cover to tower", "M3 insert in P01", "csk")
    add("B18.1", "Bearing 6707, front", "base", P.bearing(p.B6707, p.B_FRONT), "steel", "alu", mass=16, basis="typical list value")
    add("B18.2", "Bearing 6707, central bench", "base", P.bearing(p.B6707, p.B_MID), "steel", "alu", mass=16, basis="typical list value")
    add("P18", "Central bench", "base", P.p18_central_bench(), "petg", "accent")
    add("P19", "Rear bench", "base", P.p19_rear_bench(), "petg", "accent")
    for i, name in ((1, "central"), (2, "rear")):
        for y, z in P.BENCH_SCREWS[i]:
            screw(4, 16, (p.BENCH[i] - p.BENCH_T, y, z), (1, 0, 0), "base", f"{name} bench to tower", "M4 insert in P01", "cap", washer=True)
    add("B07.1", "Bearing 6702, rear bench", "base", P.bearing(p.B6702, p.B_REAR), "steel", "alu", mass=4, basis="estimate")
    add("P20", "Bearing keeper", "base", P.p20_bearing_keeper(), "petg", "petg")
    for y, z in P.KEEP_SCREWS:
        screw(3, 8, (p.BENCH[2] - p.BENCH_T - p.KEEP["t"], y, z), (1, 0, 0), "base", "bearing keeper to rear bench", "M3 insert in P19", "csk")
    for i in (1, 2):
        T = motor_loc(i)
        add(f"P03.{i}", f"Cradle of motor {i}", "base", T * P.p03_cradle(), "petg", "petg")
        a, b = P.CRADLE_SCREW
        for sy in (-1, 1):
            screw(4, 16, (0, sy * a, b), (-1, 0, 0), "base", "cradle to tower, through the belt slot", "M4 insert in P01", "cap", loc=T * Pos(0, 0, 0), washer=True)
        add(f"B03.{i}s", f"Motor {i}, 5010 360 KV, stator", "base", T * P.motor_stator(), "steel", "motor", mass=46, basis="half of the listed 92 g")
        add(f"B03.{i}r", f"Motor {i}, 5010 360 KV, rotor", f"rotor{i}", T * P.motor_rotor(), "steel", "motor", mass=46, basis="half of the listed 92 g")
        ha, hb = p.MOTOR["hole_a"] / 2, p.MOTOR["hole_b"] / 2
        for y, z in ((ha, 0), (-ha, 0), (0, hb), (0, -hb)):
            screw(3, 12, (-p.CRADLE_T, y, z), (1, 0, 0), "base", "motor to cradle, two washers", "M3 thread of the motor", "button", loc=T, washer=1.0)
        add(f"P04.{i}", f"Pulley of motor {i}, 32 teeth", f"rotor{i}", T * P.p04_motor_pulley(), "petg", "accent")
        add(f"P12.{i}", f"Magnet cap of motor {i}", f"rotor{i}", T * P.p12_magnet_cap(), "petg", "accent")
        end = p.MOTOR["face"] + p.PULLEY_L
        for k in range(4):
            screw(3, 20, (end, *pol(p.MOTOR["bell_pcd"] / 2, 90 * k)), (-1, 0, 0), f"rotor{i}", "pulley and magnet cap to motor bell", "M3 thread of the bell", "csk", loc=T)
        add(f"B04.{i}", f"Magnet 6x2.5 of motor {i}", f"rotor{i}", T * cx(p.MAG[0], end - p.MAG_LIP - p.MAG[1], end - p.MAG_LIP), "ndfeb", "mag")
        chip = end + p.AIR_GAP
        add(f"B05.{i}", f"AS5048A board of motor {i}", "base", T * P.encoder_board(chip), "fr4", "pcb", mass=3, basis="estimate", kind="elec")
        add(f"P13.{i}", f"Encoder clip of motor {i}", "base", T * P.p13_encoder_clip(), "petg", "accent")
        for y, z in P.CLIP_SCREWS:
            screw(3, 8, (P.ARM_X[1] + p.ENC_PIN["plate"], y, z), (-1, 0, 0), "base", "encoder clip to cradle", "M3 insert in P03", "button", loc=T)
        s = -1 if i == 1 else 1
        add(f"B02.{i}", f"Belt 300 mm GT2 of motor {i}", "base", Rot(s * p.MOTOR_ANGLE, 0, 0) * P.belt(p.C_MOTOR, p.N_JOINT, p.N_MOTOR, p.BELT_X[i]), "rubber", "belt")


def build_arm():
    E = Pos(0, 0, -p.L1)
    # link 1
    add("P05", "Hollow shaft of link 1 with 120-tooth pulley", "link1", P.p05_quill(), "petg", "accent")
    add("B06.1", "O-ring 35x1, shoulder", "link1", P.oring(35, p.B_FRONT + p.B6707[2]), "rubber", "rubber")
    add("P21", "Stop ring of the hollow shaft", "link1", P.p21_hollow_stop(), "petg", "petg")
    add("B06.4", "O-ring 35x1, central bearing", "link1", P.oring(35, p.B_MID - p.ORING_LONG, p.ORING_LONG), "rubber", "rubber")
    for y, z in P.QUILL_SCREWS:
        screw(3, 8, (p.B_MID - p.ORING_LONG - p.STOP1["t"] + 1.9, y, z), (1, 0, 0), "link1", "stop ring to hollow shaft", "M3 insert in P05", "button")
    add("P07", "Case of link 1 with the elbow post", "link1", P.p07_link1(), "petg", "petg")
    for y, z in P.QUILL_SCREWS:
        screw(3, 10, (p.PAD_TOP - 1.9, y, z), (-1, 0, 0), "link1", "link 1 to its hollow shaft", "M3 insert in P05", "button")
    add("P08", "Lid of link 1", "link1", P.p08_lid(), "petg", "accent")
    for y, z in P.LID_SCREWS:
        screw(3, 10, (p.LID1, y, z), (-1, 0, 0), "link1", "lid to case of link 1", "M3 insert in P07", "csk")
    add("B07.2", "Bearing 6702, lid of link 1", "link1", P.bearing(p.B6702, p.B_LID), "steel", "alu", mass=4, basis="estimate")
    # inner shaft
    add("P06", "Inner shaft with 120-tooth pulley", "inner", P.p06_inner_shaft(), "petg", "accent")
    add("P16", "60-tooth pulley of the inner shaft", "inner", P.p16_pulley60(), "petg", "accent")
    x = p.B_REAR - p.ORING_GAP
    add("B06.2", "O-ring 15x1, inner shaft", "inner", P.oring(15, x), "rubber", "rubber")
    add("P22", "Stop cap of the inner shaft", "inner", P.p22_inner_stop(), "petg", "petg")
    x -= p.STOP2["t"]
    od, t = p.WASHER5
    add("B08", "Large washer M5x15x1.2, under the lock nut", "inner", ring(5.3, od, x - t, x), "steel", "steel")
    nut(5, "through the inner shaft", "inner", (x - t, 0, 0), (-1, 0, 0), corner=(0, 0, 1))
    screw(5, 100, (p.NOSE["web"], 0, 0), (-1, 0, 0), "inner", "through the inner shaft", "M5 lock nut", "cap", washer=p.WASHER5S[1])
    # elbow
    add("B12", "Belt 400 mm GT2 of the elbow", "link1", P.elbow_belt(), "rubber", "belt")
    build_idler()
    for n, xb in enumerate(p.EB, 1):
        add(f"B01.{n}", f"Bearing 6705 of the elbow, {'rear' if n == 1 else 'front'}", "link2", E * P.bearing(p.B6705, xb), "steel", "alu", mass=10, basis="typical list value")
    add("P09", "Link 2 with its 60-tooth pulley", "link2", P.p09_link2(), "petg", "accent")
    add("B06.3", "O-ring 25x1, elbow", "link1", E * P.oring(25, p.EB[1] + p.B6705[2]), "rubber", "rubber")
    add("P17", "Hub cap of the elbow", "link1", E * P.p17_elbow_cap(), "petg", "petg")
    screw(5, 30, (p.X_L2[1], 0, -p.L1), (-1, 0, 0), "link1", "through the elbow post", "M5 lock nut", "csk")
    nut(5, "through the elbow post", "link1", (p.POST["nut"], 0, -p.L1), (-1, 0, 0), corner=(0, 0, 1))


def build_idler():
    """Bearing on a spacer that slides in the back of link 1 and pushes the elbow belt inwards."""
    y, z, floor = p.idler_place(), P.IDLER_Z, p.TUB0 + p.TUB_FLOOR
    T = Pos(0, y, z)
    add("B16", "Round spacer M3x6 of the idler", "link1", T * ring(3.2, 6, floor, floor + 6), "alu", "alu")
    for n in (0, 1):
        add(f"B15.{n + 1}", "Shim 3x6x0.5 of the idler", "link1", T * ring(3, 6, floor + 6 + n / 2, floor + 6.5 + n / 2), "steel", "steel")
    add("B14", "Bearing 623, idler of the elbow belt", "link1", T * P.bearing((3.0, p.IDLER["d"], p.IDLER["w"]), floor + 7), "steel", "alu", mass=1.6, basis="typical list value")
    screw(3, 16, (floor + 11, y, z), (-1, 0, 0), "link1", "idler of the elbow belt", "M3 nut", "button")
    nut(3, "idler of the elbow belt", "link1", (p.TUB0 + 2.2, y, z), (-1, 0, 0), corner=(0, 1, 0))


# --- base ----------------------------------------------------------------------------------------------------------------
def build_base():
    add("P10", "Housing of the base", "base", P.p10_base(), "petg", "petg")
    add("P11", "Floor of the base", "base", P.p11_floor(), "petg", "petg")
    for x, y in P.TOWER_SCREWS:
        screw(4, 16, (x, y, p.DECK_Z - 7), (0, 0, 1), "base", "base to tower, from below", "M4 insert in P01", "cap", washer=True)
    for x, y in P.FEET:
        screw(4, 12, (x, y, p.FLOOR_Z - p.FLOOR_T), (0, 0, 1), "base", "floor to housing", "M4 insert in P10", "csk")


def build_electronics():
    z1 = p.FLOOR_Z
    x0, y0, z0 = P.PSU0
    zt = z0 + p.PSU[2]
    add_bought("E01", "Supply 24 V 5 A, Mean Well GST120A24-P1M", boards.supply(), Pos(x0, y0, z0), 575, "maker's data")
    add_bought("E01c", "Lead of the supply, 1.2 m, coiled", boards.coil(*P.COIL, 28, 29, zt + .3), Pos(), 0.1, "weight is in E01", "rubber")
    add_bought("E11", "DC socket 5.5x2.5 with screw terminals", boards.dc_socket(), Pos(*P.JACK0), 8, "estimate")
    for n, (x, high) in enumerate(zip(P.PSU_RAILS, (11, 12.8)), 1):       # two reusable straps: supply and coil, supply and plug
        ya, yb = y0 - 1.6, y0 + p.PSU[1] + 4.6
        st = bx(x + 9, x + 19, ya, yb, z1 + .3, zt + high + 1.5) - bx(x + 8, x + 20, ya + 1.5, yb - 1.5, z1 + 1.8, zt + high)
        add(f"H1{n}", "Hook-and-loop strap 10 mm", "base", st, "rubber", "grey", mass=3, basis="estimate")
    # drive: terminals up, capacitors down
    x0, y0, z0 = P.ODRIVE0
    add_bought("E02", "Motor drive, Makerbase XDrive 3.6", boards.xdrive(), Pos(x0, y0, z0), 110, "estimate", "fr4")
    for hx, hy in P.ODRIVE_HOLES:
        screw(3, 8, (x0 + hx, y0 + hy, z0 + 1.62), (0, 0, -1), "base", "ODrive to floor", "M3 insert in P11", "button")
    # computer with its CAN board on a stacking header; 3 mm of the pins stay free for four wires
    x0, y0, z0 = P.PI0
    turned = Pos(x0 + 85, y0 + 56, z0) * Rot(0, 0, 180)
    add_bought("E03", "Raspberry Pi 3 Model B", boards.raspberry_pi_3(), turned, 45, "maker's data", "fr4")
    for hx, hy in P.PI_HOLES:
        screw(2.5, 8, (x0 + hx, y0 + hy, z0 + boards.PI_T + .1), (0, 0, -1), "base", "Raspberry Pi to floor", "PETG hole of 2.2 mm", "button")
    zh = boards.PI_T + 2.6
    add_bought("E13", "Stacking header 2x20, long pins", boards.stacking_header(11.3), turned * Pos(32.5 - 25.4, 52.5 - 2.54, zh), 6, "estimate")
    add_bought("E04", "Waveshare RS485 CAN HAT, 65x30", boards.can_hat(), turned * Pos(0, 26, zh + 8.5 + 3 + 8.6), 20, "estimate", "fr4")
    # brake resistor on brass spacers, thermal cut-out on top
    x, y = P.RES0
    zr = z1 + 10
    for n, (hx, hy) in enumerate(boards.RESISTOR_HOLES, 1):
        add_bought(f"H0{n}", "Brass spacer M3x10", boards.spacer(), Pos(x + hx, y + hy, z1), 1.6, "estimate", "brass")
        screw(3, 5, (x + hx, y + hy, z1 - p.FLOOR_T + 1.9), (0, 0, 1), "base", "floor to brass spacer", "M3 brass spacer", "button")
        screw(3, 6, (x + hx, y + hy, zr + 2.5), (0, 0, -1), "base", "brake resistor to spacer", "M3 brass spacer", "button")
    add_bought("E05", "Brake resistor 2 ohm 50 W", boards.brake_resistor(), Pos(x, y, zr), 34, "estimate", "alu")
    add_bought("E06", "Thermal cut-out 80 C, KSD9700 type", boards.cut_out(), Pos(x, y, zr + 16.1), 3, "estimate", "steel")
    x, y = P.RELAY0
    add_bought("E07", "Relay JD2912 24 V 40 A with socket", boards.relay(), Pos(x, y + 8, z1 + .3), 45, "estimate")
    screw(4, 10, (x, y, z1 + 11.5), (0, 0, -1), "base", "relay to floor", "M4 insert in P11", "button", washer=True)
    x, y = P.BUCK0
    add_bought("E08", "Converter 24 V to 5 V, potted", boards.converter(), Pos(x, y, z1), 60, "estimate", "alu")
    x, y = P.STOP                                             # the contact block is clamped under the deck, the head above it
    button = [(Pos(0, 0, 0 if s.bounding_box().min.Z > 44 else -2.8) * s, c) for s, c in boards.stop_button()]
    add_bought("E09", "Stop button LAY37-11ZS, 22 mm", button, Pos(x, y, p.DECK_Z - 45), 70, "estimate")
    add_bought("E10", "Inline blade fuse holder with 7.5 A fuse", boards.fuse_holder(), Pos(*P.FUSE0), 15, "estimate")
    add_bought("E12", "Inrush limiter NTC 5D-20", boards.limiter(), Pos(*P.NTC0), 4, "estimate")


def build_cables():
    for id, name, pts, d, color, ends, spec in P.cable_routes():
        harness(id, name, pts, d, color, ends, spec)


def build_mount():
    """The base stands on two rails across. A printed cap on each rail end carries a rubber foot on a leg, so that the robot does not tip."""
    k = dict(kind="mount")
    rail = VSlotLinearRail("20x20", p.RAIL_L)
    rb = rail.bounding_box()
    r0 = Pos(0, 0, -(rb.min.Z + rb.max.Z) / 2) * rail
    a, h, d = p.PADS
    n = 0
    for m, x in enumerate(p.RAIL_X, 1):
        add(f"G01.{m}", "Rail 2020, 500 mm", "base", Pos(x, 0, p.RAIL_Z + 10) * Rot(90, 0, 0) * r0, "alu", "black", **k)
        for y in [b for a_, b in p.RAIL_BOLTS if a_ == x]:
            screw(5, 10, (x, y, p.FLOOR_Z), (0, 0, -1), "base", "floor to rail", "M5 T-nut", "button", washer=True)
        for side in (1, -1):
            n += 1
            front = m == 1
            T = Pos(x, side * p.RAIL_L / 2, p.RAIL_Z) * Rot(0, 0, 0 if side > 0 else 180)
            mirrored = front == (side < 0)                      # turned by 180 degrees, the leg points the other way
            add(f"P{15 if mirrored else 14}.{m}", "Foot on the rail" + (", mirrored" if mirrored else ""), "base", T * P.p14_foot(mirrored), "petg", "petg")
            q = T * Pos((-1 if mirrored else 1) * p.FOOT["reach"], p.FOOT["wall"] - 15, 0)
            add(f"G02.{n}", "Rubber foot 20.6 x 7.6 mm", "base", q * bx(-a / 2, a / 2, -a / 2, a / 2, -p.FOOT["wall"] + d - h, -p.FOOT["wall"] + d), "rubber", "black", mass=3, basis="estimate", **k)
            screw(5, 10, (0, -p.FOOT["screw"], 20 + p.FOOT["wall"]), (0, 0, -1), "base", "foot to rail", "M5 T-nut", "button", loc=T, washer=True)
            s = -1 if mirrored else 1                           # and from the side without the leg: no play in either direction
            screw(5, 10, (-s * (10 + p.FOOT["wall"]), -p.FOOT["screw2"], 10), (s, 0, 0), "base", "foot to rail", "M5 T-nut", "button", loc=T, washer=True)
    add("P23", "Crosspiece of the rails", "base", P.p23_crosspiece(), "petg", "petg")
    q = p.CROSS
    for x in p.RAIL_X:
        for y in (-q["bolt_y"], q["bolt_y"]):
            screw(5, 10, (x, y, p.RAIL_Z - q["plate"] + q["sink"]), (0, 0, 1), "base", "crosspiece to rail", "M5 T-nut", "button", washer=True)
    for y in (-q["screw_y"], q["screw_y"]):
        screw(4, 12, (sum(p.RAIL_X) / 2, y, p.FLOOR_Z), (0, 0, -1), "base", "floor to crosspiece", "M4 insert in P23", "button", washer=True)


def build_all():
    ITEMS.clear(), FASTENERS.clear(), HARNESS.clear()
    build_tower()
    build_arm()
    build_base()
    build_electronics()
    build_mount()
    build_cables()
    return ITEMS
