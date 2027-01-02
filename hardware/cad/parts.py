"""Every part of the robot. P = printed, B = bought. Bodies are built where they sit, with both links hanging.

Motor parts use a local frame: x = 0 on the motor's base face, +x along its shaft, +z towards the shoulder.
"""
import math
from functools import lru_cache

from build123d import (Axis, Box, Circle, Cone, Cylinder, Face, GridLocations, Location, Locations, Mode, Plane, Polygon,
                       PolarLocations, Polyline, Pos, Rectangle, RectangleRounded, RegularPolygon, Rot, SlotCenterToCenter, Solid,
                       Text, Vector, Wire, chamfer, extrude, fillet, make_face, revolve)

import boards
import params as p
from boards import PI_HOLES as PI_BOARD_HOLES, PI_LAN, PI_T, PI_USB, RESISTOR_HOLES

X = Axis.X


# --- helpers ---------------------------------------------------------------------------------------------
def cx(d, x0, x1, y=0.0, z=0.0):
    """Cylinder along x."""
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cylinder(d / 2, abs(x1 - x0))


def cy(d, y0, y1, x=0.0, z=0.0):
    return Pos(x, (y0 + y1) / 2, z) * Rot(90, 0, 0) * Cylinder(d / 2, abs(y1 - y0))


def cz(d, z0, z1, x=0.0, y=0.0):
    return Pos(x, y, (z0 + z1) / 2) * Cylinder(d / 2, abs(z1 - z0))


def bx(x0, x1, y0, y1, z0, z1):
    return Pos((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2) * Box(abs(x1 - x0), abs(y1 - y0), abs(z1 - z0))


def conex(d0, d1, x0, x1, y=0.0, z=0.0):
    """Cone along x, diameter d0 at x0 and d1 at x1 (x1 > x0)."""
    return Pos((x0 + x1) / 2, y, z) * Rot(0, 90, 0) * Cone(d0 / 2, d1 / 2, x1 - x0)


def slotx(d, x0, x1, ya, za, yb, zb):
    """Stadium-shaped prism along x between two centres."""
    ln = math.hypot(yb - ya, zb - za)
    s = cx(d, x0, x1, ya, za) + cx(d, x0, x1, yb, zb)
    if ln > 1e-6:
        s += (Pos((x0 + x1) / 2, (ya + yb) / 2, (za + zb) / 2)
              * Rot(math.degrees(math.atan2(zb - za, yb - ya)), 0, 0) * Box(abs(x1 - x0), ln, d))
    return s


def pol(r, deg):
    a = math.radians(deg)
    return r * math.cos(a), r * math.sin(a)


def along_x(sketch, x0, x1):
    """Extrudes a sketch, drawn with (y, z) as its axes, from x0 to x1."""
    return extrude(Plane(origin=(x0, 0, 0), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * sketch, x1 - x0)


def one(s):
    """The part must be one solid."""
    q = s.solids()
    assert len(q) == 1, f"{len(q)} solids"
    return q[0]


def motor_loc(i, x=None):
    """Placement of a motor's local frame in the tower. 1 = link 1, 2 = link 2."""
    a, s = math.radians(p.MOTOR_ANGLE), -1 if i == 1 else 1
    return (Pos(p.MOTOR_X[i] if x is None else x, s * p.C_MOTOR * math.sin(a), -p.C_MOTOR * math.cos(a))
            * Rot(s * p.MOTOR_ANGLE, 0, 0) * Rot(0, 0, 180))


@lru_cache(None)
def tooth_ring(n, width, slack=0.0):
    """GT2 pulley rim: 0.75 mm deep grooves with 0.555 mm radius; slack widens them for printing."""
    od = p.pitch_d(n) - 0.508
    r = 0.555 + slack
    s = Circle(od / 2)
    s -= PolarLocations(od / 2 - 0.75 + r, n) * Circle(r)
    s -= PolarLocations(od / 2, n) * Rectangle(1.5 - 2 * r, 2 * r)
    return extrude(s, width)


def rim(n, x0, x1, slack=0.05):
    return Pos(x0, 0, 0) * Rot(0, 90, 0) * tooth_ring(n, x1 - x0, slack)


def belt(c, n1, n2, xc):
    """Closed belt around n1 teeth at the origin and n2 teeth at z = -c. Exact pitch length, plain inside."""
    r1, r2 = p.pitch_d(n1) / 2, p.pitch_d(n2) / 2
    a = math.asin((r1 - r2) / c)

    def solid(off, x0, x1):
        ra, rb, ca, sa = r1 + off, r2 + off, math.cos(a), math.sin(a)
        pts = [(ra * ca, -ra * sa), (rb * ca, -c - rb * sa), (-rb * ca, -c - rb * sa), (-ra * ca, -ra * sa)]
        web = Solid.extrude(Face(Wire.make_polygon([Vector(x0, y, z) for y, z in pts], close=True)), Vector(x1 - x0, 0, 0))
        return cx(2 * ra, x0, x1) + cx(2 * rb, x0, x1, 0, -c) + web
    h = p.BELT_W / 2
    return solid(0.63, xc - h, xc + h) - solid(-0.254, xc - h - 1, xc + h + 1)


# --- bought mechanical parts -----------------------------------------------------------------------------------
def bearing(dims, x0):
    d, D, b = dims
    h = (D - d) / 2
    inner = cx(d + .5 * h, x0, x0 + b) - cx(d, x0 - 1, x0 + b + 1)
    outer = cx(D, x0, x0 + b) - cx(D - .5 * h, x0 - 1, x0 + b + 1)
    return inner + outer + (cx(D - .5 * h, x0 + .3, x0 + b - .3) - cx(d + .5 * h, x0 - 1, x0 + b + 1))


def ring(d, D, x0, x1):
    return cx(D, x0, x1) - cx(d, x0 - 1, x1 + 1)


def elbow_belt():
    """The 400 mm belt of link 1 with one span pushed inwards by the idler. Plain inside."""
    r, ri, c = p.pitch_d(60) / 2, p.IDLER["d"] / 2 + p.IDLER["back"], p.L1 / 2
    y = p.idler_place()
    a = math.asin((r + ri) / math.hypot(y, c)) - math.atan2(y, c)
    ca, sa = math.cos(a), math.sin(a)

    def solid(off, x0, x1):
        ra, rb = r + off, ri - off
        side = [(ra * ca, -ra * sa), (y - rb * ca, -c + rb * sa), (y - rb * ca, -c - rb * sa), (ra * ca, -p.L1 + ra * sa)]
        pts = [(-ra, 0), *side, (-ra, -p.L1)]
        web = Solid.extrude(Face(Wire.make_polygon([Vector(x0, v, z) for v, z in pts], close=True)), Vector(x1 - x0, 0, 0))
        return cx(2 * ra, x0, x1) + cx(2 * ra, x0, x1, 0, -p.L1) + web - cx(2 * rb, x0 - 1, x1 + 1, y, -c)
    x0, x1 = p.X_ELBOW - p.BELT_W / 2, p.X_ELBOW + p.BELT_W / 2
    return one(solid(.38, x0, x1) - solid(-.254, x0 - 1, x1 + 1))


def hexagon(af, x0, x1, y=0.0, z=0.0):
    """Hexagonal prism along x, two sides facing +y and -y."""
    return Pos(x0, y, z) * Rot(0, 90, 0) * extrude(RegularPolygon(af / math.sqrt(3), 6), x1 - x0)


def seat(dims, x, way, deep=.4):
    """Hole for a bearing pushed in towards `way` until its outer ring meets a step at x. Behind the step, room for the ring that turns."""
    d, D, b = dims
    return cx(D + p.FIT, x - way * (b + 20), x) + cx(D - 2 * p.LAND, x - way, x + way * deep)


def rim60():
    """60-tooth rim of the elbow belt with both flanges. The rear flange slopes, so that it prints upwards."""
    return conex(40, 37.2, p.PUL0 + .3, p.PUL0 + 1.7) + cx(40, p.PUL0, p.PUL0 + .31) + rim(60, p.PUL0 + 1.6, p.PUL1 - 1.4) + cx(40, p.PUL1 - 1.5, p.PUL1)


def oring(d, x0, gap=p.ORING_GAP):
    """O-ring drawn as the flat ring to which its gap presses it."""
    return ring(d, d + math.pi / 2 * p.ORING ** 2 / gap, x0, x0 + gap)


def motor_stator():
    m = p.MOTOR
    s = cx(m["base_d"], 0, m["base_l"]) + cx(15, m["base_l"], 9) + cx(43, 8.5, 16.2) - cx(9, 10, 19)
    for y, z in ((8, 0), (-8, 0), (0, 9.5), (0, -9.5)):
        s -= cx(3, -1, m["base_l"], y, z)
    return s - cx(4.2, -1, 20)


def motor_rotor():
    m = p.MOTOR
    c, f = m["cone_0"], m["face"]
    s = cx(m["d"], m["bell_0"], c) - cx(45, 4, c - .2)
    s += conex(m["d"], m["hub_d"], c, f)
    for k in range(5):
        s -= cx(9, c - 1, 30, *pol(17.8, 72 * k + 36))
    for k in range(4):
        s -= cx(3, c - 1, 30, *pol(m["bell_pcd"] / 2, 90 * k))
    return s + cx(m["shaft"], .2, m["l"])


def encoder_board(x_chip):
    """AS5048A board in the motor frame; the chip's face looks back at the magnet from x_chip. The pins of the clip pass through its two holes."""
    b = p.AS5048
    x0 = x_chip + b["chip_h"]
    s = cx(b["d"], x0, x0 + b["t"]) & bx(x0, x0 + b["t"], -b["w"] / 2, b["w"] / 2, -b["down"], 20)
    for sy in (-1, 1):
        s -= cx(b["hole_d"], x0 - 1, x0 + 3, sy * b["hole_y"], b["hole_z"])
    y, z0, z1, h = b["pwm"]
    s += (bx(x0 - h, x0, -y, y, z0, z1) & cx(b["d"] - .6, x0 - h, x0)) + bx(x0 - .3, x0, -3.9, 3.9, -7.2, -4.3)    # solder for the unused PWM cable, row of small pads
    for sy in (-1, 1):
        s += bx(x0 - .8, x0, sy * 3.2, sy * 4.5, 2.0, 3.9)                 # C1 and C2
    return s + bx(x_chip, x0, -2.5, 2.5, -2.2, 2.2) + bx(x0 - .5, x0, -2.2, 2.2, -3.3, 3.6)


# --- printed: tower -------------------------------------------------------------------------------------------------
CRADLE_SCREW = (12.0, -41.0)                  # +/- y and z of the two M4 in the motor frame
TOWER_SCREWS = [(-13.0, 57.0), (-13.0, -57.0), (-71.0, 57.0), (-71.0, -57.0)]
COVER_SCREWS = [(44.0, 37.0), (-44.0, 37.0), (57.0, -152.0), (-57.0, -152.0)]
BENCH_SCREWS = {1: [(59.5, 11.0), (-59.5, 11.0), (59.5, -22.0), (-59.5, -22.0)], 2: [(59.0, 26.0), (-59.0, 26.0), (59.5, -36.0), (-59.5, -36.0)]}
PIN = (10.0, 2.0)                             # round end of a post that sets the bench: diameter, height
CABLE_HOLE = (-64.0, -26.0, 18.0)             # x0, x1, half width


def outline(x0, x1, inset=0.0, r=22.0):
    """Tower outline: square at the foot, round at the top."""
    y, zt, zb = p.TOWER_Y - inset, p.TOP - inset, p.DECK_Z + (0 if inset == 0 else 6.0)
    s = bx(x0, x1, -y, y, zb, zt)
    return fillet([e for e in s.edges().filter_by(X) if e.center().Z > 0], r - inset)


def p01_tower():
    s = outline(p.TOWER_X, 0)
    s = chamfer(s.faces().sort_by(X)[-1].edges(), .8)
    inner = outline(p.TOWER_X - 1, -p.PLATE, p.WALL)
    s -= fillet(inner.faces().sort_by(X)[-1].edges(), 4)     # the pads of the cradles bend the plate where it meets the wall
    s += cx(p.HUB[0], p.HUB[1], -1) + conex(p.HUB[0], 65, -13, -p.PLATE) - cx(80, -20, p.HUB[1])
    for i in (1, 2):                                   # pads behind the cradles
        s += motor_loc(i, -p.PLATE) * bx(-1, p.PAD[i], -18, 18, -46.5, -14)
        a, b = (17, 34) if i == 1 else (-34, -17)      # on its outer side the pad runs on into the wall
        s += (motor_loc(i, -p.PLATE) * bx(-1, p.PAD[i], a, b, -46.5, -14)) & outline(p.TOWER_X, 0)
    for x, y in TOWER_SCREWS:                          # foot blocks
        s += bx(x - 7, x + 7, y - 6 if y > 0 else -66, 66 if y > 0 else y + 6, p.DECK_Z, p.DECK_Z + 14)
    for y, z in COVER_SCREWS:                          # the upper two hang from the roof, the lower two lean on the walls
        block = bx(p.TOWER_X, -3, y - 5, y + 5, z - 5, 44) if z > 0 else bx(p.TOWER_X, -3, y - 5 if y > 0 else -66, 66 if y > 0 else y + 5, z - 5, z + 5)
        s += block & outline(p.TOWER_X, 0)
    for i, places in BENCH_SCREWS.items():             # posts along the walls that carry the two benches
        for k, (y, z) in enumerate(places):
            a, b = (y - 5.5, 66) if y > 0 else (-66, y + 5.5)
            s += bx(p.BENCH[i], -3, a, b, z - 5.5, z + 5.5) & outline(p.TOWER_X, 0)
            if k in (0, 3):                            # two opposite ones end in a round pin: they set the bench, the screws only hold it
                s += cx(p.INSERT4 + 4.4, p.BENCH[i] - PIN[1], p.BENCH[i] + 1, y, z)
    # cuts
    D, b = p.B6707[1:]
    s -= cx(D - 2 * p.LAND, -60, 5) + cx(D + p.FIT, p.B_FRONT, 5)
    for i in (1, 2):
        for sy in (-1, 1):
            s -= motor_loc(i, -p.PLATE) * cx(p.INSERT4, p.PAD[i] - 8.2, p.PAD[i] + 1, sy * CRADLE_SCREW[0], CRADLE_SCREW[1])
        for y, z in BENCH_SCREWS[i]:
            s -= cx(p.INSERT4, p.BENCH[i] - 5, p.BENCH[i] + 11, y, z)
    for x, y in TOWER_SCREWS:
        s -= cz(p.INSERT4, p.DECK_Z - 1, p.DECK_Z + 10, x, y)
    for y, z in COVER_SCREWS:
        s -= cx(p.INSERT3, p.TOWER_X - 1, p.TOWER_X + 9, y, z)
    x0, x1, w = CABLE_HOLE
    s -= bx(x0, x1, -w, w, p.DECK_Z - 1, p.DECK_Z + 8)
    return one(s)


def bench(i):
    """Plate with a boss that carries the bearing in the plane of the belt. Printed on its rear face, boss up."""
    x1, x0 = p.BENCH[i], p.BENCH[i] - p.BENCH_T
    ys, zs = zip(*BENCH_SCREWS[i])
    s = bx(x0, x1, -65, 65, -28, 17) if i == 1 else bx(x0, x1, -65, 65, -33, 32) + bx(x0, x1, 53, 65, -42, 0) + bx(x0, x1, -65, -53, -42, 0)
    s &= outline(x0 - 1, x1 + 1, p.WALL + .5)
    if i == 1:
        s += cx(62, x0, x1)                             # full round about the bearing
    s = chamfer(s.faces().sort_by(X)[-1].edges(), 1)
    for y, z in BENCH_SCREWS[i]:
        s -= cx(p.D4, x0 - 1, x1 + 1, y, z)
    y, z = BENCH_SCREWS[i][0]
    s -= cx(PIN[0] + .15, x1 - PIN[1] - .3, x1 + 1, y, z)
    y, z = BENCH_SCREWS[i][3]
    s -= slotx(PIN[0] + .15, x1 - PIN[1] - .3, x1 + 1, y - .4, z, y + .4, z)         # long across, so that two pins never fight
    dims, xb, lip = (p.B6707, p.B_MID, p.LIP) if i == 1 else (p.B6702, p.B_REAR, 1.5)
    D, b = dims[1:]
    top = xb + b + lip
    s += cx(p.BOSS[i], x0 + 1, top) + conex(p.BOSS[i] + 4, p.BOSS[i], x1 - .5, x1 + 1.5)
    s -= cx(D + p.FIT, x0 - 1, xb + b) + cx(D - 2 * (1.25 if i == 1 else 1.05), x0 - 1, top + 1)
    if i == 2:                                          # inserts for the ring that keeps the bearing
        for y, z in KEEP_SCREWS:
            s -= cx(p.INSERT3, x0 - 1, x1 + 1, y, z)
    return one(s)


def p18_central_bench():
    return bench(1)


def p19_rear_bench():
    return bench(2)


KEEP_SCREWS = [pol(p.KEEP["pcd"] / 2, 90 + 120 * k) for k in range(3)]


def p20_bearing_keeper():
    """Ring behind the rear bearing: its collar presses on the outer ring only, the nut turns freely inside. Printed on its rear face."""
    k, x = p.KEEP, p.BENCH[2] - p.BENCH_T
    s = chamfer(cx(k["d"], x - k["t"], x).faces().sort_by(X)[0].edges(), .8) + cx(p.B6702[1] - .1, x - 1, p.B_REAR - .05)
    s -= cx(k["bore"], x - 9, x + 20)
    for y, z in KEEP_SCREWS:
        s -= cx(p.D3, x - 9, x + 1, y, z) + conex(6.8, p.D3, x - k["t"] - .01, x - k["t"] + 1.7, y, z)
    return one(s)


def p21_hollow_stop():
    """Ring screwed on the rear end of the hollow shaft: the shaft cannot come out forwards. Printed on its rear face."""
    k, x = p.STOP1, p.B_MID - p.ORING_LONG
    s = chamfer(cx(k["d"], x - k["t"], x).faces().sort_by(X)[0].edges(), .6) - cx(p.QUILL_BORE + 1.6, x - 9, x + 1)
    for y, z in QUILL_SCREWS:
        s -= cx(p.D3, x - 9, x + 1, y, z) + cx(6.4, x - 9, x - k["t"] + 1.9, y, z)
    return one(s)


def p22_inner_stop():
    """Cap on the rear end of the inner shaft, under a steel washer and a lock nut: it presses on the inner ring only. Printed flat."""
    x = p.B_REAR - p.ORING_GAP
    return one(cx(p.STOP2["d"], x - p.STOP2["t"], x) - cx(p.INNER["hole"], x - 9, x + 1))


def p02_cover():
    x0, x1 = p.TOWER_X - 3, p.TOWER_X
    s = outline(x0, x1)
    s = chamfer(s.faces().sort_by(X)[0].edges(), .8)
    for y, z in COVER_SCREWS:
        s -= cx(p.D3, x0 - 1, x1 + 1, y, z) + conex(6.8, p.D3, x0 - .01, x0 + 1.7, y, z)
    for z in range(-130, 15, 12):                      # vents
        s -= slotx(4, x0 - 1, x1 + 1, -28, z, 28, z)
    return one(s)


ENC_FRONT = p.MOTOR["face"] + p.PULLEY_L + p.AIR_GAP + p.AS5048["chip_h"]      # front of the encoder board, motor frame
ENC_REAR = ENC_FRONT + p.AS5048["t"]
ARM_X = (ENC_FRONT - 1.2, 47.0)               # the arm of the cradle that carries the encoder board
CLIP_SCREWS = [(-12.4, 3.0), (12.4, 3.0)]     # y, z of the two M3 of the encoder clip


def p03_cradle():
    """Holds one motor and the encoder board that looks at it. Printed on its side. Motor frame."""
    t, w = p.CRADLE_T, 18.0
    a0, a1 = ARM_X
    s = bx(-t, 0, -w, w, -46, 16) + bx(-t - 3.7, -t + 1, -w, w, -13.6, 16)      # thicker above the pad: the belt bends it here
    s += bx(-1, a1, -w, w, -34.5, -28)                  # column behind the bell
    s += bx(a0, a1, -w, w, -34.5, 11)                   # arm over the magnet
    s += bx(-1, 7, -w, w, -40, -34) - (Pos(7, 0, -40) * Rot(0, 90, 0) * Rot(90, 0, 0) * Cylinder(6, 50))
    s = fillet([e for e in s.edges().filter_by(Axis.Y) if (e.center().X < -t + .1 and abs(e.center().Z + 13.6) > .1) or e.center().X > a1 - .1], 1.5)
    s -= cx(6, -t - 5, 1)                                # rear end of the shaft
    ha, hb = p.MOTOR["hole_a"] / 2, p.MOTOR["hole_b"] / 2
    for y, z in ((ha, 0), (-ha, 0), (0, hb), (0, -hb)):   # base holes of the motor: two at 16 mm, two at 19 mm
        s -= cx(3.2, -t - 5, 1, y, z) + cx(7.4, -t - 5, -t, y, z)        # narrow, because these screws set the motor against the encoder
    a, b = CRADLE_SCREW
    for sy in (-1, 1):
        s -= slotx(p.D4, -t - 1, 1, sy * a, b - p.TRAVEL_IN + .5, sy * a, b + p.TRAVEL_OUT + .5)
        s -= slotx(10, 0, 12, sy * a, b - 2, sy * a, b + .3)              # seat of the washer
    s -= encoder_pocket(ENC_FRONT, a1 + 1)                 # for the board, from behind; its round edge centres the chip
    s -= encoder_window(a0 - 1, ENC_FRONT + 1)
    s -= bx(a0 - 1, ENC_FRONT + 1, -6.6, 6.6, -8, -2.6)    # and for the solder pads along the lower edge
    s -= bx(a0 - 1, a1 + 1, -4.5, 4.5, -11, -5)            # the wires pass below the board to its rear
    s -= bx(ENC_REAR + .4, a1 + 1, -2.6, 2.6, -40, 0)      # the cable leaves in this groove, tied through two slots
    for sy in (-1, 1):
        s -= bx(a0 - 1, a1 + 1, sy * 4.2, sy * 5.9, -22.0, -18.6)
    for y, z in CLIP_SCREWS:
        s -= cx(p.INSERT3, a1 - 6.5, a1 + 1, y, z)
    leads = bx(-1.8, 1, -4.5, 4.5, -30, -12.6)             # groove of the motor leads; its end is round, for the plate bends there
    s -= fillet([e for e in leads.edges().filter_by(Axis.Y) if e.center().X < -1 and e.center().Z > -13], 1.7)
    return one(s)


def encoder_pocket(x0, x1, fit=.1):
    """Room for the encoder board: its circle and its two flat sides, each `fit` mm larger."""
    e = p.AS5048
    return cx(e["d"] + 2 * fit, x0, x1) & bx(x0, x1, -e["w"] / 2 - fit, e["w"] / 2 + fit, -20, 20)


def encoder_window(x0, x1):
    """In front of the board: room for the chip, its two capacitors and the solder at the round end, and the holes for the pins of the clip."""
    e = p.AS5048
    s = bx(x0, x1, -4.9, 4.9, -6, 6.4) + bx(x0, x1, -4.2, 4.2, 6, 8.3)
    for sy in (-1, 1):
        s += cx(p.ENC_PIN["room"], x0, x1, sy * e["hole_y"], e["hole_z"])
    return s


def p13_encoder_clip():
    """Bridge behind the encoder board: two feet press the board into the pocket, and a pin on each foot passes through a hole of the board
    into the cradle. Printed on its back. Motor frame."""
    x, e, k = ARM_X[1], p.AS5048, p.ENC_PIN
    s = bx(x, x + k["plate"], -16.4, 16.4, -2.2, 8.2)
    s = fillet(s.edges().filter_by(X), 2)
    for sy in (-1, 1):
        y, end = sy * e["hole_y"], ENC_FRONT - .9
        s += bx(ENC_REAR - k["squeeze"], x + 1, sy * 4.4, sy * 6.8, -2.4, 4.6)      # too long on purpose: the bridge bends and holds without play
        s += cx(k["d"], end + .7, x, y, e["hole_z"]) + conex(k["d"] - .7, k["d"], end, end + .7, y, e["hole_z"])
    for y, z in CLIP_SCREWS:
        s -= cx(p.D3, x - 1, x + 4, y, z)
    return one(s)


def pulley_screws(L):
    """Four M3 countersunk through pulley and cap into the bell."""
    f = p.MOTOR["face"]
    c = None
    for k in range(4):
        y, z = pol(p.MOTOR["bell_pcd"] / 2, 90 * k)
        t = cx(p.D3 - .1, f - 1, f + L + 1, y, z) + conex(p.D3 - .1, 6.6, f + L - 1.65, f + L + .01, y, z)
        c = t if c is None else c + t
    return c


def p04_motor_pulley():
    """32 teeth without a rear flange: the magnet cap is the flange. Four M3x20 hold both to the bell. Motor frame."""
    f, L = p.MOTOR["face"], p.PULLEY_L
    c = f + 10.7
    s = cx(23, f, c - 3.7) + rim(32, c - 3.8, f + L - p.CAP_T)
    s -= cx(4.15, f - 1, f + 5.4) + pulley_screws(L)
    e, r = f + L - p.CAP_T, p.MAG_RIB                    # end of the pulley: a shallow round room with ribs that press on the magnet
    s -= cx(p.MAG[0] + .7, e - .6, e + 1)
    for k in range(r["n"]):
        s += Rot(360 / r["n"] * k, 0, 0) * bx(e - .7, f + L - p.MAG_LIP - p.MAG[1] + r["squeeze"], r["r"] - r["l"] / 2, r["r"] + r["l"] / 2, -r["w"] / 2, r["w"] / 2)
    return one(s)


def p12_magnet_cap():
    """Holds the magnet between its lip and the end of the pulley. Printed on its front face, magnet laid in from above."""
    f, L = p.MOTOR["face"], p.PULLEY_L
    x0, x1 = f + L - p.CAP_T, f + L
    s = conex(p.pitch_d(32) - .6, 23, x0, x0 + 1.5) + cx(23, x0 + 1.5, x1)
    s -= cx(p.MAG[0] + .2, x0 - 1, x1 - p.MAG_LIP) + cx(p.MAG[0] - 1, x0, x1 + 1)
    for k in range(3):                                   # three ribs that the magnet scrapes: it sits in the centre and does not turn
        s += Rot(120 * k + 45, 0, 0) * bx(x1 - p.MAG_LIP - 1.9, x1 - p.MAG_LIP, p.MAG[0] / 2 - .03, p.MAG[0] / 2 + .3, -.4, .4)
    s -= pulley_screws(L)
    return one(s)


def pulley120(xc, shaft, room, h):
    """120-tooth pulley round its own bearing: flat on its rear, six ribs in front, and in the rear a round room for the boss of a bench.
    shaft: radius in the middle; room: radius of the room; h: its depth at both walls. Its ceiling slopes by 45 degrees,
    so that it prints without supports."""
    r, xr, wall = p.pitch_d(120) / 2 - .254, xc - 5.0, room + 3.0
    s = cx(79, xr, xc - 3.6) + rim(120, xc - 3.7, xc + 3.4) + conex(2 * r - .1, 79, xc + 3.2, xc + 4.5) + cx(79, xc + 4.5, xc + 5)
    pocket = cx(2 * r - 7, xr + 3, xc + 9) - cx(2 * wall, xr, xc + 10)
    for k in range(6):
        pocket -= Rot(60 * k, 0, 0) * bx(xr, xc + 5, -1.3, 1.3, 0, 45)
    s = s - pocket
    top = max(h + 3.5, 10.0)
    s += cx(2 * wall, xr, xr + top) + conex(2 * wall, 2 * shaft, xr + top - .01, xr + top + .62 * (wall - shaft))
    m = (room - shaft) / 2
    hole = Polyline((shaft - 1, -1), (room, -1), (room, h), (room - m, h + m), (shaft, h), (shaft - 1, h), close=True)
    s -= Pos(xr, 0, 0) * Rot(0, 90, 0) * revolve(Plane.XZ * make_face(hole), Axis.Z)
    return s


QUILL_SCREWS = [pol(p.QUILL_PCD / 2, 45 + 90 * k) for k in range(4)]


def p05_quill():
    """Hollow shaft of link 1 with the 120-tooth pulley of motor 1. Printed pulley down, tube up. Both ends carry four inserts."""
    xr = p.BELT_X[1] - 5.0                                # rear face, level with the pulley
    d = p.B6707[0]
    s = pulley120(p.BELT_X[1], d / 2, 27.5, 7.6) + cx(d - p.JOURNAL, xr, p.QUILL_END) + cx(d + 2 * p.LAND, xr + 12, p.B_FRONT)
    s -= cx(p.QUILL_BORE, xr - 1, 20)
    for y, z in QUILL_SCREWS:
        s -= cx(p.INSERT3, p.QUILL_END - 9, 20, y, z) + cx(p.INSERT3, xr - 1, xr + 9, y, z)
    return one(s)


def p06_inner_shaft():
    """Inner shaft in one piece with the 120-tooth pulley of motor 2. Printed pulley down, shaft up; an M5 x 100 runs through it."""
    xc, q, d, b = p.BELT_X[2], p.INNER, p.B6702[0], p.B6702[2]
    xr = xc - 5.0
    s = pulley120(xc, q["body"] / 2, 15.0, 6.2) + cx(d - p.JOURNAL, xr, xr + 9) + cx(q["body"], p.B_REAR + b, q["step"]) + hexagon(q["hex"], 0, q["end"])
    return one(s - cx(q["hole"], xr - 1, 50))


def p16_pulley60(skin=0.0):
    """60-tooth pulley on the hexagon of the inner shaft, with the journal for the bearing in the lid. Printed on its front, hub up.
    The print has a skin across the hole of the screw, so that the seat of the washer bridges cleanly; the screw goes through it."""
    q, n, j = p.INNER, p.NOSE, p.B6702[0]
    s = rim60() + cx(19, q["step"] + 1.5, p.PUL0 + 1)
    s -= cx(29, 15.4, 40) + conex(26.6, 29, 14.2, 15.41) - cx(j - 1, 10, 40) - conex(j + 4.2, j, 14.2, 16.3)
    s += cx(j - p.JOURNAL, 13, p.PUL1) + cx(j + 1.8, 13, p.B_LID - .6)
    s -= hexagon(q["hex"] + p.FIT, 0, q["end"]) + cx(q["hole"], 0, 40) + cx(n["head"], n["web"], 40)
    if skin:
        s += cx(q["hole"] + 1, n["web"] - skin, n["web"])
    return one(s)


# --- printed: arm -----------------------------------------------------------------------------------------------------------
LID_SCREWS = [(8.0, -28.0), (-8.0, -28.0), (8.0, -104.0), (-8.0, -104.0)]
IDLER_Z = -p.L1 / 2


def stadium(r, x0, x1):
    return slotx(2 * r, x0, x1, 0, 0, 0, -p.L1)


def p07_link1():
    """Belt case of link 1, bolted to the quill, with the post on which link 2 turns. Printed on its flat back."""
    r1, r0, f1 = p.TUB_IN + p.TUB_W, p.TUB_IN, p.TUB0 + p.TUB_FLOOR
    s = stadium(r1, p.TUB0, p.LID0)
    s = chamfer(s.faces().sort_by(X)[0].edges(), .8)
    room = stadium(r0, f1, 40)
    s -= fillet(room.faces().sort_by(X)[0].edges(), 6)     # a pull at the elbow bends the walls where they meet the floor
    s += stadium(r0 + 1.2, p.LID0 - 2, p.LID0 + 1.2) - stadium(r0, f1, 40) - cx(2 * p.HEAD2[1] + 3, p.LID0, 40, 0, -p.L1)       # tongue in the lid's groove
    s -= slotx(7, f1, 20, p.IDLER["y0"], IDLER_Z, p.IDLER["y1"], IDLER_Z)                                  # flat seat for the idler's spacer
    s += cx(35, f1 - 1, p.PAD_TOP) + conex(47, 36, f1, f1 + 2.5)      # sloped foot: the pull at the tip bends the floor here
    for y, z in LID_SCREWS:
        s += cx(9, f1 - 1, p.LID0, y, z)
    for y0, y1, z0, z1 in ((-17.5, -9.6, -100, -33), (-6.4, 6.4, -100, -33), (9.6, 17.5, -100, -82), (9.6, 17.5, -58, -33)):       # thinner floor where little load passes
        s -= fillet(bx(f1 - 2.2, f1 + 1, y0, y1, z0, z1).edges().filter_by(X), 2)
    for y in (-8, 8):                                                                                         # webs between the screw posts
        s += bx(f1 - 1, p.LID0 - 5, y - 1.2, y + 1.2, -104, -28)
    s -= cx(p.B6707[0] + .1, p.TUB0 - 1, p.QUILL_END) + cx(22, 0, 20)
    s -= ring(p.B6707[0] + 2 * p.LAND + 1.5, 47.5, p.TUB0 - 1, p.TUB0 + .9)                                    # room in front of the ring that stands still
    for y, z in QUILL_SCREWS:
        s -= cx(p.D3, 0, 20, y, z) + cx(6.4, p.PAD_TOP - 1.9, 20, y, z)
    q, d = p.POST, p.B6705[0]                             # the post: its shoulder touches only the inner ring of the rear bearing
    post = conex(38, q["root"], f1, f1 + 4.2) + cx(q["root"], f1 - 1, p.EB[0]) + cx(d - p.JOURNAL, f1, q["top"])
    post = chamfer(post.faces().sort_by(X)[-1].edges(), .5)
    s += Pos(0, 0, -p.L1) * post
    s -= Pos(0, 0, -p.L1) * (cx(q["bore"], 0, 40) + hexagon(p.NUT5["af"] + .15, 0, q["nut"]))
    for y, z in LID_SCREWS:
        s -= cx(p.INSERT3, p.LID0 - 9, p.LID0 + 1, y, z)
    a, b = p.IDLER["y0"], p.IDLER["y1"]                          # slot of the idler; the groove behind it keeps the nut from turning
    s -= slotx(p.D3, 0, 20, a, IDLER_Z, b, IDLER_Z) + bx(0, p.TUB0 + 2.2, a - 3.3, b + 3.3, IDLER_Z - 2.8, IDLER_Z + 2.8)
    return one(s)


def p08_lid():
    """Front of link 1. Its boss reaches into the front pulley and holds the front end of the inner shaft in a bearing. It ends in an arc
    round the head of link 2. Printed on its outer face."""
    r1, D, b = p.TUB_IN + p.TUB_W, *p.B6702[1:]
    s = stadium(r1, p.LID0, p.LID1)
    s = chamfer(s.faces().sort_by(X)[-1].edges(), .8)
    s -= stadium(p.TUB_IN + 1.35, p.LID0 - 1, p.LID0 + 1.4) - stadium(p.TUB_IN - .15, p.LID0 - 2, p.LID0 + 2)
    s -= cx(2 * p.HEAD2[1] + 3, 0, 50, 0, -p.L1)
    s += cx(26, p.B_LID - .4, p.LID0 + 1) + conex(26, 30, p.LID0 - 1.2, p.LID0 + .8)
    s -= cx(D + p.FIT, 0, p.B_LID + b) + cx(D - 2.1, 0, 50)                # bearing from behind; the screw behind it takes its key from the front
    a, b = p.IDLER["y0"], p.IDLER["y1"]
    for sy in (-1, 1):                                   # the key reaches the idler through one opening, a tap on the belt goes through the other
        s -= slotx(7, 0, 50, sy * a, IDLER_Z, sy * b, IDLER_Z)
    for y, z in LID_SCREWS:
        s -= cx(p.D3, 0, 50, y, z) + conex(p.D3, 6.8, p.LID1 - 1.7, p.LID1 + .01, y, z)
    return one(s)


def p09_link2():
    """Link 2 in one piece with its 60-tooth pulley. It turns like a wheel on the post of the case. Printed on its front face."""
    x0, x1 = p.X_L2
    e, tip, r = -p.L1, -p.L1 - p.L2 + 9, 20.0
    s = cx(2 * p.HEAD2[1], p.HEAD2[0], x1, 0, e) + cx(18, x0, x1, 0, tip)
    a = math.asin((r - 9) / (e - tip))
    pts = [(r * math.cos(a), e - r * math.sin(a)), (9 * math.cos(a), tip - 9 * math.sin(a)),
           (-9 * math.cos(a), tip - 9 * math.sin(a)), (-r * math.cos(a), e - r * math.sin(a))]
    s += Solid.extrude(Face(Wire.make_polygon([Vector(x0, y, z) for y, z in pts], close=True)), Vector(x1 - x0, 0, 0))
    s = chamfer(s.faces().sort_by(X)[-1].edges(), 1)
    q = [(11.0, e - 31), (6.0, tip + 14), (-6.0, tip + 14), (-11.0, e - 31)]                                    # pocket at the back
    room = Solid.extrude(Face(Wire.make_polygon([Vector(x0 - 1, y, z) for y, z in q], close=True)), Vector(x1 - x0 - 1, 0, 0))
    room = fillet(room.edges().filter_by(X), 3)
    s -= fillet(room.faces().sort_by(X)[-1].edges(), 1.5)
    E = Pos(0, 0, e)
    s -= E * (cx(50, 0, x1 - 5.5) - cx(43, 0, x1 - 5.5) - bx(0, 40, -40, 40, -40, -8))        # lighter head, solid where the bar meets it
    s += E * (rim60() + cx(40, p.PUL1 - .5, p.X_L2[0] + 1))
    D, b = p.B6705[1:]
    s -= E * (cx(D - 2 * p.LAND, 0, 60) + cx(D + p.FIT, 0, p.EB[0] + b) + cx(D + p.FIT, p.EB[1], 60)) + cx(5.3, 0, 60, 0, tip)
    return one(s)


def p17_elbow_cap():
    """Hub cap of the elbow: the M5 through the post presses it on the end of the post, so link 2 cannot come off. Printed on its front."""
    q, d = p.POST, p.B6705[0]
    x = p.EB[1] + p.B6705[2] + p.ORING_GAP                # its rim keeps the O-ring on the inner ring of the bearing
    s = cx(d + 2 * p.LAND, x, p.X_L2[1]) + cx(d - .3, q["top"], x + 1)
    s = chamfer(s.faces().sort_by(X)[-1].edges(), .8)
    return one(s - cx(q["bore"], 0, 60) - conex(5.0, 10.4, p.X_L2[1] - 2.7, p.X_L2[1] + .01))


# --- printed: base ------------------------------------------------------------------------------------------------------------
CX, CY = p.BASE_X0 - p.BASE_D / 2, 0.0
FEET = [(p.BASE_X0 - 10, p.BASE_Y - 10), (p.BASE_X0 - 10, -p.BASE_Y + 10), (p.BASE_X0 - p.BASE_D + 9.5, p.BASE_Y - 9.5),
        (p.BASE_X0 - p.BASE_D + 9.5, -26.5)]
STOP = (-175.0, 70.0)                        # x, y of the stop button in the deck, behind the tower and far from the arm
PSU0 = (-210.0, -102.0, p.FLOOR_Z + 6)       # lowest corner of the supply
ODRIVE0 = (-152.0, -18.2, p.FLOOR_Z + 26)     # terminals up; 10 mm for the motor wires between them and the supply
ODRIVE_HOLES = boards.XDRIVE_HOLES
PI0 = (-208.6, 34.0, p.FLOOR_Z + 6)           # turned by 180 degrees: its sockets look to the rear, its header to the drive
PI_HOLES = [(85 - x, 56 - y) for x, y in PI_BOARD_HOLES]
COIL = (-162.0, -68.5)                       # middle of the coiled lead, on the supply
JACK0 = (-75.0, -73.0, PSU0[2] + p.PSU[2] + 6.4)
FUSE0 = (-19.5, -86.0, p.FLOOR_Z + 1.5)
TIES = [(-27.0, -12.0, 4.6, True), (-94.0, 13.0, 4.6, False), (-56.0, 97.0, 6.0, False)]      # bridges for cable ties: x, y, height, ties across y
RES0 = (-104.0, 60.0)
RELAY0 = (-72.0, 34.0)
BUCK0 = (-206.0, -16.0)                      # the converter stands on its short side


def slab(z0, z1, inset=0.0):
    return Pos(CX, CY, z0) * extrude(RectangleRounded(p.BASE_D - 2 * inset, 2 * (p.BASE_Y - inset), p.BASE_R - inset), z1 - z0)


def p10_base():
    """Housing of all electronics; the tower stands on it. Printed upside down."""
    zt, zb = p.DECK_Z, p.FLOOR_Z
    s = slab(zb, zt)
    s = chamfer(s.faces().sort_by(Axis.Z)[-1].edges(), 2)
    s = chamfer(s.faces().sort_by(Axis.Z)[0].edges(), .7)      # shadow line above the floor
    s -= slab(zb - 1, zt - p.DECK_T, p.BASE_W)
    for x, y in FEET:
        s += cz(12, zb, zt - 1, x, y)
    for y in (-57, 57):                                        # ribs under the tower
        s += bx(p.BASE_X0 - 2, -150, y - 1.5, y + 1.5, zt - 14, zt - 1)
    for x in (-13, -71):
        s += bx(x - 1.5, x + 1.5, -p.BASE_Y + 1, p.BASE_Y - 1, zt - 14, zt - 1)
    for x, y in TOWER_SCREWS:
        s += cz(13, zt - 9, zt - 1, x, y)
    for x, y in FEET:
        s -= cz(p.INSERT4, zb - 1, zb + 10, x, y)
    for x, y in TOWER_SCREWS:
        s -= cz(p.D4, zt - 20, zt + 1, x, y) + cz(9.5, zt - 20, zt - 7, x, y)
    x0, x1, w = CABLE_HOLE
    s -= bx(x0, x1, -w, w, zt - 20, zt + 1)
    rear = p.BASE_X0 - p.BASE_D
    s -= cz(22.4, zt - 10, zt + 1, *STOP)
    y, z = PSU0[1] + p.PSU[1] / 2, PSU0[2] + p.PSU[2] / 2                                                    # mains socket of the supply
    s -= window(rear, y, z, 46, 28, 4) + window(rear, y, z, 52, 34, 6, .8)
    yl, yu, zp = PI0[1] + 56 - PI_LAN, [PI0[1] + 56 - u for u in PI_USB], PI0[2] + PI_T                     # sockets of the computer
    s -= window(rear, yl, zp + 6.8, 17.6, 15.2, 1.5) + window(rear, (yl + yu[1]) / 2, zp + 7.6, yl - yu[1] + 25, 23.5, 4, .8)
    for y in yu:
        s -= window(rear, y, zp + 7.6, 16.6, 17.8, 1.5)
    for y, z, text in ((PSU0[1] + p.PSU[1] / 2, zb + 45, "100-240 V~"), (yl, zb + 32, "LAN"), (sum(yu) / 2, zb + 32, "USB")):
        s -= Plane(origin=(rear, y, z), x_dir=(0, -1, 0), z_dir=(-1, 0, 0)) * Pos(0, 0, -.6) * extrude(Text(text, 5.5), 2)
    for k in range(9):                                                                                       # vents
        for side in (-1, 1):
            s -= vent(CX + 12 * (k - 4), side * p.BASE_Y, zb + 31, zb + 63, False)
        s -= vent(rear, 12 * (k - 4), zb + 52, zb + 66, True)
    return one(s)


def window(x, y, z, wide, high, r, deep=5.0):
    """Rounded opening in the rear wall, or a recess of this depth."""
    return Plane(origin=(x - 1, y, z), x_dir=(0, 1, 0), z_dir=(1, 0, 0)) * extrude(RectangleRounded(wide, high, r), deep + 1)


def vent(x, y, z0, z1, rear):
    """Upright slot of 3 mm with round ends through a wall."""
    pl = Plane(origin=(x, y, (z0 + z1) / 2), x_dir=(0, 0, 1), z_dir=(1, 0, 0) if rear else (0, 1, 0))
    return pl * extrude(SlotCenterToCenter(z1 - z0 - 3, 3), 5, both=True)


def p11_floor():
    """Floor and holder of every electronic part."""
    z1 = p.FLOOR_Z
    s = slab(z1 - p.FLOOR_T, z1)
    s = chamfer(s.faces().sort_by(Axis.Z)[0].edges() + s.faces().sort_by(Axis.Z)[-1].edges(), .7)
    fr = slab(z1 - 1, z1 + 5, p.BASE_W + .3) - slab(z1 - 2, z1 + 6, p.BASE_W + 2.5)                              # rim that locates the housing
    for x, y in FEET:                                         # the rim gives way to the screw posts of the housing
        fr -= cz(14, z1, z1 + 9, x, y)
    for x, y in FEET[2:]:                                     # and runs round the rear ones, which carry the most
        fr += (cz(20, z1 - 1, z1 + 4, x, y) & slab(z1 - 1, z1 + 4, p.BASE_W + .3)) - cz(14, z1, z1 + 9, x, y)
    s += fr
    x0, y0, z0 = PSU0                                                                                           # supply on rails, held by two straps
    ym = y0 + p.PSU[1] / 2
    for x in PSU_RAILS:                                       # rail, lip, and a tunnel for the strap beside each rail
        s += bx(x, x + 8, y0 - .5, y0 + p.PSU[1] + 2.4, z1 - 1, z0) + bx(x, x + 8, y0 + p.PSU[1] + .4, y0 + p.PSU[1] + 2.8, z1 - 1, z0 + 14)
        s += bx(x + 7, x + 24, ym - 6, ym + 6, z1 - 1, z0) - bx(x + 8, x + 20, ym - 7, ym + 7, z1, z1 + 2.6)
    s += bx(x0 + p.PSU[0] + .4, x0 + p.PSU[0] + 3.4, y0 + 24, y0 + 50, z1 - 1, z0 + 10)
    x0, y0, z0 = ODRIVE0
    for hx, hy in ODRIVE_HOLES:
        s += cz(8.5, z1 - 1, z0, x0 + hx, y0 + hy) + conex_z(13, 8.5, z1, z1 + 4, x0 + hx, y0 + hy)
    x0, y0, z0 = PI0
    for hx, hy in PI_HOLES:
        s += cz(6.5, z1 - 1, z0, x0 + hx, y0 + hy)
    x, y = RELAY0
    s += bx(x - 6, x + 6, y - 6, y + 6, z1 - 1, z1 + 10)
    x, y, z = FUSE0                                           # bed of the fuse holder, with a tunnel for a cable tie
    s += bx(x - 5.5, x + 6.5, y + 3, y + 29, z1 - 1, z) - bx(x - 9, x + 9, y + 13.5, y + 18.5, z1 - .4, z - 0.0)
    s += bx(x + 7.2, x + 8.8, y + 3, y + 29, z1 - 1, z1 + 9) - bx(x + 6, x + 10, y + 13.5, y + 18.5, z1 - .4, z1 + 2)
    s += bx(x - 8.8, x - 7.2, y + 14.5 + 6, y + 29, z1 - 1, z1 + 9)
    x, y, _ = NTC0                                            # post of the current limiter; its leads are tied to the head
    s += bx(x - 4, x + 4, y - 3.5, y + 3.5, z1 - 1, z1 + 14) - bx(x - 5, x + 5, y - 2.2, y + 2.2, z1 + 8, z1 + 10)
    s += conex_z(14, 8, z1, z1 + 3, x, y)
    for x, y, h, along in TIES:                               # bridges for cable ties
        a, b = (7, 3.5) if along else (3.5, 7)
        s += bx(x - a, x + a, y - b, y + b, z1 - 1, z1 + h) - (bx(x - a + 2, x + a - 2, y - b - 1, y + b + 1, z1 + .2, z1 + h - 1.8) if along else bx(x - a - 1, x + a + 1, y - b + 2, y + b - 2, z1 + .2, z1 + h - 1.8))
    x, y = BUCK0
    b = p.BUCK
    s += bx(x - 2.4, x + b[2] + 2.8, y - 2.4, y + b[1] + 2.8, z1 - 1, z1 + 22) - bx(x - .2, x + b[2] + .4, y - .2, y + b[1] + .4, z1, z1 + 30)
    # holes
    for x, y in FEET:
        s -= cz(p.D4, z1 - 9, z1 + 9, x, y) + Pos(x, y, z1 - p.FLOOR_T + 1.15) * Cone(4.6, 2.25, 2.35)
    for x, y in p.RAIL_BOLTS:
        s -= cz(p.D5, z1 - 9, z1 + 9, x, y)
    for y in (-p.CROSS["screw_y"], p.CROSS["screw_y"]):
        s -= cz(p.D4, z1 - 9, z1 + 9, sum(p.RAIL_X) / 2, y)
    x0, y0, z0 = ODRIVE0
    for hx, hy in ODRIVE_HOLES:
        s -= cz(p.INSERT3, z0 - 9, z0 + 1, x0 + hx, y0 + hy)
    x0, y0, z0 = PI0
    for hx, hy in PI_HOLES:
        s -= cz(2.2, z0 - 9, z0 + 1, x0 + hx, y0 + hy)
    for hx, hy in RESISTOR_HOLES:
        s -= cz(p.D3, z1 - 9, z1 + 9, RES0[0] + hx, RES0[1] + hy) + cz(6.6, z1 - 9, z1 - p.FLOOR_T + 1.9, RES0[0] + hx, RES0[1] + hy)
    s -= cz(p.INSERT4, z1, z1 + 11, *RELAY0)
    for x in PSU_RAILS:                                       # room for the strap between the supply and the wall
        s -= bx(x + 8.2, x + 19.8, y0_wall() - 5, PSU0[1] - .1, z1, z1 + 9)
    for k in range(5):                                                                                          # air inlets under the drive
        s -= slotz(5, z1 - 9, z1 + 1, -130 + 24 * k, -16, -130 + 24 * k, 6)
    return one(s)


def conex_z(d0, d1, z0, z1, x, y):
    return Pos(x, y, (z0 + z1) / 2) * Cone(d0 / 2, d1 / 2, z1 - z0)


def slotz(d, z0, z1, xa, ya, xb, yb):
    return cz(d, z0, z1, xa, ya) + cz(d, z0, z1, xb, yb) + bx(xa - d / 2, xa + d / 2, ya, yb, z0, z1)


NTC0 = (-41.0, 62.0, p.FLOOR_Z + 42)         # check_limiter.py finds less than 15 mm to W7b and P11
PSU_RAILS = (PSU0[0] + 25, PSU0[0] + p.PSU[0] - 76.5)     # the second strap passes beside the screw of the crosspiece


def y0_wall():
    return -p.BASE_Y + p.BASE_W


def cable_routes():
    """id, name, points, outside diameter, colour, ends, wire."""
    z1 = p.FLOOR_Z
    top = z1 + 42
    zj = JACK0[2]
    zf = FUSE0[2] + 6.2
    ex, ey, port = ODRIVE0[0], ODRIVE0[1], boards.XDRIVE_PORTS
    zb = ODRIVE0[2] + 1.6                                # upper face of the drive
    zo, yt, xt = zb + 7.5, ey - boards.XDRIVE_OUT - 5.2, ex - boards.XDRIVE_OUT - 6      # wire holes of its terminals, room in front of them
    xa = ex + port["AUX"] - 4.65                         # one of the two holes of AUX
    yj, zs = ey + 48.5, zb + 9                           # sockets J3 and J4
    r = []

    def local(i, *pts):
        T = motor_loc(i)
        return [tuple((T * Pos(*q)).position) for q in pts]
    for i in (1, 2):                                     # motor 1 to M0 at the front, motor 2 to M1 behind it
        s = -1 if i == 1 else 1
        side = -1 if (motor_loc(i) * Pos(0, 10, 0)).position.Y * s > (motor_loc(i)).position.Y * s else 1      # towards the middle
        xd, xh, yh = (ex + port["M0"], -52, -6) if i == 1 else (ex + port["M1"], -34, 8)
        m = local(i, (4.5, side * 12, -18), (4.5, side * 21.5, -22), (4.5, side * 21.5, -46))
        r.append((f"W{i}", f"Phases of motor {i}", m + [(xh, yh, -140), (xh, yh, z1 + 59), (xd, -26, z1 + 59), (xd, yt, z1 + 52), (xd, yt, zo), (xd, yt + 5.5, zo)],
                  6.0, "wire", f"motor {i} | ODrive M{i - 1} A, B, C", "3 x 1.5 mm2 silicone"))
        xe = ex + boards.XDRIVE_J3(11 if i == 1 else 14)
        e = local(i, (45, 0, -6), (45, 0, -44))
        r.append((f"W{i + 2}", f"Encoder and thermistor of motor {i}", e + [(-60, s * 14.5, -140), (-60, s * 14.5, z1 + 66), (xe, yj - 6, z1 + 65), (xe, yj, z1 + 56), (xe, yj, zs)],
                  4.0, "blue", f"AS5048A and NTC of motor {i} | ODrive J3", "8 x 0.14 mm2 shielded"))
    zt = -190.0                                           # free height above the boards
    r += [
        ("W5", "24 V from the jack to the fuse", [(-36, -76.3, zj - 3), (-28, -78, zj - 3), (-23, -97, zj - 10), (-23, -98, z1 + 16), (-20.5, -97, zf), (-19.5, -91.5, zf)], 3.0, "red", "DC jack + | fuse holder", "1.5 mm2"),
        ("W6", "Fused 24 V to the relay and the stop button", [(-19.5, -50, zf), (-19.5, -44, zf), (-24, -36, z1 + 6.5), (-24, 60, z1 + 6.5), (-28, 97, z1 + 7.8), (-72, 97, z1 + 7.8), (-72, 91, z1 + 14)], 3.0, "red", "fuse holder | relay 30 (S1 to stop button 11 not modelled)", "1.5 mm2"),
        ("W7a", "Switched 24 V, relay to inrush limiter", [(-64, 90, z1 + 20), (-64, 97, z1 + 20), (-49, 97, z1 + 18), (-42, 88, z1 + 9), (-41, 76, z1 + 5.5), (-41, 69, z1 + 5.5)], 3.0, "red", "relay 87 | NTC 5D-20", "1.5 mm2"),
        ("W7b", "Switched 24 V, inrush limiter to ODrive", [(-38.8, 56.5, z1 + 5.5), (-40, 50, z1 + 6), (-42, 42, z1 + 14), (-42, 38, z1 + 60), (-50, 37, z1 + 68), (-140, 37, z1 + 68), (xt, 24, z1 + 68), (xt, ey + port["DC_plus"], z1 + 66), (xt, ey + port["DC_plus"], zo), (xt + 6.5, ey + port["DC_plus"], zo)], 3.0, "red", "NTC 5D-20 | ODrive DC +", "1.5 mm2"),
        ("W8", "0 V from the jack to the ODrive", [(-36, -69.7, zj - 3), (-30, -69, zj - 3), (-28, -56, zj), (-28, -44, z1 + 62), (-40, -36, z1 + 68), (-60, -30, z1 + 68), (-124, -9, z1 + 68), (-148, ey + port["DC_minus"], z1 + 60), (xt, ey + port["DC_minus"], z1 + 58), (xt, ey + port["DC_minus"], zo), (xt + 6.5, ey + port["DC_minus"], zo)], 3.0, "wire", "DC jack - | ODrive DC -", "1.5 mm2"),
        ("W9", "Brake resistor", [(RES0[0], 98, z1 + 18), (RES0[0] + 2, 101, z1 + 20), (-90, 101, z1 + 34), (-87, 80, z1 + 39), (-87, 40, z1 + 45), (-84, 10, z1 + 52.5), (xa, -14, z1 + 53), (xa, yt + 1.5, z1 + 53), (xa, yt, z1 + 47), (xa, yt, zo), (xa, yt + 5.5, zo)], 3.0, "orange", "resistor | ODrive AUX", "2 x 1 mm2"),
        ("W10", "Stop button and thermal cut-out to the relay coil", [(-159, 74, -190), (-140, 74, -190), (-128, 60, zt - 2), (RES0[0], 60, zt - 2), (RES0[0], 60, z1 + 33)], 2.5, "grey", "stop button 12 | cut-out (S3 to relay 86 not modelled)", "0.5 mm2"),
        ("W11", "Stop button to the Raspberry Pi", [(-159, 64, -190), (-150, 62, -190), (-150, 28, -194), (-179, 26, z1 + 40), (-179, 30, z1 + 22), (-179, 35.5, z1 + 20.2)], 2.5, "yellow", "stop button 13-14 | Pi pins 37 and 39", "2 x 0.25 mm2"),
        ("W12", "5 V for the Raspberry Pi", [(-197, 6, z1 + 64), (-197, 6, z1 + 72), (-190, 14, z1 + 71), (-180, 24, z1 + 62), (-150, 32, z1 + 61), (-124, 37, z1 + 60), (-121, 36, z1 + 50), (-121, 36, z1 + 25), (-123.5, 33.2, z1 + 20.5), (-130, 32.8, z1 + 20), (-135, 34.8, z1 + 20)], 2.5, "red", "converter | Pi pins 4 and 6", "0.75 mm2"),
        ("W13", "24 V for the converter", [(-27, -46, z1 + 12), (-30, -36, z1 + 6.5), (-30, 4, z1 + 6.5), (-40, 13, z1 + 6.5), (-128, 13, z1 + 6.5), (-150, 2, z1 + 6.5), (-172, -2, z1 + 8), (-177, -3, z1 + 30), (-177, -3, z1 + 70), (-190, -4, z1 + 75), (-203, -6, z1 + 72), (-203, -6, z1 + 64)], 3.0, "grey", "fuse holder and 0 V | converter", "0.75 mm2"),
        ("W14", "CAN", [(-130, 50, z1 + 44.5), (-130, 50, z1 + 54), (ex + boards.XDRIVE_J3(3.5), 40, z1 + 56), (ex + boards.XDRIVE_J3(3.5), yj, z1 + 50), (ex + boards.XDRIVE_J3(3.5), yj, zs)], 3.0, "yellow", "CAN HAT H, L | ODrive J3 pins 4, 3", "twisted pair 0.25 mm2"),
    ]
    return r


# --- printed: feet ------------------------------------------------------------------------------------------------------------
def p14_foot(mirrored=False):
    """Cap of a rail end with a leg and a pocket for a rubber foot. Printed as it stands.

    Frame: rail along y with its end at y = 0 and its underside at z = 0; the leg points to +x, or to -x when mirrored."""
    f, w = p.FOOT, p.FOOT["wall"]
    r, y0 = 10 + w, -f["depth"]
    s = bx(-r, r, y0, w, -w, 20 + w)
    plan = Polygon((0, y0), (f["reach"] + f["tip"], w - 30), (f["reach"] + f["tip"], w), (0, w), align=None)
    leg = Pos(0, 0, -w) * extrude(plan, 20 + 2 * w)
    side = make_face(Polyline((0, -w), (f["reach"] + f["tip"], -w), (f["reach"] + f["tip"], f["tip_h"] - w), (r + 6, 20 + w), (0, 20 + w), close=True))
    s += leg & (Pos(0, 50, 0) * Rot(90, 0, 0) * extrude(side, 120))
    s = fillet(s.edges().filter_by(Axis.Z).filter_by(lambda e: e.center().X > f["reach"] or e.center().X < -r + 1), 5)
    s = chamfer(s.faces().sort_by(Axis.Z)[0].edges(), .6)
    s -= bx(-10.2, 10.2, y0 - 1, 0, -.2, 20.2)
    s -= cz(p.D5, 19, 30, 0, -f["screw"]) + cx(p.D5, -30, -9, -f["screw2"], 10)
    a, _, d = p.PADS
    s -= bx(f["reach"] - a / 2 - .3, f["reach"] + a / 2 + .3, w - 15 - a / 2 - .3, w - 15 + a / 2 + .3, -w - 1, -w + d)
    s = one(s)
    return s.mirror(Plane.YZ) if mirrored else s


def p23_crosspiece():
    """Joins both rails to an H. A frame fills the gap between them, a saddle holds each rail from below and from outside.

    Its window stays under the air inlets of the floor. Printed as it stands, without supports."""
    q = p.CROSS
    x0, x1, zb, zt = p.RAIL_X[1], p.RAIL_X[0], p.RAIL_Z, p.RAIL_Z + 20
    e = 10 + q["gap"]
    s = bx(x0 - e - q["lip"], x1 + e + q["lip"], -q["half"], q["half"], zb - q["plate"], zb + q["lip_h"])
    s += bx(x0 + e, x1 - e, -q["half"], q["half"], zb, zt - q["gap"])
    s -= bx(x0 + e + q["wall"], x1 - e - q["wall"], -q["window"], q["window"], zb - 9, zt + 1)
    s = fillet(s.edges().filter_by(Axis.Z), 3)
    for x in (x0, x1):
        s -= bx(x - e, x + e, -99, 99, zb, zt + 1)
    s = chamfer(s.faces().sort_by(Axis.Z)[0].edges(), .8)
    for x in (x0, x1):
        for y in (-q["bolt_y"], q["bolt_y"]):
            s -= cz(p.D5, zb - 9, zb + 1, x, y) + cz(11.5, zb - 9, zb - q["plate"] + q["sink"], x, y)
    for y in (-q["screw_y"], q["screw_y"]):
        s -= cz(p.INSERT4, zt - 11, zt + 1, (x0 + x1) / 2, y)
    return one(s)


# --- test print -------------------------------------------------------------------------------------------------------------------
def coupon():
    """Print first: seats for the bearings 6702 and 6705, a stub of both printed shafts, the hexagon and its hole, both insert holes, the pocket of the encoder board."""
    s = bx(0, 7, 0, 122, 0, 40)
    s -= Pos(0, 14, 14) * (cx(p.B6702[1] + p.FIT, 2.5, 9) + cx(p.B6702[1] - 2 * p.LAND, -1, 9))
    s -= Pos(0, 47, 20) * (cx(p.B6705[1] + p.FIT, 2.5, 9) + cx(p.B6705[1] - 2 * p.LAND, -1, 9))
    s += Pos(0, 80, 14) * (cx(p.B6705[0] + 2 * p.LAND, 1, 8) + cx(p.B6705[0] - p.JOURNAL, 1, 12) + cx(p.B6702[0] - p.JOURNAL, 1, 16) + hexagon(p.INNER["hex"], 1, 22))
    s -= cx(p.INSERT3, -1, 9, 7, 33) + cx(p.INSERT4, -1, 9, 20, 33) + Pos(0, 73, 0) * hexagon(p.INNER["hex"] + p.FIT, -1, 9, 0, 32.5)
    s -= Pos(0, 110, 20) * (encoder_pocket(3, 9) + encoder_window(-1, 4))
    return one(s)
