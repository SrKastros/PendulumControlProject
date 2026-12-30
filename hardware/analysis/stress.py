"""Stress study of every loaded printed part. Usage: python stress.py P05 [P07 ...]    Writes results/stress_<part>.json

Load kinds and limits (skill pendulum-printed-structure): 30 MPa along the layers and 15 MPa across them,
divided by 2 for rare and short loads and by 5 for constant or repeated loads.
"""
import json
import math
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "cad"))
import params as p  # noqa: E402
import parts as P  # noqa: E402
from fem import Study  # noqa: E402



def smooth_rim(n, x0, x1, slack=0.0):
    """Toothed rims are studied as plain rims of the root diameter: less material, so a little on the safe side."""
    return P.cx(p.pitch_d(n) - .508 - 1.5, x0, x1)


P.rim = smooth_rim
LIMIT = dict(constant=(6.0, 3.0), rare=(15.0, 7.5))
T_SET, T_ELBOW = 10.0, 15.0            # N in each span of the motor belts and of the elbow belt
HAND = 20.0                           # N, a person pulls the tip of link 2: assumption
TORQUE = 0.43                         # N m at a joint, 5 A in the motor
R120, R32 = p.pitch_d(120) / 2, p.pitch_d(32) / 2
FE = TORQUE * 1e3 / R120              # working pull of the belt
A = math.radians(p.MOTOR_ANGLE)


def rr(x, y=0.0, z=0.0):
    return np.hypot(x[1] - y, x[2] - z)


def plane(k, v, tol=.02):
    return lambda x: abs(x[k] - v) < tol


def cyl(r, y=0.0, z=0.0, x0=-1e9, x1=1e9, tol=.12):
    return lambda x: (abs(rr(x, y, z) - r) < tol) & (x[0] > x0) & (x[0] < x1)


def zcyl(r, cx, cy, z0=-1e9, z1=1e9, tol=.12):
    return lambda x: (abs(np.hypot(x[0] - cx, x[1] - cy) - r) < tol) & (x[2] > z0) & (x[2] < z1)


def any_of(*f):
    return lambda x: np.logical_or.reduce([g(x) for g in f])


def both(*f):
    return lambda x: np.logical_and.reduce([g(x) for g in f])


ALL = (0, 1, 2)
S = {}


def study(name, part, up, sizes, fixed, cases, refine=(), skip=()):
    S[name] = dict(part=part, up=up, sizes=sizes, fixed=fixed, cases=cases, refine=refine, skip=skip)


PULL = HAND * (p.L1 + p.L2) / 24 / 2          # each of the two upper screws, whose lever to the lower edge is about 24 mm
# --- quill: the belt pulls the rim, the front end carries link 1 -------------------------------------------------
xc = p.BELT_X[1]
ins = P.QUILL_SCREWS
rim_side = both(lambda x: abs(x[0] - xc) < 3.0, lambda x: rr(x) > 36, lambda x: x[1] * -math.sin(A) + x[2] * -math.cos(A) < -5)
study("P05", P.p05_quill, (1, 0, 0), (4.0, 2.9),
      [(cyl(17.485, x0=p.B_FRONT, x1=p.B_FRONT + 5), (1, 2)), (cyl(17.485, x0=p.B_MID, x1=p.B_MID + 5), (1, 2)), (both(plane(0, p.BELT_X[1] - 5), lambda x: rr(x) < 17.6), (0,)),
       (any_of(*[cyl(2.1, y, z, x0=-3) for y, z in ins]), (1, 2))],
      [("belt tension and 5 A", "constant", [(rim_side, (0, -math.sin(A) * 2 * T_SET, -math.cos(A) * 2 * T_SET), (0, 0, 0)), (both(lambda x: abs(x[0] - xc) < 3, lambda x: rr(x) > 36), (0, 0, 0), (TORQUE * 1e3, 0, 0))]),
       (f"hand, {HAND:.0f} N sideways at the tip", "rare", [(any_of(*[cyl(2.1, y, z, x0=-3) for y, z in ins if z > 0]), (2 * PULL, 0, 0), (0, 0, 0)),
                                                              (both(plane(0, p.QUILL_END), lambda x: x[2] < -11), (-2 * PULL + HAND, 0, 0), (0, 0, 0))])],
      refine=[(-56, -32, -31, 31, -31, 31, 2.6), (-6, 6, -18, 18, -18, 18, 1.9)])

# --- link 1: case alone, then case and lid as one piece ----------------------------------------------------------------
heads = any_of(*[both(plane(0, p.PAD_TOP - 1.9), lambda x, y=y, z=z: rr(x, y, z) < 3.3) for y, z in ins], both(plane(0, p.QUILL_END), lambda x: rr(x) < 17.6))      # the screws keep the joint closed
arm_moment = HAND * p.L2
rear_seat, front_seat = (cyl(p.B6705[0] / 2 - p.JOURNAL / 2, 0, -p.L1, x0=x - .1, x1=min(x + 4.1, p.POST["top"])) for x in p.EB)
shoulder = both(plane(0, p.EB[0]), lambda x: rr(x, 0, -p.L1) < p.POST["root"] / 2 + .1)
pair = arm_moment / (p.EB[1] - p.EB[0])                             # both bearings share the moment as a pair of forces
near = (p.EB[1] + 2 - p.X_ELBOW) / (p.EB[1] - p.EB[0])              # share of the belt pull on the rear bearing


def link1_bonded():
    """Case and lid as one piece all round the seam: the lid's best help. The case alone is the other bound."""
    return P.p07_link1().fuse(P.p08_lid()).solids()[0]


Q_REAR, Q_FRONT = p.B_REAR + 2, p.B_LID + 2
LID_PULL = 2 * T_ELBOW * (p.X_ELBOW - Q_REAR) / (Q_FRONT - Q_REAR)        # the front end of the inner shaft hangs in the lid
lid_seat = cyl((p.B6702[1] + p.FIT) / 2, x0=p.B_LID, x1=p.B_LID + 4)
link1_cases = [("belt tension", "constant", [(rear_seat, (0, 0, 2 * T_ELBOW * near), (0, 0, 0)), (front_seat, (0, 0, 2 * T_ELBOW * (1 - near)), (0, 0, 0))]),
               (f"hand, {HAND:.0f} N sideways at the tip, arm straight", "rare", [(shoulder, (HAND, 0, 0), (0, 0, 0)), (rear_seat, (0, 0, -pair), (0, 0, 0)), (front_seat, (0, 0, pair), (0, 0, 0))]),
               (f"hand, {HAND:.0f} N sideways at the tip, elbow at 90 degrees", "rare", [(shoulder, (HAND, 0, 0), (0, 0, 0)), (rear_seat, (0, pair, 0), (0, 0, 0)), (front_seat, (0, -pair, 0), (0, 0, 0))]),
               (f"hand, {HAND:.0f} N in the plane of the arm", "rare", [(front_seat, (0, HAND, 0), (0, 0, 0))])]
# finer at the foot of the post and at the foot of the side walls
LINK1 = [(3, 13, -19, 19, -159, -120, 1.8), (3, 12, -24, 24, -24, 24, 1.8), (6, 13, 20, 28, -12, 6, 1.3), (6, 13, -28, -20, -12, 6, 1.3)]
study("P07", P.p07_link1, (1, 0, 0), (4.0, 2.9), [(heads, ALL)], link1_cases, refine=LINK1)
both_cases = [(link1_cases[0][0], "constant", [*link1_cases[0][2], (lid_seat, (0, 0, -LID_PULL), (0, 0, 0))]), *link1_cases[1:]]
study("P07+P08", link1_bonded, (1, 0, 0), (4.2, 3.1), [(heads, ALL)], both_cases, refine=LINK1)
study("P08", P.p08_lid, (-1, 0, 0), (2.4, 1.7), [(any_of(*[cyl(p.D3 / 2, y, z) for y, z in P.LID_SCREWS]), ALL), (both(plane(0, p.LID0), lambda x: x[2] > 0, lambda x: rr(x) > 25.4), (0,))],
      [("belt tension; four screws, and the rim leans on the case", "constant", [(lid_seat, (0, 0, -LID_PULL), (0, 0, 0))])])

# --- link 2 -------------------------------------------------------------------------------------------------------------------
e, tip = -p.L1, -p.L1 - p.L2
tip_side = both(lambda x: x[2] < tip + 9.5, lambda x: rr(x, 0, tip + 9) > 8.8)
ro = p.B6705[1] / 2 + p.FIT / 2
rings = any_of(cyl(ro, 0, e, x0=p.EB[0], x1=p.EB[0] + 4), cyl(ro, 0, e, x0=p.EB[1], x1=p.EB[1] + 4))


def teeth(z):
    return both(lambda x: abs(x[0] - p.X_ELBOW) < 3, lambda x: abs(rr(x, 0, z) - 18.09) < .15)


study("P09", P.p09_link2, (-1, 0, 0), (3.2, 2.3), [(rings, ALL)],
      [(f"hand, {HAND:.0f} N sideways at the tip", "rare", [(tip_side, (HAND, 0, 0), (0, 0, 0))]),
       (f"hand, {HAND:.0f} N across the tip in the plane", "rare", [(tip_side, (0, HAND, 0), (0, 0, 0))]),
       ("belt tension and 5 A, link blocked at the tip", "constant", [(tip_side, (0, TORQUE * 1e3 / p.L2, 0), (0, 0, 0)), (teeth(e), (0, 0, 2 * T_ELBOW), (TORQUE * 1e3, 0, 0))])],
      refine=[(27.7, 37.7, -20, 20, -172, -155, 1.4), (27.7, 35.7, -8, 8, -231, -223, .8)])

# --- motor pulley and 120-tooth pulley of motor 2 ---------------------------------------------------------------------------
f0, c0 = p.MOTOR["face"], p.MOTOR["face"] + 10.7
study("P04", P.p04_motor_pulley, (1, 0, 0), (1.6, 1.15), [(plane(0, f0), ALL)],
      [("belt tension and 5 A", "constant", [(both(lambda x: abs(x[0] - c0) < 3, lambda x: rr(x) > 8.4, lambda x: x[2] < 0), (0, 0, 2 * T_SET + FE), (0, 0, 0)),
                                             (both(lambda x: abs(x[0] - c0) < 3, lambda x: rr(x) > 8.4), (0, 0, 0), (TORQUE * 1e3 / p.RATIO, 0, 0))])])
x2 = p.BELT_X[2]
jr = p.B6702[0] / 2 - p.JOURNAL / 2
sides = both(lambda x: (x[0] > p.INNER["step"] + 1.6) & (x[0] < p.INNER["end"] - .1), lambda x: (rr(x) > 6.1) & (rr(x) < 7.3))      # of the hexagon
study("P06", P.p06_inner_shaft, (1, 0, 0), (4.0, 2.9),
      [(cyl(jr, x0=p.B_REAR, x1=p.B_REAR + 4), (1, 2)), (sides, (1, 2)), (both(plane(0, x2 - 5), lambda x: rr(x) < 8), (0,))],
      [("belt of motor 2 and 5 A", "constant", [(both(lambda x: abs(x[0] - x2) < 3, lambda x: rr(x) > 36, lambda x: x[2] < -5), (0, 0, -2 * T_SET), (0, 0, 0)),
                                           (both(lambda x: abs(x[0] - x2) < 3, lambda x: rr(x) > 36), (0, 0, 0), (TORQUE * 1e3, 0, 0))])],
      refine=[(-76, -58, -19, 19, -19, 19, 1.8), (2, 13, -8, 8, -8, 8, 1.1)])
study("P16", P.p16_pulley60, (-1, 0, 0), (2.0, 1.4), [(sides, ALL), (cyl(jr, x0=p.B_LID, x1=p.PUL1), (1, 2))],
      [("belt tension and 5 A", "constant", [(both(teeth(0), lambda x: x[2] > 0), (0, 0, -2 * T_ELBOW), (0, 0, 0)), (teeth(0), (0, 0, 0), (TORQUE * 1e3, 0, 0))])])

# --- benches: four screws hold the plate, the bearing pulls at the boss -------------------------------------------------------------
couple = HAND * (p.L1 + p.L2) / (p.B_FRONT - p.B_MID)              # share of the central bearing when somebody pulls at the tip
for i, name, r_, x0, b_ in ((1, "P18", (p.B6707[1] + p.FIT) / 2, p.B_MID, 5), (2, "P19", (p.B6702[1] + p.FIT) / 2, p.B_REAR, 4)):
    seat, s_ = cyl(r_, x0=x0, x1=x0 + b_), -1 if i == 1 else 1
    F = 2 * T_SET + FE
    lip = both(plane(0, x0 + b_), lambda x, r_=r_: rr(x) < r_ + .1)
    cases = [("belt tension and 5 A", "constant", [(seat, (0, s_ * F * math.sin(A), -F * math.cos(A)), (0, 0, 0))]),
             ("somebody pulls the shaft out with 100 N", "rare", [(lip, (100.0, 0, 0), (0, 0, 0))])]
    if i == 1:
        cases += [(f"hand, {HAND:.0f} N forward at the tip, arm up", "rare", [(seat, (0, 0, -couple), (0, 0, 0))]), (f"hand, {HAND:.0f} N forward at the tip, arm level", "rare", [(seat, (0, -couple, 0), (0, 0, 0))])]
    study(name, (P.p18_central_bench, P.p19_rear_bench)[i - 1], (1, 0, 0), (3.4, 2.4), [(any_of(*[cyl(p.D4 / 2, y, z) for y, z in P.BENCH_SCREWS[i]]), ALL)], cases)
# --- cradle: the belt pulls the motor 32 mm in front of the plate -----------------------------------------------------------------
a, b = P.CRADLE_SCREW
arm = p.MOTOR["face"] + 10.7
study("P03", P.p03_cradle, (0, 1, 0), (3.6, 2.6),
      [(both(plane(0, 0), lambda x: (np.hypot(abs(x[1]) - a, x[2] - b) < 4.5)), ALL), (both(plane(0, -p.CRADLE_T), lambda x: (x[2] > -19) & (x[2] < -13.6)), (0,))],
      [("belt tension", "constant", [(both(plane(0, 0), lambda x: rr(x) < 12.4), (0, 0, 2 * T_SET), (0, -2 * T_SET * arm, 0))]),
       ("belt tension and 5 A", "constant", [(both(plane(0, 0), lambda x: rr(x) < 12.4), (0, 0, 2 * T_SET + FE), (TORQUE * 1e3 / p.RATIO, -(2 * T_SET + FE) * arm, 0))])],
      refine=[(-12, 1, -14, 14, -14, 14, 2.4), (-4, 1, -7, 7, -16, -10, .8)])

# --- tower ------------------------------------------------------------------------------------------------------------------------------
feet = any_of(*[zcyl(p.INSERT4 / 2, x, y, z0=p.DECK_Z, z1=p.DECK_Z + 9) for x, y in P.TOWER_SCREWS])
fs = both(lambda x: abs(rr(x) - (22 + p.FIT / 2)) < .1, lambda x: x[0] > p.B_FRONT)
bs = {i: any_of(*[cyl(p.INSERT4 / 2, y, z, x1=p.BENCH[i] + 11) for y, z in P.BENCH_SCREWS[i]]) for i in (1, 2)}      # inserts of the posts that carry the benches


def pad(i):
    T = P.motor_loc(i, -p.PLATE)
    c = [(T * P.Pos(p.PAD[i] - 4, s * a, b)).position for s in (-1, 1)]
    return any_of(*[cyl(p.INSERT4 / 2, q.Y, q.Z, tol=.12, x1=-6) for q in c])


def pad_loads():
    """The belt pulls the motor 32 mm in front of its cradle: the bolts pull at the bottom of the pad, its top edge is pressed."""
    out = []
    for i, s in ((1, -1), (2, 1)):
        F = 2 * T_SET + FE
        up = np.array([0, -s * math.sin(A), math.cos(A)])
        N = F * (p.CRADLE_T + arm + 4) / (abs(b) - 16.5)
        T = P.motor_loc(i, -p.PLATE)
        o, face = T.position, -p.PLATE - p.PAD[i]
        edge = both(plane(0, face), lambda x, o=o, up=up, s=s: (abs((x[1] - o.Y) * up[1] + (x[2] - o.Z) * up[2] + 16.5) < 2.6)
                    & (abs((x[1] - o.Y) * up[2] - (x[2] - o.Z) * up[1]) < 18.1))
        out += [(pad(i), tuple(up * F + np.array([-N, 0, 0])), (0, 0, 0)), (edge, (N, 0, 0), (0, 0, 0)), (bs[i], tuple(-up * F * .95), (0, 0, 0))]
    return out


study("P01", P.p01_tower, (1, 0, 0), (7.0, 5.0), [(feet, ALL)],
      [("belt tension and 5 A, both motors", "constant", pad_loads()),
       (f"hand, {HAND:.0f} N forward at the tip, arm up", "rare", [(fs, (HAND, 0, couple), (0, 0, 0)), (bs[1], (0, 0, -couple), (0, 0, 0))]),
       (f"hand, {HAND:.0f} N to the side at the shoulder", "rare", [(fs, (0, HAND, 0), (TORQUE * 1e3, 0, 0))])],
      refine=[(-14, 1, -34, 34, -34, 34, 4.0), (-14, 0, 40, 68, -105, -70, 1.8), (-14, 0, -68, -40, -105, -70, 1.8), (-14, -3, -12, 12, 20, 33, 1.8)])

# --- base --------------------------------------------------------------------------------------------------------------------------------------
housing_feet = any_of(*[zcyl(p.INSERT4 / 2, x, y, z0=p.FLOOR_Z, z1=p.FLOOR_Z + 10) for x, y in P.FEET])
heads10 = [both(plane(2, p.DECK_Z - 7), lambda x, q=q: np.hypot(x[0] - q[0], x[1] - q[1]) < 4.8) for q in P.TOWER_SCREWS]
over = HAND * (p.L1 + p.L2 - p.DECK_Z) / 58.0 / 2
ring_stop = both(plane(2, p.DECK_Z), lambda x: np.hypot(x[0] - P.STOP[0], x[1] - P.STOP[1]) < 25)
study("P10", P.p10_base, (0, 0, 1), (7.0, 5.0), [(housing_feet, ALL), (both(plane(2, p.FLOOR_Z), lambda x: x[2] < p.FLOOR_Z + .1), (2,))],
      [(f"hand, {HAND:.0f} N forward at the tip, arm up", "rare", [(heads10[k], (HAND / 4, 0, over if P.TOWER_SCREWS[k][0] < -40 else -over), (0, 0, 0)) for k in range(4)]),
       ("stop button pressed with 60 N", "rare", [(ring_stop, (0, 0, -60), (0, 0, 0))])],
      refine=[(-80, -4, -64, 64, -175, -159, 4.5)])

# somebody holds the rails down and pulls: the tower pulls at the four screws of the floor or presses on its edge
bolts = any_of(*[both(plane(2, p.FLOOR_Z), lambda q, x=x, y=y: np.hypot(q[0] - x, q[1] - y) < 5) for x, y in p.RAIL_BOLTS])
cone = [both(lambda x: x[2] < p.FLOOR_Z - .5, lambda x, q=q: np.hypot(x[0] - q[0], x[1] - q[1]) < 4.5, lambda x: x[2] > p.FLOOR_Z - 3.9) for q in P.FEET]
top = plane(2, p.FLOOR_Z)
front, rear = both(top, lambda x: x[0] > -8), both(top, lambda x: x[0] < -209)
left, right = both(top, lambda x: x[1] < -101), both(top, lambda x: x[1] > 101)
tilt = HAND * (p.L1 + p.L2 - p.FLOOR_Z)
fx = tilt / 200 / 2                                              # two screws, about 200 mm from the edge that is pressed
study("P11", P.p11_floor, (0, 0, 1), (6.0, 4.3), [(bolts, ALL)],
      [(f"hand, {HAND:.0f} N forward at the tip, arm up", "rare", [(cone[2], (0, 0, fx), (0, 0, 0)), (cone[3], (0, 0, fx), (0, 0, 0)), (front, (0, 0, -2 * fx), (0, 0, 0))]),
       (f"hand, {HAND:.0f} N backward at the tip, arm up", "rare", [(cone[0], (0, 0, fx), (0, 0, 0)), (cone[1], (0, 0, fx), (0, 0, 0)), (rear, (0, 0, -2 * fx), (0, 0, 0))]),
       (f"hand, {HAND:.0f} N to the right at the tip, arm up", "rare", [(cone[1], (0, 0, fx * .75), (0, 0, 0)), (cone[3], (0, 0, fx * 1.25), (0, 0, 0)), (right, (0, 0, -2 * fx), (0, 0, 0))]),
       (f"hand, {HAND:.0f} N to the left at the tip, arm up", "rare", [(cone[0], (0, 0, fx), (0, 0, 0)), (cone[2], (0, 0, fx), (0, 0, 0)), (left, (0, 0, -2 * fx), (0, 0, 0))])],
      refine=[(-26, 0, 86, 108, -250, -244, 2.5), (-26, 0, -108, -86, -250, -244, 2.5), (-216, -150, 70, 108, -250, -244, 3.0), (-216, -150, -90, -15, -250, -244, 3.0),
              (-216, -208, -33, -20, -249, -240, 1.2), (-170, -150, -98, -66, -249, -241, 1.6), (-170, -150, 70, 90, -250, -244, 1.6)])

# the robot stands on the legs of its feet, so each rail twists: its outer edge presses on the floor and its screws pull
WEIGHT = 44.5                                                    # N, the whole robot with solid prints
wall = any_of(cone[0], cone[1], cone[2], cone[3])
rim_top = both(top, lambda x: (x[0] > -5) | (x[0] < -211) | (abs(x[1]) > 103))


def twist(rail, load):
    """Forces of one rail on the floor when its two feet carry this load."""
    x = p.RAIL_X[rail]
    edge = x + (10 if rail == 0 else -10)
    press = load * p.FOOT["reach"] / 10
    strip = both(plane(2, p.FLOOR_Z - p.FLOOR_T), lambda q: abs(q[0] - edge) < 1.6, lambda q: abs(q[1]) < 98)
    mine = [both(plane(2, p.FLOOR_Z), lambda q, x=x, y=y: np.hypot(q[0] - x, q[1] - y) < 5) for a, y in p.RAIL_BOLTS if a == x]
    return [(strip, (0, 0, press), (0, 0, 0))] + [(b, (0, 0, -(press - load) / len(mine)), (0, 0, 0)) for b in mine]


study("P11 on its feet", P.p11_floor, (0, 0, 1), (6.0, 4.3), [(wall, ALL), (rim_top, (2,))],
      [("standing", "constant", twist(0, WEIGHT * .6) + twist(1, WEIGHT * .4)),
       ("tipping forwards, all weight on the front feet", "rare", twist(0, WEIGHT)),
       ("tipping backwards, all weight on the rear feet", "rare", twist(1, WEIGHT))],
      refine=[(-45, -10, -92, -34, -250, -244, 1.8), (-45, -10, 34, 92, -250, -244, 1.8), (-172, -148, -102, -78, -250, -244, 1.8), (-172, -148, -44, -20, -250, -244, 1.8), (-172, -148, 68, 92, -250, -244, 1.8)])

# --- crosspiece: as if it alone kept the rails from twisting; the rear rail holds it, the front rail turns it -----------------------
q_, F_ = p.CROSS, p.FOOT
RX = p.RAIL_X
saddle = both(plane(2, p.RAIL_Z), lambda x: abs(x[0] - RX[1]) < 10)
rings = any_of(*[both(plane(2, p.RAIL_Z - q_["plate"] + q_["sink"]), lambda x, y=y: np.hypot(x[0] - RX[0], x[1] - y) < 5.7) for y in (-q_["bolt_y"], q_["bolt_y"])])
inner_edge = both(plane(2, p.RAIL_Z), lambda x: abs(x[0] - RX[0] + 9) < 1.2)


def turn(load):
    """The rail turns round its inner edge and pulls at the two screws from below."""
    press = load * F_["reach"] / 10
    return [(rings, (0, 0, press), (0, 0, 0)), (inner_edge, (0, 0, -press), (0, 0, 0))]


# --- foot on the rail: the rubber foot pushes up at the end of the leg, the rail holds the socket -------------------------------------------
pocket = both(plane(2, -F_["wall"] + p.PADS[2]), lambda x: abs(x[0] - F_["reach"]) < 10.6)
hold = [(both(plane(2, 20.2), lambda x: (x[0] > 6) & (x[0] < 10.3) & (x[1] < .1)), (2,)), (both(plane(2, -.2), lambda x: (x[0] < -6) & (x[0] > -10.3) & (x[1] < .1)), (2,)),
        (both(plane(0, -10.2), lambda x: x[1] < .1), (0,)), (both(plane(2, 24.0), lambda x: np.hypot(x[0], x[1] + F_["screw"]) < 5), (0, 1))]
study("P14", P.p14_foot, (0, 0, 1), (4.0, 2.9), hold,
      [("standing", "constant", [(pocket, (0, 0, WEIGHT * .3), (0, 0, 0))]),
       ("tipping, half of the weight on one foot", "rare", [(pocket, (0, 0, WEIGHT / 2), (0, 0, 0))]),
       ("a push of 100 N down on one foot", "rare", [(pocket, (0, 0, 100.0), (0, 0, 0))])],
      refine=[(-14, 18, -40, 4, -4, 24, 2.6)])


study("P23", P.p23_crosspiece, (0, 0, 1), (5.0, 3.6), [(saddle, ALL)],
      [("standing, without the help of the floor", "constant", turn(WEIGHT * .6)),
       ("tipping, all weight on the feet of one rail", "rare", turn(WEIGHT))],
      refine=[(-52, -17, -38, 38, -275, -262, 2.4)])


def run(name):
    q = S[name]
    shape = q["part"]()
    rows = []
    for size in q["sizes"]:
        t = time.time()
        k = size / q["sizes"][0]
        st = Study(shape, size, refine=[(*r[:6], r[6] * k) for r in q["refine"]])
        st.factor(q["fixed"])
        for i, (case, kind, loads) in enumerate(q["cases"]):
            f = sum(st.load(w, F, M) for w, F, M in loads)
            u, s = st.solve(f)
            rows.append(dict(part=name, case=case, kind=kind, size=size, **st.report(u, s, q["up"], q["skip"])))
        st.solver.free_memory(everything=True)
        print(name, size, rows[-1]["elements"], round(time.time() - t, 1), "s", flush=True)
    out = []
    n = len(q["cases"])
    for c, r in zip(rows[:n], rows[-n:]):
        along, across = LIMIT[r["kind"]]
        r["change"] = dict(displacement=round(100 * (r["displacement"] / c["displacement"] - 1), 1), tension=round(100 * (r["tension"] / c["tension"] - 1), 1), across=round(100 * (r["across"] / max(c["across"], 1e-6) - 1), 1))
        r["limit"] = dict(along=along, across=across)
        r["ok"] = bool(r["tension"] <= along and r["across"] <= across)
        out.append(r)
        print(f"{'OK ' if r['ok'] else 'BAD'} {name} | {r['case']} | {r['kind']} | d {r['displacement']:.3f} mm | s1 {r['tension']:.2f}/{along} at {r['at']} | across {r['across']:.2f}/{across} at {r['across_at']} | change {r['change']}", flush=True)
    (HERE / "results").mkdir(exist_ok=True)
    (HERE / "results" / f"stress_{name.replace('+', '_').replace(' ', '_')}.json").write_text(json.dumps(out, indent=1))


if __name__ == "__main__":
    for n in sys.argv[1:] or S:
        run(n)
