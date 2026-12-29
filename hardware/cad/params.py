"""Every dimension of the robot, in one place. Millimetres, grams, degrees.

World frame: origin on the shoulder axis at the front face of the tower.
+x out of the front (joint axes), +y to the right seen from the front, +z up.
q1 = link 1 from hanging, a2 = link 2 from hanging (absolute). Positive turns right-handed about +x.
"""
import math

# --- arm and belts -----------------------------------------------------------------------------
L1 = 139.7                       # shoulder to elbow: 0.3 mm short of the 400 mm belt on two 60-tooth pulleys, for the idler
L2 = 110.0                       # elbow to the end of link 2
PITCH = 2.0
N_MOTOR, N_JOINT, N_ELBOW = 32, 120, 60
RATIO = N_JOINT / N_MOTOR
BELT_MOTOR, BELT_ELBOW, BELT_W = 300.0, 400.0, 6.0


def pitch_d(teeth):
    return teeth * PITCH / math.pi


def centre_distance(length, n1, n2):
    """Exact centre distance of two pulleys joined by a closed belt of this pitch length."""
    r1, r2 = sorted((pitch_d(n1) / 2, pitch_d(n2) / 2))
    lo, hi = r2 - r1 + 0.1, length / 2
    for _ in range(80):
        c = (lo + hi) / 2
        a = math.asin((r2 - r1) / c)
        ell = 2 * c * math.cos(a) + r1 * (math.pi - 2 * a) + r2 * (math.pi + 2 * a)
        lo, hi = (c, hi) if ell < length else (lo, c)
    return c


def idler_place():
    """y of the idler that just takes the slack out of the elbow belt. back: from the belt's back to its pitch line."""
    r, ri, c = pitch_d(N_ELBOW) / 2, IDLER["d"] / 2 + IDLER["back"], L1 / 2
    lo, hi = 5.0, r + ri
    for _ in range(80):
        y = (lo + hi) / 2
        ell = L1 + 2 * math.pi * r + 2 * belt_bend(y, r, ri, c)
        lo, hi = (y, hi) if ell > BELT_ELBOW else (lo, y)
    return y


def belt_bend(y, r, ri, c):
    """Half of the pushed span: arc on the pulley beyond its half turn, straight part, half of the arc on the idler."""
    d = math.hypot(y, c)
    turn = math.asin((r + ri) / d) - math.atan2(y, c)           # angle of the straight part against the arm
    return r * turn + math.sqrt(d * d - (r + ri) ** 2) + ri * turn


C_MOTOR = centre_distance(BELT_MOTOR, N_MOTOR, N_JOINT)
MOTOR_ANGLE = 25.0               # each motor axis lies this far either side of straight down
TRAVEL_IN, TRAVEL_OUT = 2.5, 2.0  # slot travel towards and away from the shoulder

# --- bought parts (source of each figure: hardware/parts.csv) --------------------------------------
B688, B6705 = (8.0, 16.0, 5.0), (25.0, 32.0, 4.0)
PULLEY60 = dict(bore=8.0, flange=44.0, hub=25.0, hub_l=6.0, h=16.0, drum=37.5)   # largest 60T listed
MOTOR = dict(d=50.0, l=26.0, face=21.3, shaft=4.0, base_d=24.8, base_l=3.0, bell_0=7.7, cone_0=17.0,
             hub_d=26.0, hole_a=16.0, hole_b=19.0, bell_pcd=12.0)
MAG = (6.0, 2.5)
MAG_LIP = 0.8                    # plastic in front of the magnet that keeps it from coming out
MAG_RIB = dict(w=.5, l=1.2, n=3, r=1.7, squeeze=.15)    # ribs on the end of the motor pulley that press the magnet on that lip
# Encoder board: a disc with two flat sides and a flat bottom. The seller gives 14 and 17 mm; the rest is scaled from the owner's photo,
# where a circle fits the edge within 0.04 mm and its centre lies between the two holes.
AS5048 = dict(d=17.0, w=14.0, down=7.65, t=1.6, chip_h=1.1, hole_d=2.45, hole_y=5.55, hole_z=0.13)
AIR_GAP = 1.1                    # magnet cap to chip; the magnet itself is MAG_LIP further away
ORING = (25.0, 1.0)
SHIM = (8.0, 12.0, 1.0)
HUB = dict(bore=8.0, od=32.0, t=3.0, hub_d=16.0, h=13.0, pcd=24.0, hole=4.0, screw=4.0)       # flange coupling for an 8 mm shaft, aluminium: four holes, two M4 set screws in its hub
PSU = (167.0, 67.0, 35.0)
BUCK = (63.0, 32.0, 18.0)
RESISTOR = (50.0, 30.0, 16.0)
RELAY = (28.5, 28.5, 25.5)

# --- fits and holes for printing ----------------------------------------------------------------------
FIT = 0.05                       # added to a bearing's outside diameter; tune with the coupon
INSERT3, INSERT4 = 4.2, 5.6      # holes for heat-set inserts
D3, D4, D5 = 3.4, 4.5, 5.5       # clearance holes

# --- tower ------------------------------------------------------------------------------------------------
PLATE = 6.0
TOP, DECK_Z = 45.0, -160.0
TOWER_Y, TOWER_X, WALL = 68.0, -84.0, 3.0
TUBE_OD, TUBE_END = 44.0, -40.0
B_FRONT = -2.5                  # rear face of the front bearing: it stands 1.5 mm out of the tower
CRADLE_T = 8.0
PAD = {1: 4.0, 2: 17.0}           # pads in the tower behind the two cradles, so both cradles are equal
MOTOR_X = {i: -PLATE - t - CRADLE_T for i, t in PAD.items()}    # base face of each motor
BELT_X = {i: x - MOTOR["face"] - 10.7 for i, x in MOTOR_X.items()}
PULLEY_L = 17.2                  # motor pulley with its magnet cap, bell face to end
CAP_T = 3.2                      # magnet cap: also the rear flange of the motor pulley

# --- link 1, stations along x ------------------------------------------------------------------------------
TUB0, TUB_FLOOR = 2.25, 5.0
QUILL_END = 5.0
PAD_TOP = 9.9
PUL0, PUL1 = 10.5, 26.5           # bought 60T pulley, belt end first, hub to the front
X_ELBOW = PUL0 + 5.0
LID0, LID1, LID_BOSS = 27.3, 30.3, 33.0
IDLER = dict(d=10.0, w=4.0, y0=15.8, y1=19.0, back=0.4)   # bearing 623 that pushes the belt inwards; slot from y0 to y1
BL = 27.0                        # rear face of the two bearings in the lid
TUB_IN, TUB_W = 24.0, 3.0        # inside half width, wall
X_L2 = (35.2, 43.5)              # link 2 bar, bolted behind the flange of its metal hub
REX = dict(d=8.0, af=7.0, groove=(3.3, 4.0, 6.0), clip=12.3, tap=(3.3, 12.0))    # bought shaft: 8 mm round with the six flats of a 7 mm hexagon; groove of its
                                 # clip, from the end, and its diameter; the clip (DIN 6799 size 6: estimate); core and depth of the thread in each end (M4: estimate)
INNER = (-80.0, 32.0)            # inner shaft, rear and front end: goBILDA 2106-4008-1120, 112 mm, clip at the rear, behind the metal hub
SHAFT_STOP = 1.0                 # from the rear end of the inner shaft to the knob in the rear cover
ELBOW = (6.5, 46.5)              # elbow shaft: goBILDA 2106-4008-0400, 40 mm, its clip behind the pulley, its front end level with the flange
HUB1, HUB2 = -63.0, X_L2[1]      # face of each flange that lies on the printed part: on P06, whose hub ends at the clip, and on link 2
CASE_SEAT = 4.7                  # rear face of the elbow bearing in the case: 0.1 mm of air to the clip

# --- base ------------------------------------------------------------------------------------------------
BASE_X0, BASE_D, BASE_Y, BASE_R = -1.0, 214.0, 107.0, 14.0
BASE_H, BASE_W, DECK_T, FLOOR_T = 85.0, 2.4, 4.0, 4.0
FLOOR_Z = DECK_Z - BASE_H        # top of the floor plate, underside of the housing
RAIL_X, RAIL_L = (-32.0, -160.0), 500.0      # two bought rails across; as long as the circle of the arm is wide
RAIL_BOLTS = [(-32.0, -80.0), (-32.0, -45.0), (-32.0, 45.0), (-32.0, 80.0), (-160.0, -90.0), (-160.0, -32.0), (-160.0, 80.0)]     # they carry the twist of the rails
RAIL_Z = FLOOR_Z - FLOOR_T - 20.0             # underside of the rails
FOOT = dict(wall=4.0, depth=40.0, reach=70.0, tip=15.0, tip_h=13.0, screw=20.0)    # printed cap on each rail end; its leg reaches forwards or backwards
PADS = (20.6, 7.6, 1.6)                       # stick-on rubber foot 3M SJ5023: side, height, depth of its pocket
TABLE = RAIL_Z - FOOT["wall"] - PADS[1] + PADS[2]

DENSITY = dict(petg=1.27e-3, alu=2.70e-3, steel=7.85e-3, ndfeb=7.5e-3, fr4=1.85e-3,
               rubber=1.2e-3)    # g/mm3
