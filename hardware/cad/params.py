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
B6702, B6705, B6707 = (15.0, 21.0, 4.0), (25.0, 32.0, 4.0), (35.0, 44.0, 5.0)     # inner shaft, elbow, shoulder
MOTOR = dict(d=50.0, l=26.0, face=21.3, shaft=4.0, base_d=24.8, base_l=3.0, bell_0=7.7, cone_0=17.0,
             hub_d=26.0, hole_a=16.0, hole_b=19.0, bell_pcd=12.0)
MAG = (6.0, 2.5)
MAG_LIP = 0.8                    # plastic in front of the magnet that keeps it from coming out
MAG_RIB = dict(w=.5, l=1.2, n=3, r=1.7, squeeze=.15)    # ribs on the end of the motor pulley that press the magnet on that lip
# Encoder board: a disc with two flat sides and a flat bottom. The seller gives 14 and 17 mm; the rest is scaled from the owner's photo,
# where a circle fits the edge within 0.04 mm and its centre lies between the two holes. A second photo shows the chip side: the chip
# sits between the holes, and three solder pads for a PWM cable lie at the round end (`pwm`: half width, lower and upper edge, height).
AS5048 = dict(d=17.0, w=14.0, down=7.65, t=1.6, chip_h=1.1, hole_d=2.45, hole_y=5.55, hole_z=0.13, pwm=(3.2, 5.3, 7.8, 0.6))
ENC_PIN = dict(d=2.2, room=2.5, squeeze=.22, plate=1.8)   # clip: its pins, their holes in the cradle, its bend on the board, its thickness
AIR_GAP = 1.1                    # magnet cap to chip; the magnet itself is MAG_LIP further away
ORING = 1.0                      # thickness of the four O-rings (15, 25 and twice 35 mm inside); each sits in a gap of ORING_GAP
ORING_GAP = 0.7                  # on the drawing; bearings run up to 0.12 mm narrow, so 0.6 to 0.9 mm in 997 of 1000 prints of +-0.1 mm: a light squeeze
CAP5 = dict(d=8.5, h=5.0)         # head of the M5 that runs through the inner shaft (ISO 4762)
NUT5 = dict(af=8.0, h=5.0)        # M5 lock nut (ISO 7040 or DIN 985)
WASHER5 = (15.0, 1.2)            # large washer M5 (DIN 9021), under the lock nut at the rear of the inner shaft
WASHER5S = (10.0, 1.0)           # plain washer M5 (DIN 125), under the head of that screw
PSU = (167.0, 67.0, 35.0)
BUCK = (63.0, 32.0, 18.0)
RESISTOR = (50.0, 30.0, 16.0)
RELAY = (28.5, 28.5, 25.5)

# --- fits and holes for printing ----------------------------------------------------------------------
FIT = 0.05                       # added to a bearing's outside diameter; tune with the coupon
JOURNAL = 0.03                   # taken off a printed shaft where a bearing sits; tune with the coupon
LAND = 1.25                      # width of plastic that touches one ring of a bearing: never both rings
INSERT3, INSERT4 = 4.2, 5.6      # holes for heat-set inserts
D3, D4, D5 = 3.4, 4.5, 5.5       # clearance holes

# --- tower ------------------------------------------------------------------------------------------------
PLATE = 6.0
TOP, DECK_Z = 45.0, -160.0
TOWER_Y, TOWER_X, WALL = 68.0, -91.0, 3.0
HUB = (51.0, -10.0)              # ring behind the front bearing: diameter and rear end
B_FRONT = -3.45                 # rear face of the front bearing: it stands 1.55 mm out of the tower
CRADLE_T = 8.0
PAD = {1: 4.0, 2: 24.0}           # pads in the tower behind the two cradles, so both cradles are equal
MOTOR_X = {i: -PLATE - t - CRADLE_T for i, t in PAD.items()}    # base face of each motor
BELT_X = {i: x - MOTOR["face"] - 10.7 for i, x in MOTOR_X.items()}
PULLEY_L = 17.2                  # motor pulley with its magnet cap, bell face to end
CAP_T = 3.2                      # magnet cap: also the rear flange of the motor pulley
# Two benches screwed to posts of the tower. Each reaches with a boss into the pulley in front of it, so that every pulley turns
# round its own bearing. Both open to the rear; a lip at the front stops the bearing.
BENCH_T = 6.0
BENCH = {1: BELT_X[1] - 7.0, 2: BELT_X[2] - 7.0}       # front faces, 2 mm behind the pulleys
ORING_LONG = 0.75                # the gap at the central bench: posts, bench and shaft add up there, 0.5 to 1.1 mm in 997 of 1000 prints
B_MID = BELT_X[1] - 5.0 + ORING_LONG       # rear face of the 6707 in the central bench
B_REAR = BELT_X[2] - 4.3         # rear face of the 6702 in the rear bench
LIP = 2.0                        # thickness of the lip in front of the 6707; 1.5 mm at the 6702
BOSS = {1: 50.0, 2: 27.0}        # outside diameters of the bosses

# --- link 1, stations along x ------------------------------------------------------------------------------
TUB0, TUB_FLOOR = 2.25, 5.0
QUILL_END = 5.0                  # front of the hollow shaft
QUILL_PCD = 27.6                 # circle of the four M3 at each end of the hollow shaft
PAD_TOP = 9.9
X_ELBOW = 16.4                   # plane of the elbow belt
PUL0, PUL1 = 11.4, 21.4          # both 60-tooth rims with their flanges
LID0, LID1 = 22.9, 25.5
B_LID = 17.4                     # rear face of the 6702 in the lid; the lip in front of it is the lid itself
IDLER = dict(d=10.0, w=4.0, y0=15.8, y1=19.0, back=0.4)   # bearing 623 that pushes the belt inwards; slot from y0 to y1
TUB_IN, TUB_W = 24.0, 3.0        # inside half width, wall
X_L2 = (28.5, 37.2)              # bar of link 2, 3 mm in front of the lid
HEAD2 = (24.4, 27.0)             # back and radius of the head of link 2: it covers the case at the elbow

# --- printed shafts ----------------------------------------------------------------------------------------
# Hollow shaft: a ring with four M3 behind the central bearing keeps it from coming out forwards, link 1 keeps it from going back.
QUILL_BORE = 20.4
STOP1 = dict(d=37.5, t=4.0)
# Inner shaft: held at the rear bearing only, by a shoulder in front and a cap with washer and lock nut behind; the front one floats.
# An M5 x 100 runs through it, from the recess in the front pulley to the lock nut.
INNER = dict(body=16.8, hole=5.4, hex=12.4, step=QUILL_END, end=12.5)       # hexagon from step to end carries the front pulley
NOSE = dict(web=14.0, head=10.4)     # front pulley: seat of the washer, room for the head
STOP2 = dict(d=16.6, t=2.4)          # cap at the end of the inner shaft
KEEP = dict(d=38.0, t=3.0, bore=18.9, pcd=30.5)      # ring screwed on the rear bench: its collar presses only the outer ring of the 6702
# Elbow: a post of the case that does not turn; link 2 turns on it with two bearings. An M5 x 30 runs through it.
POST = dict(root=26.6, bore=5.4, top=33.0, nut=12.5)     # shoulder behind the rear bearing, top, bottom of the pocket of the nut
EB = (12.0, 29.2)                # rear faces of the two bearings of link 2: the first in the plane of the belt

# --- base ------------------------------------------------------------------------------------------------
BASE_X0, BASE_D, BASE_Y, BASE_R = -1.0, 214.0, 107.0, 14.0
BASE_H, BASE_W, DECK_T, FLOOR_T = 85.0, 2.4, 4.0, 4.0
FLOOR_Z = DECK_Z - BASE_H        # top of the floor plate, underside of the housing
RAIL_X, RAIL_L = (-32.0, -160.0), 500.0      # two bought rails across; as long as the circle of the arm is wide
RAIL_BOLTS = [(-32.0, -80.0), (-32.0, -45.0), (-32.0, 45.0), (-32.0, 80.0), (-160.0, -90.0), (-160.0, -32.0), (-160.0, 80.0)]     # they carry the twist of the rails
RAIL_Z = FLOOR_Z - FLOOR_T - 20.0             # underside of the rails
FOOT = dict(wall=4.0, depth=40.0, reach=70.0, tip=15.0, tip_h=13.0, screw=14.0, screw2=28.0)    # printed cap on each rail end; its leg reaches forwards or backwards
# Crosspiece that joins both rails to an H: a printed frame between them, with a saddle under each rail
CROSS = dict(plate=6.0, lip=4.0, lip_h=12.0, half=38.0, window=20.0, wall=10.0, gap=.2, bolt_y=27.0, sink=2.0, screw_y=27.0)
PADS = (20.6, 7.6, 1.6)                       # stick-on rubber foot 3M SJ5023: side, height, depth of its pocket
TABLE = RAIL_Z - FOOT["wall"] - PADS[1] + PADS[2]

DENSITY = dict(petg=1.27e-3, alu=2.70e-3, steel=7.85e-3, ndfeb=7.5e-3, fr4=1.85e-3,
               rubber=1.2e-3)    # g/mm3
