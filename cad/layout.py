"""Where every part of the Override robot sits, and every wire and air line. Plain data: no Fusion needed.

cad/fusion_robot.py draws it. electronics/check.py checks its power, ports and wiring.
Inches; X = right, Y = forward, Z = up, floor at Z 0, robot centre at X 0 Y 0.
"""
import math

T, PITCH = 0.0625, 0.5                  # C-channel wall, hole pitch
AXLE_Z = WHEEL_R = 1.625
WHEELS, IDLERS = (-7.0, 0.0, 7.0), (-3.5, 3.5)
MOTORS = (-5.25, -1.75)                 # 11 W blue motors, each side
SMALL_IDLER, BOOST = 1.75, 5.25         # plain 36T idler; 36T driven by the 5.5 W motor through 72:24
BOOST_Z = AXLE_Z + 2.0                  # 5.5 W motor shaft: (72 + 24) / 24 / 2 = 2 in above
INNER, OUTER = 6.0, 8.0                 # |x| of the two channel web faces that bound the wheel bay
MOTOR_FACE, BOOST_FACE = 5.5, 4.875
RAIL_Z = 3.9375                         # top of the raised cross rails
ROLL_X, ROLL_Y = 2.75, 7.5              # intake shafts; 3 in wheels leave a 2.5 in gap
FLEX = (0.25, 2.55, 4.75)               # wheel undersides: Cup's lower lip, Pin's middle rim, Cup's upper half
BEAM_LO, BEAM_HI = RAIL_Z, 6.5          # undersides of the two intake beams
CUP_Y, PIN_Y = 2.85, 6.02               # where the pocket holds them
PIVOT = (7.0, 10.6875)                  # lift pivot (y, z)
ARM = 6.5
GRIP_Y, GRIP_Z = 1.4, 3.25 - 7.304      # held object's middle, seen from the wrist
LOADED = math.degrees(math.atan2(-3.384, -5.55))    # arm angle over the pocket; 0 = straight ahead
STOP = 8.5                              # the arms meet their stops between 8 and 9 degrees
TOGGLE_R, TOGGLE_NEAR, TOGGLE_FAR = 3.19, 0.25, 4.25     # Toggle bars: rubber face along the arm, near and far end ahead of it
BRAIN = (0, -4, RAIL_Z + T)             # screen up, ports 1-10 at the front

RAIL, CROSS, REAR, BRIDGE, MID = ("C-channel 1x2x1x33 (drive rail)", "C-channel 1x2x1x34 (cross rail)",
    "C-channel 1x2x1x24 (rear belly)", "C-channel 1x2x1x6 (front pod bridge)", "Angle 1x1x24 (mid belly)")
TOWER, ARM_R, ARM_L = "C-channel 1x2x1x16 (lift tower)", "C-channel 1x2x1x16 (lift arm, right)", "C-channel 1x2x1x16 (lift arm, left)"
TOGGLE_BAR = {1: "C-channel 1x2x1x9 (toggle bar, right)", -1: "C-channel 1x2x1x9 (toggle bar, left)"}
BEAM = {1: "C-channel 1x2x1x13 (intake beam, right)", -1: "C-channel 1x2x1x13 (intake beam, left)"}
BLUE, GREEN, HALF = "V5 Smart Motor 11W (blue)", "V5 Smart Motor 11W (green, lift)", "V5 Smart Motor 5.5W"
SPROCKET, BRACE, GUSSET = "HS sprocket (chain bar)", "Flat bar 17 hole (tower brace)", "Gusset (tower brace)"
CUP, PIN = "Game object: Cup", "Game object: Pin"

X, Y, Z = (1, 0, 0), (0, 1, 0), (0, 0, 1)
neg = lambda v: tuple(-k for k in v)


def moving(deg):
    """(part, origin, x, y, z) of every part that swings, at this arm angle. The chain keeps the claw level."""
    a, turn = math.radians(deg), math.radians(deg - LOADED)
    d, n = (0, math.cos(a), math.sin(a)), (0, -math.sin(a), math.cos(a))
    on = lambda along, off=0.0: (0, PIVOT[0] + along * d[1] + off * n[1], PIVOT[1] + along * d[2] + off * n[2])
    side = lambda o, x: (x, o[1], o[2])
    w = on(ARM)
    return [
        (ARM_R, side(on(3.75, 0.25), 5.95), n, d, neg(X)),
        (ARM_L, side(on(3.75, 0.25), -5.95), neg(n), d, X),
        ("HS gear 60T (lift)", on(0), (0, math.cos(turn), math.sin(turn)), (0, -math.sin(turn), math.cos(turn)), X),
        ("Chain (chain bar)", on(0), n, d, neg(X)),
        ("Air lines on the arm", on(0), n, d, neg(X)),
        (TOGGLE_BAR[1], side(on(3.75, -2.0), 5.45), d, neg(n), neg(X)),
        (TOGGLE_BAR[-1], side(on(3.75, -2.0), -5.45), d, n, X),
        ("Arm tie rod", on(ARM + 1.0, 0.5), d, n, X),
        ("Wrist shaft", w, Y, Z, X),
        (SPROCKET, w, neg(Y), Z, neg(X)),
        ("Claw side plate", side(w, 2.1875), Y, Z, X),
        ("Claw side plate, left", side(w, -2.3125), Y, Z, X),
        ("Claw jaws", w, X, Z, neg(Y)),
        ("Claw cylinder", w, Y, Z, X),
        ("Air lines on the claw", w, X, Y, Z),
        ("Claw backstop", w, X, Y, Z),
        (CUP, (0, w[1] + GRIP_Y, w[2] + GRIP_Z - 3.25), X, Y, Z),
    ]


def fixed():
    """(part, origin, x, y, z) of everything bolted to the chassis."""
    out = []
    put = lambda *a: out.append(a)
    for s in (1, -1):
        face, along, zc = (s, 0, 0), (0, s, 0), AXLE_Z + 0.25
        at = lambda name, y, z=AXLE_Z, x=0: put(name, (s * x, y, z), along, Z, face)
        put(RAIL, (s * OUTER, 0, zc), Z, neg(along), face)
        put(RAIL, (s * INNER, 0, zc), Z, along, neg(face))
        # drive: 48 wheel - 36 - 48 idler - 36 - 48 wheel - 36 - 48 idler - 36 - 48 wheel, 7 in between wheels
        for y in WHEELS:
            at("Traction wheel 3.25" if y == 0 else "Omni wheel 3.25", y)
            at("Wheel axle", y)
        for y in WHEELS + IDLERS:
            at("HS gear 48T", y)
        for y in IDLERS:
            at("Idler axle 48T", y)
        for y in MOTORS:
            at(BLUE, y, x=MOTOR_FACE)
            at("Motor shaft (drive)", y)
        for y in MOTORS + (SMALL_IDLER, BOOST):
            at("HS gear 36T", y)
        at("Idler axle 36T", SMALL_IDLER)
        at("Boost shaft", BOOST)
        at("HS gear 24T (boost)", BOOST)
        at("HS gear 72T (boost)", BOOST, BOOST_Z)
        at(HALF, BOOST, BOOST_Z, BOOST_FACE)
        at("Motor shaft (boost)", BOOST, BOOST_Z)
        at("Boost motor plate", BOOST)
        for y in (BOOST - 1.25, BOOST + 1.25):
            for z in (0, 0.5):
                at("Standoff 1.0", y, AXLE_Z + z, BOOST_FACE + T)
        put(BRIDGE, (s * 7, 7.75, RAIL_Z), Y, X, neg(Z))
        for x in (5.75, 8.25):
            for y in (-8.0, -7.5, -0.5, 0.0, 7.5, 8.0):
                put("Standoff 1.5", (s * x, y, 2.375), X, Y, Z)
                if y < 7:
                    put("Screw head 8-32", (s * x, y, RAIL_Z), X, Y, Z)
            for y in (7.5, 8.0):
                put("Standoff 2.5", (s * x, y, BEAM_LO + T), X, Y, Z)
                if (x, y) != (5.75, 8.0):
                    put("Screw head 8-32", (s * x, y, BEAM_HI + T), X, Y, Z)
        put("Deck plate 5x17", (s * 1.75, -4, RAIL_Z), X, Y, Z)
        # intake: 5.5 W - 48:24 - 400 rpm
        for z in (BEAM_LO, BEAM_HI):
            put(BEAM[s], (s * 5.25, 7.75, z), neg(Y), X, Z)
        put("Intake roller", (s * ROLL_X, ROLL_Y, 0), X, Y, Z)
        put("HS gear 24T (intake)", (s * ROLL_X, ROLL_Y, 0), X, Y, Z)
        put("HS gear 48T (intake)", (s * (ROLL_X + 1.5), ROLL_Y, 0), X, Y, Z)
        put("Motor shaft (intake)", (s * (ROLL_X + 1.5), ROLL_Y, 0), X, Y, Z)
        put(HALF, (s * (ROLL_X + 1.5), ROLL_Y, BEAM_HI + T + 0.5), X, neg(Y), neg(Z))
        put("Angle 1x1x12 (pocket guide)", (s * 2.25, 2.75, 1.375), face, along, Z)
        put("Angle 1x1x8 (guide support)", (s * 4, 4.0, 1.375), Y, X, neg(Z))
        # lift towers
        put(TOWER, (s * 7, 7.25, 7.4375), X, Z, neg(Y))
        put("Lift pivot shaft", (0, *PIVOT), along, Z, face)
        dz = math.sqrt(64 - PIVOT[0] ** 2)
        slope = (0, PIVOT[0] / 8, dz / 8)
        put(BRACE, (s * 6.5625, PIVOT[0] / 2, 8.1875 - dz / 2), (0, s * slope[2], -s * slope[1]), slope, face)
        put(GUSSET, (0, 0, RAIL_Z), face, along, Z)
        put("Standoff 4.0 (arm stop)", (s * 5.75, 8.0, BEAM_HI + T), X, Y, Z)
    for y in (-7.75, -0.25):
        put(CROSS, (0, y, RAIL_Z), Y, X, neg(Z))
    put(REAR, (0, -7.75, 1.375), Y, X, neg(Z))
    put(MID, (0, 0, 1.375), Y, X, neg(Z))
    # lift drive, right tower: 200 rpm - 12:60 - 40 rpm
    put(GREEN, (7.5, PIVOT[0], PIVOT[1] - 1.5), neg(Z), neg(Y), neg(X))
    put("Motor shaft (lift)", (0, PIVOT[0], PIVOT[1] - 1.5), Y, Z, X)
    put("HS gear 12T (lift)", (0, PIVOT[0], PIVOT[1] - 1.5), Y, Z, X)
    put(SPROCKET, (0, *PIVOT), neg(Y), Z, neg(X))
    # electronics and air
    put("V5 Brain", BRAIN, X, Y, Z)
    put("V5 Battery", (0, -4, RAIL_Z), X, Y, Z)
    put("V5 Inertial Sensor", (-0.75, -0.5, RAIL_Z + T), X, Y, Z)
    put("V5 Rotation Sensor", (-7.85, *PIVOT), neg(Y), Z, neg(X))
    put("V5 Radio", (6.5, -7.75, RAIL_Z), X, Y, Z)
    put("Air tank 200 mL", (0, -7.35, RAIL_Z + T + 0.8), Y, Z, X)
    put("Air regulator and gauge", (-5.0, -7.75, RAIL_Z), X, Y, Z)
    put("Double-acting solenoid", (-5.0, -0.25, RAIL_Z), X, Y, Z)
    put(PIN, (0, PIN_Y, 0), X, Y, Z)
    return out


def port_x(n):
    """X of Brain ports 1-20, read off VEX's photo: two groups of five on each long edge."""
    i = (n - 1) % 10
    return (-1.89 if i < 5 else 0.13 - 5 * 0.36) + 0.36 * i


def _front(n, *pts):
    return [*pts, (port_x(n), -1.55, 4.55), (port_x(n), -1.84, 4.55)]


def _rear(n, *pts):
    return [*pts, (port_x(n), -6.42, 4.55), (port_x(n), -6.16, 4.55)]


def _mirror(pts):
    return [(-x, y, z) for x, y, z in pts]


REAR_M = [(4.85, -5.25, 3.47), (4.8, -5.3, 3.8), (4.3, -5.8, 4.3), (3.0, -6.36, 4.45)]
MID_M = [(4.85, -1.75, 3.47), (4.8, -1.72, 3.8), (4.2, -1.55, 4.25), (2.8, -1.4, 4.4)]
BOOST_M = [(4.375, 5.25, 5.15), (4.35, 5.0, 5.5), (4.1, 3.6, 5.3), (3.6, 1.6, 4.75), (3.2, 0.0, 4.55), (2.4, -1.1, 4.6)]
INTAKE_M = [(4.25, 5.98, 7.5625), (4.2, 5.5, 7.4), (3.95, 4.7, 6.4), (3.5, 2.6, 5.3), (3.1, 0.6, 4.95), (2.1, -0.75, 4.9)]
CROSSING = [(7.1, 3.4, 5.1), (6.0, 2.5, 5.15), (4.6, 1.3, 5.2), (3.2, 0.1, 5.3), (1.7, -0.7, 5.15)]

# name: (from port, device, motor watts, points)
CABLES = {
    "drive left rear": (11, BLUE, 11, _rear(11, *_mirror(REAR_M))),
    "drive left middle": (1, BLUE, 11, _front(1, *_mirror(MID_M))),
    "drive left front": (2, HALF, 5.5, _front(2, *_mirror(BOOST_M))),
    "drive right rear": (20, BLUE, 11, _rear(20, *REAR_M)),
    "drive right middle": (10, BLUE, 11, _front(10, *MID_M)),
    "drive right front": (9, HALF, 5.5, _front(9, *BOOST_M)),
    "intake left": (3, HALF, 5.5, _front(3, *_mirror(INTAKE_M))),
    "intake right": (8, HALF, 5.5, _front(8, *INTAKE_M)),
    "lift": (7, GREEN, 11, _front(7, (8.15, 5.16, 9.1875), (8.1, 4.85, 8.9), (7.8, 4.6, 7.4), *CROSSING)),
    "lift angle": (4, "V5 Rotation Sensor", 0, _front(4, (-8.15, 7.0, 9.4), (-8.1, 6.75, 8.6), (-7.85, 5.4, 6.9), *_mirror(CROSSING))),
    "heading": (5, "V5 Inertial Sensor", 0, [(-0.75, -1.35, 4.25), (-0.62, -1.5, 4.4), (port_x(5), -1.84, 4.55)]),
    "radio": (21, "V5 Radio", 0, [(5.7, -7.75, 5.14), (5.3, -7.6, 5.1), (4.3, -6.7, 4.95), (3.4, -5.6, 4.6), (2.9, -5.3, 4.45)]),
    "claw solenoid": ("A", "Double-acting solenoid", 0, [(-5.0, -0.25, 6.0), (-5.0, -0.6, 6.15), (-4.4, -1.6, 5.4), (-3.4, -2.9, 4.5), (-2.9, -3.1, 4.4)]),
    "battery": ("BAT", "V5 Battery", 0, [(3.3, -4.0, 3.35), (3.55, -3.9, 3.45), (3.65, -3.3, 4.0), (3.3, -2.95, 4.35), (2.9, -2.9, 4.4)]),
}

# Fixed air lines. The two solenoid lines end in a loop round the pivot axis, clear of the shaft end, so the swing only winds the loop.
def loop(x, turns=0.8, r=0.28):
    """Points of a loop round the pivot axis, arriving from below and in front."""
    return [(x, PIVOT[0] + r * math.cos(t), PIVOT[1] + r * math.sin(t)) for t in (2 * math.pi * turns * k / 10 for k in range(11))]


_up = lambda x: [(x, 0.5, 4.4), (x, 1.3, 4.55), (x, 3.0, 5.4), (x, 5.2, 6.7), (x, 5.75, 8.2), (x, 6.9, 9.7)] + loop(x)
AIR = {
    "tank to regulator": [(-4.12, -7.35, 4.8), (-4.3, -7.4, 4.8), (-4.5, -7.72, 4.75)],
    "regulator to solenoid": [(-5.0, -7.2, 4.75), (-5.05, -6.6, 4.65), (-5.2, -4.0, 4.5), (-5.05, -1.8, 4.4), (-5.0, -0.98, 4.35)],
    "solenoid A to arm": _up(-4.72),
    "solenoid B to arm": _up(-4.95),
}
ARM_LINE_X = (4.55, 5.12)               # |x| of the two lines on the left arm, beside the loops above
