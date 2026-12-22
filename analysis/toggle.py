"""Does the Toggle arm turn the Toggle? A side-view calculation, not a test on a field.

python analysis/toggle.py    checks it and writes analysis/toggle.png

The robot drives up to the wall, lowers a rubber-faced bar onto the Toggle and backs away. The top of the Toggle follows the
rubber, so the face that looked out of the field turns to look in: yellow to your colour on your own side of the field.

Toggle shape and height: Override manual v2.2, Appendix A. Inches, Y away from the robot, Z up from the floor.
"""
import math
import os
import re
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "cad"))
import layout as L

with open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "code", "include", "config.hpp"), encoding="utf-8") as f:
    CODE = {k: float(v) for k, v in re.findall(r"\b(TOGGLE_\w+|LIFT_RATIO) = (-?[\d.]+)", f.read())}

AXLE_Z, FLAT, CORNER = 13.20, 2.03 - 1.19, 1.19     # axle height; axle to a face; axle to a corner
ARM_C = 2 * (CORNER - FLAT)                         # a corner is an arc round a point this far from the axle ...
ROUND = CORNER - ARM_C                              # ... of this radius
FRONT = L.ROLL_Y + 1.5                              # the intake wheels touch the wall first
CLAW = 1.66                                         # the empty claw's front, ahead of the wrist
# Axle behind the wall's inner face: the middle of the wall top. The manual draws it there for the 2.00 in portable wall;
# for the 1.27 in metal wall it is assumed.
WALLS = {"portable": 1.00, "metal": 0.635}


def outline(turn, n=1440):
    """(y, z) points of the Toggle round its axle, turned this many degrees from resting. Positive brings the top to the robot."""
    pts = []
    for i in range(n):
        d = 2 * math.pi * i / n
        # the furthest point in direction d belongs to the corner nearest that direction
        c = max((math.radians(90 + turn + 120 * k) for k in range(3)), key=lambda a: math.cos(a - d))
        pts.append((ARM_C * math.cos(c) + ROUND * math.cos(d), ARM_C * math.sin(c) + ROUND * math.sin(d), d))
    return pts


def touch(turn, axle_y):
    """Arm angle at which the bar comes to rest on the Toggle, the contact point from the axle, and the push direction."""
    best = None
    pts = [(y + axle_y - L.PIVOT[0], z + AXLE_Z - L.PIVOT[1], y, z) for y, z, _ in outline(turn)]
    for y, z, cy, cz in pts:                        # a point of the Toggle meets the bar's rubber face
        r = math.hypot(y, z)
        if r <= L.TOGGLE_R:
            continue
        a = math.atan2(z, y) + math.acos(L.TOGGLE_R / r)
        along = math.sqrt(r * r - L.TOGGLE_R ** 2)
        if L.TOGGLE_NEAR <= along <= L.TOGGLE_FAR and (best is None or a > best[0]):
            best = (a, cy, cz, (-math.cos(a), -math.sin(a)))
    r, off = math.hypot(L.TOGGLE_R, L.TOGGLE_FAR), math.atan2(L.TOGGLE_FAR, L.TOGGLE_R)
    for i in range(len(pts)):                       # the bar's far edge meets a side of the Toggle
        (y0, z0, cy, cz), (y1, z1, *_) = pts[i], pts[(i + 1) % len(pts)]
        if (math.hypot(y0, z0) - r) * (math.hypot(y1, z1) - r) <= 0:
            a = math.atan2(z0, y0) + off
            if best is None or a > best[0] + 1e-4:
                s = math.hypot(y1 - y0, z1 - z0) or 1
                best = (a, cy, cz, (-(z1 - z0) / s, (y1 - y0) / s))
    return best


def drag(wall, grip):
    """Backs the robot away with the rubber not slipping. Returns the weakest turning lever up to the tipping point, how far it
    turns before the bar loses the Toggle, the distance driven, and the first and lowest arm angles."""
    back, turn, weakest, angles = 0.0, 0.0, 99.0, []
    while turn < 119:
        hit = touch(turn, FRONT + WALLS[wall] + back)
        if hit is None or hit[2] < 0:
            break
        a, y, z, (py, pz) = hit
        claw = L.PIVOT[0] + L.ARM * math.cos(a) + CLAW
        assert claw < FRONT + WALLS[wall] + back - CORNER, "the claw touches the Toggle"
        ty, tz = (-pz, py) if -pz < 0 else (pz, -py)            # along the surface, towards the robot
        lever = y * (pz + grip * tz) - z * (py + grip * ty)     # turning effect for each unit of push, in
        if turn <= 65:
            weakest = min(weakest, lever)
        if lever <= 0:
            break
        angles.append(math.degrees(a))
        back += z * math.radians(1)
        turn += 1
    return weakest, turn, back, angles[0], min(angles)


def draw(path):
    """Four moments of the move from the side, on the portable field, starting from yellow with red facing out."""
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    axle = FRONT + WALLS["portable"]
    a0 = CODE["TOGGLE_READY"]
    fig, axes = plt.subplots(1, 4, figsize=(14, 4.4), sharey=True)
    frames = [("1. Drive to the wall, bars up", 0, 0, a0)]
    for title, turn in (("2. Lower the bars", 0), ("3. Back away", 45)):
        back = sum(touch(k, axle)[2] * math.radians(1) for k in range(turn))
        frames.append((title, turn, back, math.degrees(touch(turn, axle + back)[0])))
    frames.append(("4. Raise the bars: red faces in", 120, 3.0, a0))
    for ax, (title, turn, back, deg) in zip(axes, frames):
        a, ay = math.radians(deg), axle
        at = lambda along, off: (L.PIVOT[0] - back + along * math.cos(a) + off * math.sin(a), L.PIVOT[1] + along * math.sin(a) - off * math.cos(a))
        ax.add_patch(plt.Rectangle((FRONT, 0), 2.0, 11.54, color="#d9dce1"))
        shape = [(y + ay, z + AXLE_Z) for y, z, _ in outline(turn)]
        ax.fill(*zip(*shape), color="#33363b")
        for k, colour in ((30, "#d22730"), (150, "#f2c500"), (270, "#1f77c9")):       # the three faces
            n = math.radians(k + turn)
            mid = (ay + FLAT * math.cos(n), AXLE_Z + FLAT * math.sin(n))
            half = ARM_C * math.sin(math.radians(60))
            ax.plot([mid[0] - half * math.sin(n), mid[0] + half * math.sin(n)], [mid[1] + half * math.cos(n), mid[1] - half * math.cos(n)], color=colour, lw=5, solid_capstyle="butt")
        for (p, q), colour, w in ((((0, 0), (L.ARM, 0)), "#8b929c", 9), (((L.TOGGLE_R + 0.5, -0.25), (L.TOGGLE_R + 0.5, L.TOGGLE_FAR)), "#5b636e", 9), (((L.TOGGLE_R + 0.03, L.TOGGLE_NEAR), (L.TOGGLE_R + 0.03, L.TOGGLE_FAR)), "#111111", 3)):
            ax.plot(*zip(at(*p), at(*q)), color=colour, lw=w, solid_capstyle="butt")
        wy, wz = at(L.ARM, 0)                                                           # the claw hangs level
        ax.add_patch(plt.Rectangle((wy + 1.15, wz - 5.0), 0.35, 5.85, color="#b9bfc8"))
        ax.add_patch(plt.Rectangle((-1 - back, 1.6), 10, 5.0, color="#c7ccd4"))
        ax.add_patch(plt.Circle((L.WHEELS[2] - back, L.WHEEL_R), L.WHEEL_R, color="#33363b"))
        ax.plot(*at(0, 0), "o", color="#33363b", ms=6)
        ax.set(title=title, xlim=(0.5, 13), ylim=(-1.2, 18.6), aspect="equal", xticks=[], yticks=[])
        for side in ax.spines.values():
            side.set_visible(False)
    fig.suptitle("Side view, inches to scale. Calculated, not filmed.", y=0.05, fontsize=9, color="#555")
    fig.tight_layout()
    fig.savefig(path, dpi=130)



if __name__ == "__main__":
    print("wall      grip  weakest lever  turned by the bar  backs up  arm angles")
    for wall in WALLS:
        for grip in (0.4, 0.6, 1.0):
            w, turn, back, first, low = drag(wall, grip)
            print(f"{wall:9} {grip:4}  {w:10.2f} in  {turn:14.0f} deg  {back:5.2f} in  {first:.0f} to {low:.0f}")
            assert w > 0.1 and turn > 65, "stops before the Toggle tips over"
            assert low > CODE["TOGGLE_LOW"] + 2, "the code stops the bars before they have finished"
    a = math.radians(CODE["TOGGLE_READY"])
    gap = min(L.PIVOT[1] + L.TOGGLE_R * math.sin(a) - q * math.cos(a) - AXLE_Z - CORNER
              for q in (L.TOGGLE_NEAR, L.TOGGLE_FAR) if L.PIVOT[0] + L.TOGGLE_R * math.cos(a) + q * math.sin(a) > FRONT - 0.5)
    print(f"Bars clear a resting Toggle by {gap:.2f} in when raised")
    assert gap > 0.25
    stall = 3.97 / 2                                # Nm at 12 V, 200 rpm motor, as in drivetrain.py; 0.9 = assumed gear losses
    lever = (FRONT + WALLS["portable"] - L.PIVOT[0]) * 0.0254
    push = CODE["TOGGLE_VOLTS"] / 12 * stall * CODE["LIFT_RATIO"] * 0.9 / lever
    print(f"Push on the Toggle about {push:.0f} N")
    draw(os.path.join(os.path.dirname(os.path.abspath(__file__)), "toggle.png"))
