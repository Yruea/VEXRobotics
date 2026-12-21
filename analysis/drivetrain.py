"""Gear ratio and motor choice for the Override drive, calculated from VEX's published motor data. Nothing here is measured.

python analysis/drivetrain.py    writes analysis/ratios.csv and analysis/ratios.png

Motor model, 11 W (VEX Library, updated 2025-11-20): software holds the cartridge speed up to 35% of stall torque, the
underlying curve peaks at 12.75 W, and the current limit (2.5 A) caps torque at 2.1 Nm on the 100 rpm cartridge.
5.5 W (updated 2025-08-15): 200 rpm, 0.5 Nm, and never more than 5.5 W.
"""
import csv
import math
import os

HERE = os.path.dirname(os.path.abspath(__file__))
G, IN = 9.81, 0.0254
WHEEL_R = 1.625 * IN
MASS = 6.5              # kg, assumed until the robot is weighed; the sweep below covers 5 to 8 kg
MU = 1.0                # assumed wheel grip on the foam tiles
EFF = 0.9               # assumed gear and bearing efficiency
RPM = 2 * math.pi / 60

W100, T100 = 100 * RPM, 2.1
KNEE, PEAK = 0.35 * T100, 12.75
# Straight line through the knee whose peak power is 12.75 W: w0 * ts / 4 = PEAK and w0 * (1 - KNEE / ts) = W100
_b = 4 * PEAK
TS = (_b + math.sqrt(_b * _b - 4 * W100 * _b * KNEE)) / (2 * W100)
W0 = _b / TS


def torque_11(w, cartridge):
    """Shaft torque (Nm) of an 11 W motor at w rad/s."""
    k = cartridge / 100
    w = w / k
    if w >= W100:
        return 0.0
    return min(T100, TS * (1 - w / W0)) / k


def torque_55(w):
    if w >= 200 * RPM:
        return 0.0
    return min(0.5, 5.5 / w if w else 0.5)


def force(v, wheel_rpm, n11, n55):
    """Push at the floor (N) at v m/s. Every motor is geared to reach its own free speed at the same wheel speed."""
    w = v / WHEEL_R
    k11, k55 = 600 / wheel_rpm, 200 / wheel_rpm
    return EFF / WHEEL_R * (n11 * k11 * torque_11(w * k11, 600) + n55 * k55 * torque_55(w * k55))


def sprint(dist, wheel_rpm, n11, n55, mass=MASS, dt=0.0005):
    """Time (s) over a distance from rest, and the 11 W motors' current squared times time (A2 s), which sets their heat."""
    v = x = t = heat = 0.0
    k11 = 600 / wheel_rpm
    while x < dist:
        f = min(force(v, wheel_rpm, n11, n55), MU * mass * G)
        full = force(v, wheel_rpm, n11, n55)
        share = f / full if full else 0
        amps = 2.5 * torque_11(v / WHEEL_R * k11, 600) / (T100 / 6) * share
        heat += amps ** 2 * dt
        v += f / mass * dt
        x += v * dt
        t += dt
    return t, heat


CONFIGS = [     # name, wheel rpm, 11 W motors, 5.5 W motors
    ("36:72", 300, 4, 2), ("36:60", 360, 4, 2), ("36:48 (chosen)", 450, 4, 2), ("48:48", 600, 4, 2),
    ("36:48, four 11 W only", 450, 4, 0), ("36:48, six 11 W (illegal, R11)", 450, 6, 0),
]


def main():
    # self-checks: the model must give back the published numbers
    assert abs(W0 * (1 - KNEE / TS) - W100) < 1e-9 and abs(W0 * TS / 4 - PEAK) < 1e-9
    assert abs(TS - 3.97) < 0.01                    # true stall torque hidden by the current limit
    assert abs(torque_11(0, 600) - 2.1 / 6) < 1e-9 and torque_55(0) == 0.5
    rows = []
    for name, rpm, a, b in CONFIGS:
        top = rpm * RPM * WHEEL_R
        t24, _ = sprint(24 * IN, rpm, a, b)
        t72, heat = sprint(72 * IN, rpm, a, b)
        rows.append([name, a * 11 + b * 5.5, rpm, round(top / IN, 1), round(top / 0.3048, 1), round(force(0, rpm, a, b)), round(t24, 2), round(t72, 2), round(heat, 1)])
    head = ["ratio", "drive W", "wheel rpm", "top speed in/s", "top speed ft/s", "stall push N", "24 in s", "72 in s", "11 W motor heat over 72 in, A2 s"]
    with open(os.path.join(HERE, "ratios.csv"), "w", newline="") as f:
        csv.writer(f, lineterminator="\n").writerows([head] + rows)
    print("| " + " | ".join(head) + " |")
    for r in rows:
        print("| " + " | ".join(map(str, r)) + " |")
    print("grip limit N", round(MU * MASS * G))
    for m in (5, 6.5, 8):
        print("mass", m, [(n, round(sprint(72 * IN, r, a, b, m)[0], 3)) for n, r, a, b in CONFIGS])

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, (p, q) = plt.subplots(1, 2, figsize=(11, 4.2), dpi=150)
    colours = {"36:72": "#8a8f98", "36:60": "#4c78a8", "36:48 (chosen)": "#c0392b", "48:48": "#2e8b57"}
    for name, rpm, a, b in CONFIGS[:4]:
        top = rpm * RPM * WHEEL_R
        vs = [top * i / 400 for i in range(400)]
        p.plot([v / IN for v in vs] + [top / IN], [force(v, rpm, a, b) for v in vs] + [0], color=colours[name], lw=2.4 if "chosen" in name else 1.6, label=f"{name}, {rpm} rpm")
        ds = [6 * k for k in range(1, 21)]
        q.plot(ds, [sprint(d * IN, rpm, a, b)[0] for d in ds], color=colours[name], lw=2.4 if "chosen" in name else 1.6, label=name)
    p.axhline(MU * MASS * G, color="#444", ls="--", lw=1)
    p.text(1, MU * MASS * G + 1.5, f"wheel grip limit, {MASS:g} kg robot", fontsize=8, color="#444")
    p.set(xlabel="Robot speed (in/s)", ylabel="Push at the floor (N)", title="Push against speed", ylim=(0, None), xlim=(0, None))
    q.set(xlabel="Distance from rest (in)", ylabel="Time (s)", title="Time to cover a distance", ylim=(0, None), xlim=(0, 120))
    for ax in (p, q):
        ax.grid(alpha=0.25)
        ax.spines[["top", "right"]].set_visible(False)
        ax.legend(frameon=False, fontsize=8)
    fig.suptitle("55 W drive, 3.25 in wheels. Calculated, not measured", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "ratios.png"))


if __name__ == "__main__":
    main()
