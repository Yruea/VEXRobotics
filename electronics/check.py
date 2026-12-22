"""Power, ports, wiring and air budget of the Override robot, checked against the rules and the part ratings.

python electronics/check.py    checks everything and rewrites electronics/report.md

The devices, ports and cable routes come from cad/layout.py, the same data the Fusion model is drawn from.
Every rating below has its source beside it. Anything marked "assumed" is not from VEX.
"""
import math
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "cad"))
import layout as L

# VEX Library: Understanding the V5 Robot Battery (updated 2025-10-31)
BATTERY_V, BATTERY_A, BATTERY_WH = 12.8, 20.0, 12.8
# VEX Library: V5 Smart Motor (11W) and (5.5W) Performance (updated 2025-11-20 and 2025-08-15)
MOTOR_A = 2.5                                       # stall current limit, both sizes
# VEX Library: Understanding the V5 Robot Brain (updated 2026-04-06)
SMART_PORTS, WIRE_PORTS = 21, 8
# Override rules R10 and R11 (with the subsystems of R1)
TOTAL_W, DRIVE_W = 88.0, 55.0
MATCH_S = 120                                       # 15 s autonomous + 1:45 driver control
SLACK_IN = 2.0                                      # assumed: spare length to add to every cable

# The robot code's own numbers. Its current limits matter: nine motors at 2.5 A would ask for 22.5 A from a 20 A battery.
with open(os.path.join(HERE, "..", "code", "include", "config.hpp"), encoding="utf-8") as f:
    CODE = {k: float(v) for k, v in re.findall(r"\b([A-Z][A-Z_]+) = (-?[\d.]+)", f.read())}
LIMIT_A = {"drive": CODE["DRIVE_MA"] / 1000, "intake": CODE["INTAKE_MA"] / 1000, "lift": CODE["LIFT_MA"] / 1000}
GOAL_TOP = {"ALLIANCE": 3.25, "NEUTRAL": 5.77, "CENTRE": 8.77}     # in; Override manual v2.2, Appendix A
RESERVE_A = 1.0                                     # assumed: Brain, radio, sensors and solenoid; VEX publishes no figure

# V5 Pneumatics Kit page: 10 mm bore, 100 psi, 54 N; Library: 4 x 2.5 mm tube. Rule R25: 100 psi, two tanks.
TANK_ML, BORE_MM, TUBE_ID_MM, STROKE_MM, FILL_PSI = 200.0, 10.0, 2.5, 25.0, 100.0
ROD_MM = 4.2                                        # assumed: 8-32 rod
MIN_PSI = 40.0                                      # assumed: lowest pressure that still grips

cables = {k: dict(port=p, device=d, watts=w, pts=pts) for k, (p, d, w, pts) in L.CABLES.items()}
motors = {k: c for k, c in cables.items() if c["watts"]}
group = lambda name: name.split()[0]


def spline_length(pts, n=40):
    """Length of a smooth curve through the points (Catmull-Rom), close to Fusion's fitted spline."""
    p = [pts[0], *pts, pts[-1]]
    total, last = 0.0, pts[0]
    for i in range(1, len(p) - 2):
        for k in range(1, n + 1):
            t = k / n
            q = tuple(0.5 * (2 * b + (c - a) * t + (2 * a - 5 * b + 4 * c - d) * t * t + (3 * b - a - 3 * c + d) * t ** 3)
                      for a, b, c, d in zip(*p[i - 1:i + 3]))
            total += math.dist(last, q)
            last = q
    return total


def air_cycles():
    """Open-close cycles from a full tank, no refill. Each stroke fills one line and one side of the cylinder, then vents it."""
    line = spline_length(L.AIR["solenoid A to arm"]) + L.ARM + 14       # in; 14 = both loops and the claw end, roughly
    tube = math.pi / 4 * TUBE_ID_MM ** 2 * line * 25.4 / 1000
    bore = math.pi / 4 * BORE_MM ** 2 * STROKE_MM / 1000
    rod = bore - math.pi / 4 * ROD_MM ** 2 * STROKE_MM / 1000
    p, n = FILL_PSI + 14.7, 0
    while True:
        for v in (bore + tube, rod + tube):
            p = (p * TANK_ML + 14.7 * v) / (TANK_ML + v)
        if p - 14.7 < MIN_PSI:
            return n, tube, bore
        n += 1


def grip():
    """Pad force at 100 psi, from the lever arms of the jaw: tail pin, hinge and pad heights in the claw's frame."""
    tail, hinge, pad = 0.62, -0.43, 2.9 - 7.304 - 0.3
    return 54.0 * (tail - hinge) / (hinge - pad)


def main():
    checks = []

    def need(ok, what, result, source):
        checks.append((what, result, source))
        assert ok, f"{what}: {result}"

    drive = sum(c["watts"] for k, c in motors.items() if group(k) == "drive")
    total = sum(c["watts"] for c in motors.values())
    need(drive <= DRIVE_W, "Drive motor power", f"{drive:g} W of {DRIVE_W:g} W", "R11")
    need(total <= TOTAL_W, "Total motor power", f"{total:g} W of {TOTAL_W:g} W", "R10")
    smart = [c["port"] for c in cables.values() if isinstance(c["port"], int)]
    need(len(set(smart)) == len(smart) and set(smart) <= set(range(1, SMART_PORTS + 1)), "Smart Ports", f"{len(smart)} of {SMART_PORTS} used, none twice", "V5 Brain")
    wires = [c["port"] for c in cables.values() if c["port"] in tuple("ABCDEFGH")]
    need(len(set(wires)) == len(wires) <= WIRE_PORTS, "3-wire ports", f"{len(wires)} of {WIRE_PORTS} used, no motor on them", "R10, V5 Brain")
    raw = MOTOR_A * len(motors)
    limited = sum(LIMIT_A[group(k)] for k in motors)
    need(limited + RESERVE_A <= BATTERY_A, "Battery current, every motor at its limit",
         f"{limited:g} A + {RESERVE_A:g} A reserve of {BATTERY_A:g} A (without limits: {raw:g} A)", "V5 Battery")
    need(all(LIMIT_A[group(k)] <= MOTOR_A for k in motors), "Motor current limits", f"none above {MOTOR_A:g} A", "V5 Smart Motor")
    wh = (limited + RESERVE_A) * BATTERY_V * MATCH_S / 3600
    need(wh <= BATTERY_WH, "Energy for a match, worst case", f"{wh:.1f} Wh of {BATTERY_WH:g} Wh with every motor at its limit for all {MATCH_S} s", "V5 Battery")
    names = {k: k.upper().replace(" ", "_") for k, c in cables.items() if isinstance(c["port"], int) and k != "radio"}
    wrong = [k for k, n in names.items() if abs(CODE[n]) != cables[k]["port"]]
    need(not wrong, "Ports in the robot code", f"{len(names)} match the wiring" if not wrong else f"differ: {wrong}", "code/include/config.hpp")
    for goal, top in GOAL_TOP.items():
        bottom = L.PIVOT[1] + L.ARM * math.sin(math.radians(CODE[goal])) + L.GRIP_Z - 3.25
        need(bottom > top, f"Lift height, {goal.lower()} goal", f"object {bottom - top:.2f} in above the goal", "code/include/config.hpp")
    hover = L.PIVOT[1] + L.ARM * math.sin(math.radians(CODE["HOVER"])) + L.GRIP_Z - 3.25
    need(hover > 6.5, "Held object over the pocket", f"{hover:.2f} in up; a Cup in the pocket is 6.48 in tall", "code/include/config.hpp")
    need(abs(CODE["LOADED"] - L.LOADED - 360) < 0.1 and CODE["LIFT_MIN"] > L.STOP + 2, "Lift travel in the code", f"{CODE['LIFT_MIN']:g} to {CODE['LOADED']:g} degrees, inside the stops", "cad/layout.py")
    reach = L.PIVOT[0] + L.ARM * math.cos(math.radians(CODE["ALLIANCE"])) + L.GRIP_Y
    need(abs(CODE["REACH"] - reach) < 0.02, "Reach used by autonomous", f"{CODE['REACH']} in from the robot's centre", "cad/layout.py")
    ahead, aside = 23.11 + L.WHEELS[0] - L.WHEEL_R, 70.20 - 46.66       # goal and field middle, from the wall and corner
    need(abs(CODE["GOAL_AHEAD"] - ahead) < 0.02 and abs(CODE["GOAL_ASIDE"] - aside) < 0.02, "Alliance Goal position in the code",
         f"{CODE['GOAL_AHEAD']} in ahead, {CODE['GOAL_ASIDE']} in to the side", "Override manual v2.2, Appendix A")
    placed = [p[0] for p in L.fixed() + L.moving(L.LOADED)]
    for device in sorted({c["device"] for c in cables.values()}):
        n = sum(c["device"] == device for c in cables.values())
        need(placed.count(device) == n, f"{device} in the model", f"{n} wired, {placed.count(device)} placed", "cad/layout.py")
    n, tube, bore = air_cycles()
    need(n >= 10, "Claw cycles on one tank", f"{n} from {FILL_PSI:g} to {MIN_PSI:g} psi", "calculated")

    out = ["# Electronics report", "", "Written by `python electronics/check.py`. Do not edit by hand.", "",
           "## Checks", "", "| Check | Result | Against |", "|---|---|---|"]
    out += [f"| {a} | {b} | {c} |" for a, b, c in checks]
    out += ["", "## Port map", "", "| Port | Device | Part | Current limit | Cable, model route + slack |", "|---|---|---|---:|---:|"]
    for k, c in sorted(cables.items(), key=lambda t: (isinstance(t[1]["port"], str), t[1]["port"])):
        amps = f"{LIMIT_A[group(k)]:.1f} A" if c["watts"] else ""
        out.append(f"| {c['port']} | {k} | {c['device']} | {amps} | {math.ceil(spline_length(c['pts']) + SLACK_IN)} in |")
    out += ["", "## Claw air", "",
            f"- Volume moved per stroke: {tube:.1f} mL of tube and up to {bore:.1f} mL of cylinder. The tube is the bigger part, so short lines save the most air.",
            f"- {n} open-close cycles from one 200 mL tank before it drops below {MIN_PSI:g} psi (assumed lowest useful pressure).",
            f"- Pad force at {FILL_PSI:g} psi: about {grip():.0f} N each side. It falls in step with the pressure.", ""]
    with open(os.path.join(HERE, "report.md"), "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(out))
    print("\n".join(out))


if __name__ == "__main__":
    main()
