# VEX V5: ByteForce Drivetrain and Override Robot

![Override robot, front three-quarter render](media/hero.jpg)

![status](https://img.shields.io/badge/Override%20robot-CAD%2C%20not%20built-orange) ![game](https://img.shields.io/badge/game-V5RC%20Override%202026--27-blue) ![drive](https://img.shields.io/badge/drive-55%20W%20%7C%20450%20rpm-red) ![team](https://img.shields.io/badge/2025--26-Team%202545A%20ByteForce-lightgrey)

This repo holds two separate pieces of work:

1. **2025-26, competed:** the drivetrain rework on Team 2545A "ByteForce", where I was drivetrain lead. It made the robot about **30% faster** with about **45% longer battery life**, and the team qualified for the **VEX Robotics World Championship**.
2. **2026-27, in design:** a full CAD model and electrical design for this season's game, Override. It carries the same method forward: pick the ratio from the numbers, then check the current. **It has not been built.** Every number about it is calculated from the CAD and VEX's published data.

---

## 2025-26: the ByteForce drivetrain

I reworked the gear ratios and motor cartridges, and helped design, build and program the robot.

1. Changed **one variable at a time**: gear ratio, then motor cartridge.
2. Measured how each change traded **speed against torque and current draw**.
3. Wrote the results down where the whole team could see them.

| Result | |
|---|---|
| Speed | about 30% faster than the original configuration |
| Battery life | about 45% longer |
| Season | qualified for the VEX Robotics World Championship |

A drivetrain only one person understands is a single point of failure, so I taught the younger members how it worked. As a senior, I now lead my school's robotics team.

<!-- TODO: photo of the 2545A robot: ![2545A robot](media/robot.jpg) -->
<!-- TODO: what was wrong with the original drivetrain -->
<!-- TODO: the real test data, one row per configuration: ratio, cartridge, top speed, battery life -->

---

## 2026-27: the Override robot

![Override robot turning while its lift swings a Cup over to the front](media/turntable.gif)

| | |
|---|---|
| Size | 17.3 x 17.63 x 12.66 in at the start (limit 18 x 18 x 18); 23.71 in long at full reach (limit 24) |
| Mass | about 6.4 kg, from published part masses and CAD volumes |
| Drive | 6-wheel tank, 3.25 in wheels, omni at the corners and traction in the middle; 450 rpm, 6.4 ft/s |
| Drive motors | 4 x 11 W blue + 2 x 5.5 W: **55 W, the R11 limit** |
| Intake | Two vertical rollers with 3 in flex wheels, 2 x 5.5 W, 400 rpm |
| Lift | Chain bar, 11 W green through 12:60; the chain keeps the claw level |
| Claw | Pneumatic, 25 mm stroke, 200 mL tank |
| Toggle bars | One rubber-faced bar on each lift arm; no motor or air of their own |
| Motor power | **77 W** of the 88 W allowed |
| Control | V5 Brain, 12 of 21 Smart Ports used |

| Electronics deck | Lift extended |
|---|---|
| ![electronics](media/electronics.jpg) | ![lift](media/lift.jpg) |
| **Side** | **From below** |
| ![side](media/side.jpg) | ![under](media/under.jpg) |

## Electronics

```mermaid
flowchart LR
    BAT["V5 Battery<br/>12.8 V, 20 A max"] --> BRAIN["V5 Brain"]
    BRAIN -- "1, 10, 11, 20" --> D11["4 x 11 W blue<br/>drive"]
    BRAIN -- "2, 9" --> D55["2 x 5.5 W + 72:24<br/>drive"]
    BRAIN -- "3, 8" --> IN["2 x 5.5 W<br/>intake"]
    BRAIN -- "7" --> LIFT["11 W green<br/>lift"]
    ROT["Rotation Sensor<br/>lift angle"] -- "4" --> BRAIN
    IMU["Inertial Sensor<br/>heading"] -- "5" --> BRAIN
    RADIO["V5 Radio"] -- "21" --> BRAIN
    BRAIN -- "3-wire A" --> SOL["Double-acting<br/>solenoid"]
    TANK["200 mL tank<br/>100 psi"] --> REG["Regulator<br/>and gauge"] --> SOL --> CLAW["Claw cylinder"]
```

### Power budget

Nine motors at their 2.5 A limit would ask for 22.5 A. The battery gives 20 A. Without a plan, a pushing match with the lift moving would hit that ceiling and the drive would sag. So [the robot code](code/) sets a current limit on each motor, and the drive gets first call:

| Group | Motors | Limit each | Total |
|---|---|---:|---:|
| Drive | 4 x 11 W, 2 x 5.5 W | 2.5 A | 15 A |
| Intake | 2 x 5.5 W | 1.0 A | 2 A |
| Lift | 1 x 11 W | 2.0 A | 2 A |
| Brain, radio, sensors, solenoid | | assumed | 1 A |
| **Sum** | | | **20 A of 20 A** |

Even with every motor at its limit for the full two minutes, that is 8.5 Wh of the battery's 12.8 Wh.

### Port map

| Port | Device | | Port | Device |
|---|---|---|---|---|
| 1 | Drive left middle, 11 W | | 9 | Drive right front, 5.5 W |
| 2 | Drive left front, 5.5 W | | 10 | Drive right middle, 11 W |
| 3 | Intake left, 5.5 W | | 11 | Drive left rear, 11 W |
| 4 | Lift angle sensor | | 20 | Drive right rear, 11 W |
| 5 | Inertial Sensor | | 21 | Radio |
| 7 | Lift, 11 W | | 3-wire A | Claw solenoid |
| 8 | Intake right, 5.5 W | | | |

Left-side motors plug into the left end of the Brain and right-side motors into the right end, so no motor cable crosses the robot. The radio stands on 1 in nylon standoffs at a rear corner, clear of the metal around it (R14).

### What is checked

[electronics/check.py](electronics/check.py) reads the same data the CAD is drawn from, so the wiring in the pictures is the wiring that was checked. It fails on any broken limit and writes [electronics/report.md](electronics/report.md), including a length for every cable.

| Check | Result |
|---|---|
| Drive motor power (R11) | 55 W of 55 W |
| Total motor power (R10) | 77 W of 88 W |
| Ports | 12 Smart, 1 three-wire, none used twice |
| Battery current with the limits above | 20 A of 20 A |
| Energy, worst case for a full match | 8.5 Wh of 12.8 Wh |
| Every wired device is in the model | yes |
| Ports in the robot code match the wiring | yes |
| Claw cycles on one tank, 100 to 40 psi | 16 |

## Why 36:48

![ratio study](analysis/ratios.png)

[analysis/drivetrain.py](analysis/drivetrain.py) models each motor from VEX's published curves and drives a 6.5 kg robot from rest.

| Ratio | Wheel speed | Top speed | Stall push | 24 in | 72 in | Motor heat over 72 in |
|---|---:|---:|---:|---:|---:|---:|
| 36:72 | 300 rpm | 4.3 ft/s | 76 N | 0.54 s | 1.48 s | 0.5 A²s |
| 36:60 | 360 rpm | 5.1 ft/s | 63 N | 0.48 s | 1.26 s | 0.9 A²s |
| **36:48** | **450 rpm** | **6.4 ft/s** | **50 N** | **0.45 s** | **1.07 s** | **1.4 A²s** |
| 48:48 | 600 rpm | 8.5 ft/s | 38 N | 0.47 s | 0.94 s | 2.4 A²s |

- **36:48 is the quickest of the four over 24 in**, the short moves between goals.
- 48:48 wins 0.13 s over 72 in. It pays with 25% less push and about 70% more motor heat.
- 36:72 and 36:60 push harder, but a 6.5 kg robot slips at about 64 N if grip is 1.0. So 12 N of what 36:72 can push would only spin the wheels.

The robot mass is estimated, and grip and gear efficiency are assumed. The order held for masses from 5 to 8 kg over 72 in.

## Turning the Toggle

A Toggle set to your colour makes every yellow Pin half in that quadrant's goals count for you, at 10 points each. The robot turns it with a 9-hole C-channel bolted across each lift arm, faced with anti-slip mat.

![The four steps of turning the Toggle](analysis/toggle.png)

It uses the lift and the drive, so it adds no motor, air or current. On your own side of the field one pass turns yellow to your colour. On the other side it takes two, because the opponent's colour comes first.

[analysis/toggle.py](analysis/toggle.py) works through the motion for both kinds of field wall:

| | Portable wall | Metal wall |
|---|---:|---:|
| Turned by the bars, rubber grip 0.4 | 75 degrees | 68 degrees |
| Turned by the bars, rubber grip 1.0 | 119 degrees | 119 degrees |
| Robot backs up | 1.3 to 2.1 in | 1.2 to 2.1 in |

A three-sided bar tips over to its next face after 60 degrees. **This is a calculation, not a test on a field.** It leaves out the friction in the Toggle's own bearings, and where the Toggle sits on a metal wall is assumed. The lift presses with about 20 N.

## Robot code

[code/](code/) has the driver control in C++ for PROS: arcade drive with heading hold, intake, claw, and a lift that moves to each goal at the press of a button. **It has only been simulated**, on VEX's motor curve and masses from the CAD. It builds for the V5 with PROS 4.2.3 but has not run on a Brain.

- The lift compares its Rotation Sensor with the motor's own encoder. If they drift 15 degrees apart, from a loose shaft, a pulled cable or a sensor mounted backwards, it stops and warns the driver.
- It learns how heavy the load is once it arrives, so a full claw does not hang low.
- It will not lower a closed claw onto the pocket.
- The Toggle bars press with a fixed, light push, so holding the button down does not build up force.
- Autonomous puts the preloaded Pin in the near Alliance Goal in about 8 simulated seconds. If anything blocks it or a sensor drops out, it stops.
- A direction test turns one motor at a time, for the first power-up.

In the simulation it goes from the pocket to any goal in 1.4 to 1.7 seconds. [code/README.md](code/README.md) has the controls and the first-run steps.

## Design decisions

| Decision | Why |
|---|---|
| 4 x 11 W + 2 x 5.5 W drive | Six 11 W motors would be 66 W, and R11 stops at 55 W. This mix uses every watt allowed. |
| 72:24 step on the 5.5 W motors | They turn at 200 rpm. The step brings them to 600 rpm so they share the gear line with the blue motors. |
| Six wheels, traction in the middle | The omnis let it turn; the traction pair resists a sideways shove. |
| Air for the claw, not a motor | Holding a grip costs no current, and 11 W stays free. |
| Chain bar | The claw stays level from the pocket to the goal with one motor. |
| Toggle bars on the lift arms | The claw hangs too low to reach over the Toggle, and pushing its lower edge stalls part way. Dragging the top works with the motors already there. |
| Pads close at the waist | The Pin's rim and the Cup's narrow middle rest on the pads, so the grip does not depend on friction alone. |

## What the checks caught

- **The first drive was illegal.** It had six 11 W motors. The 88 W total passed, but the separate 55 W drive limit did not. The drive was reworked, and the check now fails on it.
- **The claw cylinder did not fit.** The first sketch left 3.44 in for a cylinder that needs about 4.41 in. The jaw tails moved outward to take it.
- **The battery was over-asked** by 2.5 A before the current limits.
- **The boost gear hit the pocket's support bracket.** The bracket moved back 1.5 in.
- **Full reach was 0.02 in under the limit.** The drive rails lost one hole at each end, and the claw hardware in front of the object got thinner. The arm kept its length, because the centre goal has only 0.23 in to spare.
- **The lift code could drop a closed claw on the pocket.** A small overshoot made it think the claw was already there. A simulated test found it before a robot did.

## Status

- [x] Drive, intake, lift and claw modelled
- [x] Electronics placed and wired in the model, power and ports checked
- [x] Lift swept through its travel in 10 degree steps holding a Cup: nothing hits, and it stops between 8 and 9 degrees
- [x] Full reach brought from 23.98 to 23.71 in (SG2 allows 24), with the object held just as far out
- [ ] The Cup and Pin the lift can place: it reaches the alliance and neutral goals, but the centre goal leaves only 0.23 in, and a Cup on a neutral-goal Pin does not fit
- [ ] Measure the radio, Inertial Sensor and Rotation Sensor. VEX publishes no sizes, so theirs are estimates
- [ ] License plates and their mounts
- [x] Robot code written: current limits, lift control, heading hold; tested in simulation
- [x] Robot code builds for the V5 with PROS 4.2.3
- [ ] Run it on a Brain, measure the lift sensor offset and tune
- [x] Autonomous routine for the preloaded Pin, tested in simulation
- [x] Toggle bars designed, in the model and in the driver code
- [ ] Try the Toggle bars on a real Toggle
- [ ] Autonomous: more Pins, and the Toggle
- [ ] Build it, then replace the calculated numbers with measured ones

## Repo map

| Path | What is in it |
|---|---|
| [cad/layout.py](cad/layout.py) | Where every part, cable and air line sits. The single source for the CAD and the checks |
| [cad/fusion_robot.py](cad/fusion_robot.py) | Draws the robot in Autodesk Fusion |
| [cad/override_robot.step](cad/override_robot.step), [.f3d](cad/override_robot.f3d) | The model, ready to open |
| [electronics/](electronics/) | Power, port, wiring and air checks, and their report |
| [code/](code/) | Robot code and its simulated tests |
| [analysis/](analysis/) | Gear ratio study, and the Toggle calculation |
| [media/](media/) | Renders |

[cad/README.md](cad/README.md) explains how to change the model.

## Tools and sources

Autodesk Fusion (CAD) · C++ (robot code) · Python (Fusion API, checks, analysis)

Motor, battery, Brain and pneumatics data: [VEX Library](https://kb.vex.com). Game piece sizes and rules: [Override game manual](https://manuals.vex.com/v5/override/v2.2/appendix-a/). The motor curve below the published limits is a fit to that data, not a VEX figure.

More projects: [Achilles](https://github.com/Yruea/Achilles) · [Angosta One](https://github.com/Yruea/AngostaOne) · [profile](https://github.com/Yruea)
