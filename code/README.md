# Robot code

Driver control and a one-Pin autonomous routine for the Override robot, in C++ for [PROS 4](https://pros.cs.purdue.edu/v5/pros-4/). It builds for the V5 with PROS kernel 4.2.3 and toolchain 14.3.1, with no warnings from this code. **It has never run on a V5 Brain.** What has been tested is listed below.

## Controls

| Control | Does |
|---|---|
| Left stick, up and down | Drive |
| Right stick, left and right | Turn. Let go while driving and the robot holds its heading |
| R1 / R2 | Intake in / out |
| L1 | Claw open or closed |
| A | Lift to the pocket. With the claw closed it waits above until you open it |
| B / Y / X | Lift to the alliance / neutral / centre goal |
| Left | Raise the Toggle bars, ready |
| L2, held | Press the Toggle bars down. Let go to raise them |
| Up | Clear a lift fault |
| Down, held as the program starts, no field connected | Direction test |
| Left / Right, while waiting on the field | Pick autonomous: the side the Alliance Goal is on, seen from the robot |
| X, while waiting on the field | Autonomous off, which is how it starts |

## Turning the Toggle

1. Empty the claw. A held object would hit the wall.
2. Press Left, then drive straight up to the wall anywhere along the Toggle until the intake wheels touch.
3. Hold L2. The bars come down on the Toggle.
4. Still holding L2, back away slowly, about 3 in.
5. Let go of L2. The bars lift clear. A Toggle only counts once no robot is touching it.

L2 does nothing while the arm is over the pocket. If the bars slip instead of turning the Toggle, raise `TOGGLE_VOLTS` in `config.hpp` a little at a time.

## Autonomous

It puts the preloaded Pin in the near Alliance Goal, backs off and brings the arm home: one Pin half, 5 points. The simulation takes 8 of the 15 seconds. It does not earn the Autonomous Win Point, which needs six halves from the alliance.

1. Use the wall at your alliance station, or the other wall on your side of the autonomous line: the audience side for red, the far side for blue. Put the robot against it, facing the field, both back wheels touching, centred on the middle tile seam. The same routine works for red and blue.
2. Stand the Pin in the open claw where the Cup sits, with your alliance's colour up. Only the half that shows in the goal scores.
3. The controller shows `AUTO OFF`. Press Right if the goal is on the robot's right, Left if it is on its left. From the alliance station wall it is on the right. From the other wall it is on the left.
4. Wait for `ok`. `ARM?` means the arm is not over the pocket or its sensor has not been set up. `NO IMU` means the Inertial Sensor is missing or still starting.

**Place it square to the wall.** The Pin's tip has 0.48 in to spare in the goal's hole. The simulated robot lands within 0.26 in, but setting it down 1 degree off moves that to 0.7 in, and the code cannot see it.

If a step takes over 3 seconds, or a sensor drops out, the robot stops and keeps the claw as it was. It does not try again.

If it always misses the same way on the real field, adjust `GOAL_AHEAD`, `GOAL_ASIDE` or `REACH` in `config.hpp`.

## Files

| File | What is in it |
|---|---|
| [include/config.hpp](include/config.hpp) | Ports, current limits and lift angles. `electronics/check.py` fails if they do not match the CAD |
| [include/control.hpp](include/control.hpp) | Stick curve, mixing, heading hold, lift control and the autonomous steps, with no hardware calls |
| [src/main.cpp](src/main.cpp) | Motors, sensors and buttons |
| [test/](test/) | Simulated tests: `python code/test/run.py` (needs g++ or the Visual Studio C++ tools) |

## What is tested

- The lift reaches each goal and returns in under 2 seconds without touching its stops, with an empty claw, a full one, and twice the expected load.
- A lift sensor that is backwards, loose or unplugged stops the lift, and it stays stopped until Up is pressed.
- A closed claw does not come down on the pocket.
- Heading hold keeps the robot within 5 degrees with one side 10% weaker.
- Autonomous lands the Pin from both sides at 5, 6.9 and 8 kg, with more and less friction, and with one side 15% weaker. It touches no wall, goal or Cup on the way, and stops when it is blocked or loses the Inertial Sensor.
- The Toggle bars push steadily for as long as they rest on something, stop at 85 degrees when nothing is under them, and rise again.
- A controller that cannot be read counts as no input, not as full stick.
- `main.cpp` also compiles against [a small stand-in](test/pros_stub/main.h) for the PROS headers, so the tests run without the V5 toolchain.

The simulation uses VEX's published motor curve and masses from the CAD. The gains are starting points.

## First time on the robot

1. Make a PROS 4 project (`pros conductor new-project`) and copy `src/` and `include/` into it. Build and upload.
2. Check that the 60T lift gear has its square 1/4 in insert. The pivot shaft has to turn with the arm, or the Rotation Sensor sees nothing.
3. **Put the wheels off the floor and keep hands clear.** Hold Down while starting the program. Each motor turns alone; the controller names it and says which way it should go. Flip the sign in `config.hpp` for any that go the wrong way. Do this before driving: motors that share gears and disagree will fight each other.
4. Set the arm over the pocket, read `raw` on the controller, and put it in `LIFT_RAW_AT_LOADED`. Raise the arm by hand; `raw` should fall. If it grows, set `LIFT_SENSOR_REVERSED` to true and read it again.
5. Lift with an empty claw first, one hand near the power button.
6. Try autonomous last, with a competition switch, an empty field and a hand on the switch. Check that the robot drives 6 in out before it turns.
