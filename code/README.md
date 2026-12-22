# Robot code

Driver control for the Override robot, in C++ for [PROS 4](https://pros.cs.purdue.edu/v5/pros-4/). It builds for the V5 with PROS kernel 4.2.3 and toolchain 14.3.1, with no warnings from this code. **It has never run on a V5 Brain.** What has been tested is listed below.

## Controls

| Control | Does |
|---|---|
| Left stick, up and down | Drive |
| Right stick, left and right | Turn. Let go while driving and the robot holds its heading |
| R1 / R2 | Intake in / out |
| L1 | Claw open or closed |
| A | Lift to the pocket. With the claw closed it waits above until you open it |
| B / Y / X | Lift to the alliance / neutral / centre goal |
| Up | Clear a lift fault |
| Down, held as the program starts, no field connected | Direction test |

## Files

| File | What is in it |
|---|---|
| [include/config.hpp](include/config.hpp) | Ports, current limits and lift angles. `electronics/check.py` fails if they do not match the CAD |
| [include/control.hpp](include/control.hpp) | Stick curve, mixing, heading hold and lift control, with no hardware calls |
| [src/main.cpp](src/main.cpp) | Motors, sensors and buttons |
| [test/](test/) | Simulated tests: `python code/test/run.py` (needs g++ or the Visual Studio C++ tools) |

## What is tested

- The lift reaches each goal and returns in under 2 seconds without touching its stops, with an empty claw, a full one, and twice the expected load.
- A lift sensor that is backwards, loose or unplugged stops the lift, and it stays stopped until Up is pressed.
- A closed claw does not come down on the pocket.
- Heading hold keeps the robot within 5 degrees with one side 10% weaker.
- A controller that cannot be read counts as no input, not as full stick.
- `main.cpp` also compiles against [a small stand-in](test/pros_stub/main.h) for the PROS headers, so the tests run without the V5 toolchain.

The simulation uses VEX's published motor curve and masses from the CAD. The gains are starting points.

## First time on the robot

1. Make a PROS 4 project (`pros conductor new-project`) and copy `src/` and `include/` into it. Build and upload.
2. Check that the 60T lift gear has its square 1/4 in insert. The pivot shaft has to turn with the arm, or the Rotation Sensor sees nothing.
3. **Put the wheels off the floor and keep hands clear.** Hold Down while starting the program. Each motor turns alone; the controller names it and says which way it should go. Flip the sign in `config.hpp` for any that go the wrong way. Do this before driving: motors that share gears and disagree will fight each other.
4. Set the arm over the pocket, read `raw` on the controller, and put it in `LIFT_RAW_AT_LOADED`. Raise the arm by hand; `raw` should fall. If it grows, set `LIFT_SENSOR_REVERSED` to true and read it again.
5. Lift with an empty claw first, one hand near the power button.

There is no autonomous routine yet. `autonomous()` holds still.
