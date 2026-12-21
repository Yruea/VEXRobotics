# CAD

Open `override_robot.step` in any CAD program, or `override_robot.f3d` in Fusion.

## Change something

1. Edit [layout.py](layout.py) to move a part, reroute a cable or change a port. Edit the part's function in [fusion_robot.py](fusion_robot.py) to change its shape.
2. Open the design in Fusion and run this from a Fusion script:

   ```python
   import runpy
   import adsk.core, adsk.fusion

   def run(context):
       robot = runpy.run_path(r"<path to this repo>\cad\fusion_robot.py")
       design = adsk.fusion.Design.cast(adsk.core.Application.get().activeProduct)
       robot["update"](design, {"V5 Brain"})    # names of the parts whose shape changed; leave out if none
       robot["check"](design)                    # size limit, and every overlap
   ```

3. Run `python electronics/check.py` from the repo root.

`update` edits the open design in place and draws only missing or named parts. In an empty design it draws the whole robot, which takes several minutes. `pose(design, degrees)` swings the lift; 0 is straight ahead and -148.6 is the loaded position.

## What to know

- Units are inches: X right, Y forward, Z up, floor at Z 0.
- `check` lists overlaps. Meshing gear teeth and cables seated in their plugs are expected; anything else is a clash.
- Thread, zip ties and most assembly screws are not modelled.
- Sizes of the radio, Inertial Sensor and Rotation Sensor are estimates, and the claw cylinder's length is extrapolated from the two sizes VEX lists.
- The game pieces are drawn round from the manual's drawings.
