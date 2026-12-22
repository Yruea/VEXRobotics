# Electronics report

Written by `python electronics/check.py`. Do not edit by hand.

## Checks

| Check | Result | Against |
|---|---|---|
| Drive motor power | 55 W of 55 W | R11 |
| Total motor power | 77 W of 88 W | R10 |
| Smart Ports | 12 of 21 used, none twice | V5 Brain |
| 3-wire ports | 1 of 8 used, no motor on them | R10, V5 Brain |
| Battery current, every motor at its limit | 19 A + 1 A reserve of 20 A (without limits: 22.5 A) | V5 Battery |
| Motor current limits | none above 2.5 A | V5 Smart Motor |
| Energy for a match, worst case | 8.5 Wh of 12.8 Wh with every motor at its limit for all 120 s | V5 Battery |
| Ports in the robot code | 11 match the wiring | code/include/config.hpp |
| Lift height, alliance goal | object 1.48 in above the goal | code/include/config.hpp |
| Lift height, neutral goal | object 0.56 in above the goal | code/include/config.hpp |
| Lift height, centre goal | object 0.19 in above the goal | code/include/config.hpp |
| Held object over the pocket | 7.11 in up; a Cup in the pocket is 6.48 in tall | code/include/config.hpp |
| Lift travel in the code | 12 to 211.4 degrees, inside the stops | cad/layout.py |
| Reach used by autonomous | 14.76 in from the robot's centre | cad/layout.py |
| Alliance Goal position in the code | 14.49 in ahead, 23.54 in to the side | Override manual v2.2, Appendix A |
| Double-acting solenoid in the model | 1 wired, 1 placed | cad/layout.py |
| V5 Battery in the model | 1 wired, 1 placed | cad/layout.py |
| V5 Inertial Sensor in the model | 1 wired, 1 placed | cad/layout.py |
| V5 Radio in the model | 1 wired, 1 placed | cad/layout.py |
| V5 Rotation Sensor in the model | 1 wired, 1 placed | cad/layout.py |
| V5 Smart Motor 11W (blue) in the model | 4 wired, 4 placed | cad/layout.py |
| V5 Smart Motor 11W (green, lift) in the model | 1 wired, 1 placed | cad/layout.py |
| V5 Smart Motor 5.5W in the model | 4 wired, 4 placed | cad/layout.py |
| Claw cycles on one tank | 16 from 100 to 40 psi | calculated |

## Port map

| Port | Device | Part | Current limit | Cable, model route + slack |
|---|---|---|---:|---:|
| 1 | drive left middle | V5 Smart Motor 11W (blue) | 2.5 A | 6 in |
| 2 | drive left front | V5 Smart Motor 5.5W | 2.5 A | 11 in |
| 3 | intake left | V5 Smart Motor 5.5W | 1.0 A | 12 in |
| 4 | lift angle | V5 Rotation Sensor |  | 17 in |
| 5 | heading | V5 Inertial Sensor |  | 3 in |
| 7 | lift | V5 Smart Motor 11W (green, lift) | 2.0 A | 16 in |
| 8 | intake right | V5 Smart Motor 5.5W | 1.0 A | 12 in |
| 9 | drive right front | V5 Smart Motor 5.5W | 2.5 A | 11 in |
| 10 | drive right middle | V5 Smart Motor 11W (blue) | 2.5 A | 7 in |
| 11 | drive left rear | V5 Smart Motor 11W (blue) | 2.5 A | 7 in |
| 20 | drive right rear | V5 Smart Motor 11W (blue) | 2.5 A | 7 in |
| 21 | radio | V5 Radio |  | 6 in |
| A | claw solenoid | Double-acting solenoid |  | 7 in |
| BAT | battery | V5 Battery |  | 5 in |

## Claw air

- Volume moved per stroke: 4.0 mL of tube and up to 2.0 mL of cylinder. The tube is the bigger part, so short lines save the most air.
- 16 open-close cycles from one 200 mL tank before it drops below 40 psi (assumed lowest useful pressure).
- Pad force at 100 psi: about 13 N each side. It falls in step with the pressure.
