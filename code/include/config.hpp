// Ports, current limits and lift numbers. electronics/check.py compares this file with cad/layout.py.
#pragma once

namespace config {

// Smart Ports. A minus sign means the motor runs backwards for "forward", "intake" or "arm angle up".
// Worked out from the gear trains in the CAD, taking VEX's rule that a motor's forward is counterclockwise seen
// from the shaft side. PROS describes it as clockwise in one place, so run the direction test before trusting them.
// The 5.5 W motors are opposite to their neighbours because the 72:24 step adds one more gear mesh.
constexpr int DRIVE_LEFT_REAR = -11, DRIVE_LEFT_MIDDLE = -1, DRIVE_LEFT_FRONT = 2;
constexpr int DRIVE_RIGHT_REAR = 20, DRIVE_RIGHT_MIDDLE = 10, DRIVE_RIGHT_FRONT = -9;
constexpr int INTAKE_LEFT = -3, INTAKE_RIGHT = 8;
constexpr int LIFT = 7;
constexpr int LIFT_ANGLE = 4;
constexpr int HEADING = 5;
constexpr char CLAW_SOLENOID = 'A';

// Current limits in mA. Together they stay inside the battery's 20 A.
constexpr int DRIVE_MA = 2500, INTAKE_MA = 1000, LIFT_MA = 2000;

// Lift angles in degrees: 0 is straight ahead, 90 straight up, LOADED is over the pocket.
constexpr double LOADED = 211.4;
constexpr double HOVER = 145;       // a closed claw waits here: past 150 a held object would hit a Cup in the pocket
constexpr double CENTRE = 59, NEUTRAL = 27, ALLIANCE = 12;
constexpr double LIFT_MIN = 12;     // the arms meet their stops at 8 to 9
constexpr double TOGGLE_READY = 115, TOGGLE_LOW = 85;   // Toggle bars above the Toggle; as low as they may press
constexpr double TOGGLE_VOLTS = 2;  // about 20 N on the Toggle; analysis/toggle.py works it out
constexpr double LIFT_RATIO = 5;    // 12:60

// Sensor reading with the arm at LOADED. Measure it once: put the arm there and read "raw" on the controller.
constexpr double LIFT_RAW_AT_LOADED = 0;    // TODO: measure on the robot
constexpr bool LIFT_SENSOR_REVERSED = false; // TODO: raw must grow when the arm angle grows

// Autonomous, in inches. The robot starts with its back wheels on the wall, centred on the field's middle seam.
constexpr double WHEEL_TURN = 3.25 * 3.14159265358979 * 36 / 48;    // travel per turn of a blue motor
constexpr double GOAL_AHEAD = 14.49, GOAL_ASIDE = 23.54;    // Alliance Goal from the robot's centre (manual v2.2, Appendix A)
constexpr double REACH = 14.76;     // robot centre to the middle of the held Pin with the arm at ALLIANCE
constexpr double PULL_OUT = 6;      // room to turn without touching the wall

}  // namespace config
