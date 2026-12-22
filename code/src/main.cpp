// Override robot. PROS 4.
//
// Left stick: drive     Right stick: turn     R1 / R2: intake in / out     L1: claw
// Left: Toggle bars up, ready     L2, held: press them down, then back away from the wall
// A: lift to the pocket     B / Y / X: alliance / neutral / centre goal     Up: clear a lift fault
// Down, held at the start and with no field connected: direction test
// Before a match, on the field: Left / Right pick the side the Alliance Goal is on for autonomous, X turns it off
#include "main.h"
#include <algorithm>
#include <cmath>
#include "config.hpp"
#include "control.hpp"

namespace {

using pros::MotorGears;
constexpr int STEP_MS = 10;
constexpr double DT = STEP_MS / 1000.0;

pros::MotorGroup left_blue({config::DRIVE_LEFT_REAR, config::DRIVE_LEFT_MIDDLE}, MotorGears::blue, pros::MotorUnits::degrees);
pros::MotorGroup right_blue({config::DRIVE_RIGHT_REAR, config::DRIVE_RIGHT_MIDDLE}, MotorGears::blue, pros::MotorUnits::degrees);
pros::Motor left_boost(config::DRIVE_LEFT_FRONT, MotorGears::green);
pros::Motor right_boost(config::DRIVE_RIGHT_FRONT, MotorGears::green);
pros::MotorGroup intake({config::INTAKE_LEFT, config::INTAKE_RIGHT}, MotorGears::green);
pros::Motor lift_motor(config::LIFT, MotorGears::green, pros::MotorUnits::degrees);
pros::Rotation lift_sensor(config::LIFT_ANGLE);
pros::Imu imu(config::HEADING);
pros::adi::DigitalOut claw(config::CLAW_SOLENOID);
pros::Controller master(pros::E_CONTROLLER_MASTER);

bool claw_closed = false;
int auto_side = 0;          // -1 left, 1 right, 0 off
control::Lift lift;

// Compared with 1 because a failed read returns a huge number, which is not a press.
bool held(pros::controller_digital_e_t b) { return master.get_digital(b) == 1; }
bool pressed(pros::controller_digital_e_t b) { return master.get_digital_new_press(b) == 1; }

int millivolts(double share) { return static_cast<int>(std::lround(share * 12000)); }

// The 5.5 W motors are geared so that the same share of full voltage gives the same wheel speed as the blue ones.
void drive(control::Sides s) {
    left_blue.move_voltage(millivolts(s.left));
    left_boost.move_voltage(millivolts(s.left));
    right_blue.move_voltage(millivolts(s.right));
    right_boost.move_voltage(millivolts(s.right));
}

double lift_raw() {
    const auto r = lift_sensor.get_angle();
    return r == PROS_ERR ? NAN : r / 100.0;
}

double arm() { return control::arm_angle(lift_raw()); }
double heading() { return imu.is_calibrating() ? NAN : imu.get_rotation(); }

void grip(bool closed) {
    claw_closed = closed;
    claw.set_value(closed);
}

void run_lift(double angle, double motor) {
    const double volts = lift.update(angle, motor, claw_closed, DT);
    if (lift.fault()) lift_motor.brake();
    else lift_motor.move_voltage(millivolts(volts / 12));
}

// Inches driven: each side's average, then the middle of the two. A missing motor is left out; a missing side gives NAN.
double travel() {
    double sum = 0;
    for (const pros::MotorGroup* g : {&left_blue, &right_blue}) {
        double side = 0;
        int n = 0;
        for (double x : g->get_position_all())
            if (std::isfinite(x)) side += x, ++n;
        sum += n ? side / n : NAN;
    }
    return sum / 2 / 360 * config::WHEEL_TURN;
}

// Runs while the robot waits on the field. PROS ends it when the robot is enabled.
void choose_autonomous() {
    for (int tick = 0;; ++tick) {
        if (pressed(pros::E_CONTROLLER_DIGITAL_LEFT)) auto_side = -1;
        if (pressed(pros::E_CONTROLLER_DIGITAL_RIGHT)) auto_side = 1;
        if (pressed(pros::E_CONTROLLER_DIGITAL_X)) auto_side = 0;
        if (tick % 10 == 0) {
            const char* problem = auto_side == 0 ? "" : !std::isfinite(heading()) ? "NO IMU" : !(std::abs(arm() - config::LOADED) < 10) ? "ARM?" : "ok";
            master.print(0, 0, "AUTO %-5s %-6s", auto_side < 0 ? "LEFT" : auto_side > 0 ? "RIGHT" : "OFF", problem);
        }
        pros::delay(25);
    }
}

double hottest() {
    double t = 0;
    for (const pros::MotorGroup* g : {&left_blue, &right_blue, &intake})
        for (double x : g->get_temperature_all())
            if (std::isfinite(x)) t = std::max(t, x);
    for (const pros::Motor* m : {&left_boost, &right_boost, &lift_motor})
        if (const double x = m->get_temperature(); std::isfinite(x)) t = std::max(t, x);
    return t;
}

// Turns one motor at a time, slowly, and names it on the controller. Wheels off the floor and hands clear.
void direction_test() {
    struct Step { const char* name; int port; int mv; int ms; };
    const Step steps[] = {
        {"L rear   fwd ", config::DRIVE_LEFT_REAR, 2500, 1000},   {"L middle fwd ", config::DRIVE_LEFT_MIDDLE, 2500, 1000},
        {"L front  fwd ", config::DRIVE_LEFT_FRONT, 2500, 1000},  {"R rear   fwd ", config::DRIVE_RIGHT_REAR, 2500, 1000},
        {"R middle fwd ", config::DRIVE_RIGHT_MIDDLE, 2500, 1000}, {"R front  fwd ", config::DRIVE_RIGHT_FRONT, 2500, 1000},
        {"Intake L in  ", config::INTAKE_LEFT, 2500, 1000},       {"Intake R in  ", config::INTAKE_RIGHT, 2500, 1000},
        {"Lift lifts   ", config::LIFT, -3000, 250},
    };
    for (const auto& s : steps) {
        master.set_text(0, 0, s.name);
        pros::delay(1000);
        pros::Motor m(static_cast<std::int8_t>(s.port));
        m.move_voltage(s.mv);
        pros::delay(s.ms);
        m.brake();
        pros::delay(700);
    }
    master.set_text(0, 0, "Test done    ");
}

}  // namespace

void initialize() {
    left_blue.set_current_limit_all(config::DRIVE_MA);
    right_blue.set_current_limit_all(config::DRIVE_MA);
    left_boost.set_current_limit(config::DRIVE_MA);
    right_boost.set_current_limit(config::DRIVE_MA);
    intake.set_current_limit_all(config::INTAKE_MA);
    lift_motor.set_current_limit(config::LIFT_MA);
    lift_motor.set_brake_mode(pros::MotorBrake::hold);
    lift_sensor.set_reversed(config::LIFT_SENSOR_REVERSED);
    claw.set_value(false);      // open
    imu.reset(true);            // about 2 s; the robot must not move
}

void disabled() { choose_autonomous(); }
void competition_initialize() { choose_autonomous(); }

// Keeps looping after the routine ends, so the arm is held until the driver takes over.
void autonomous() {
    if (auto_side == 0) return;
    control::Autonomous routine;
    lift.start(arm(), lift_motor.get_position());
    routine.start(auto_side, travel(), heading(), arm());
    std::uint32_t now = pros::millis();
    while (true) {
        const double angle = arm();
        const auto out = routine.update(travel(), heading(), angle, lift.fault(), DT);
        drive(out.drive);
        grip(out.grip);
        lift.go_to(out.lift);
        run_lift(angle, lift_motor.get_position());
        pros::Task::delay_until(&now, STEP_MS);
    }
}

void opcontrol() {
    if (held(pros::E_CONTROLLER_DIGITAL_DOWN) && !pros::competition::is_connected()) direction_test();

    control::HeadingHold hold;
    lift.start(arm(), lift_motor.get_position());
    bool warned = false, pressing = false;
    int tick = 0;
    std::uint32_t now = pros::millis();

    while (true) {
        const double throttle = control::stick(master.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y));
        const double turn = control::stick(master.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X));
        drive(control::arcade(throttle, hold.update(throttle, turn, heading(), DT)));

        const int in = held(pros::E_CONTROLLER_DIGITAL_R1) - held(pros::E_CONTROLLER_DIGITAL_R2);
        intake.move_voltage(in * 12000);

        if (pressed(pros::E_CONTROLLER_DIGITAL_L1)) grip(!claw_closed);

        const double raw = lift_raw(), angle = control::arm_angle(raw), motor = lift_motor.get_position();
        if (pressed(pros::E_CONTROLLER_DIGITAL_A)) lift.go_to(config::LOADED);
        if (pressed(pros::E_CONTROLLER_DIGITAL_B)) lift.go_to(config::ALLIANCE);
        if (pressed(pros::E_CONTROLLER_DIGITAL_Y)) lift.go_to(config::NEUTRAL);
        if (pressed(pros::E_CONTROLLER_DIGITAL_X)) lift.go_to(config::CENTRE);
        if (pressed(pros::E_CONTROLLER_DIGITAL_LEFT)) lift.go_to(config::TOGGLE_READY);
        const bool press = held(pros::E_CONTROLLER_DIGITAL_L2);
        lift.press(press);
        if (pressing && !press && angle < config::TOGGLE_READY) lift.go_to(config::TOGGLE_READY);
        pressing = press;
        if (pressed(pros::E_CONTROLLER_DIGITAL_UP)) lift.start(angle, motor);
        run_lift(angle, motor);

        if (lift.fault() && !warned) master.rumble("- -");
        else if (tick % 25 == 0) {      // the controller takes one message every 50 ms
            if (lift.fault()) master.print(0, 0, "LIFT FAULT raw%3.0f ", raw);
            else master.print(0, 0, "raw%3.0f %2.0fC %3.0f%% ", raw, hottest(), pros::battery::get_capacity());
        }
        warned = lift.fault();
        ++tick;
        pros::Task::delay_until(&now, STEP_MS);
    }
}
