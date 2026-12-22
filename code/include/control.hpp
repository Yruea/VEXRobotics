// Control maths with no hardware in it, so test/control_test.cpp can run it on a computer.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include "config.hpp"

namespace control {

// Joystick -127..127 to -1..1, with a dead zone and a softer middle. A failed read is a huge number: treat it as no input.
inline double stick(int raw) {
    if (raw < -127 || raw > 127) return 0;
    const double x = raw / 127.0;
    if (std::abs(x) < 0.05) return 0;
    return 0.4 * x + 0.6 * x * x * x;
}

struct Sides { double left, right; };

// Throttle and turn (right positive) to the two sides. Scales both when one would pass full power, so turns keep their shape.
inline Sides arcade(double throttle, double turn) {
    const double l = throttle + turn, r = throttle - turn;
    const double m = std::max({1.0, std::abs(l), std::abs(r)});
    return {l / m, r / m};
}

// Keeps the robot straight while the driver drives without turning. Heading grows clockwise, as the Inertial Sensor reports it.
class HeadingHold {
public:
    double update(double throttle, double turn, double heading, double dt) {
        if (!std::isfinite(heading)) {              // sensor missing: plain driving
            locked_ = known_ = false;
            return turn;
        }
        const double rate = known_ ? (heading - last_) / dt : 0;
        last_ = heading;
        known_ = true;
        if (turn != 0 || throttle == 0) {
            locked_ = false;
            return turn;
        }
        if (!locked_) {
            if (std::abs(rate) > 30) return 0;      // let the last turn finish first
            locked_ = true;
            target_ = heading;
        }
        return std::clamp(0.02 * (target_ - heading) - 0.0015 * rate, -0.3, 0.3);
    }

private:
    bool locked_ = false, known_ = false;
    double target_ = 0, last_ = 0;
};

// Sensor reading (0 to 360) to arm angle. The arm works between 8 and 212, so -90 to 270 never wraps in use.
inline double arm_angle(double raw) {
    const double a = std::fmod(raw - config::LIFT_RAW_AT_LOADED + config::LOADED + 90 + 720, 360);
    return a - 90;
}

// A position that moves to a target with limited speed and acceleration.
struct Ramp {
    double at = 0, speed = 0;
    void update(double target, double top, double accel, double dt) {
        const double left = target - at;
        const double want = std::copysign(std::min({top, std::sqrt(2 * accel * std::abs(left)), std::abs(left) / dt}), left);
        speed += std::clamp(want - speed, -accel * dt, accel * dt);
        at += speed * dt;
    }
};

// Moves the arm to an angle along a speed-limited path and holds it there.
class Lift {
public:
    static constexpr double SPEED = 150, ACCEL = 300;       // deg/s, deg/s2
    static constexpr double G = 1.0, V = 0.041, P = 0.6, D = 0.01, I = 1.5;     // volts; from the simulation, tune on the robot
    static constexpr double DISAGREE = 15;                  // deg between sensor and motor before it stops

    // Call when control starts and to clear a fault: hold where the arm is now.
    void start(double angle, double motor_deg) {
        fault_ = !std::isfinite(angle) || !std::isfinite(motor_deg);
        target_ = goal_ = last_ = angle;
        path_ = {angle, 0};
        extra_ = 0;
        pressing_ = false;
        offset_ = angle - motor_deg / config::LIFT_RATIO;
    }

    void go_to(double angle) { goal_ = std::clamp(angle, config::LIFT_MIN, config::LOADED); }

    // Presses the Toggle bars down with a fixed, light push instead of driving to an angle. Only from TOGGLE_READY or below.
    void press(bool on) { pressing_ = on; }

    // Volts for the motor. Zero after a fault, when the caller must brake instead.
    double update(double angle, double motor_deg, bool claw_closed, double dt) {
        // A lost sensor, a loose shaft or a wrong sign all show up as the two readings drifting apart.
        if (!std::isfinite(angle) || !std::isfinite(motor_deg) ||
            std::abs(angle - motor_deg / config::LIFT_RATIO - offset_) > DISAGREE) fault_ = true;
        if (fault_) return 0;

        if (pressing_ && angle > config::TOGGLE_LOW && angle < config::TOGGLE_READY + 5) {
            goal_ = path_.at = last_ = angle;       // so letting go, or reaching the bottom, holds the arm there
            path_.speed = extra_ = 0;
            return G * std::cos(angle * 3.14159265358979 / 180) - config::TOGGLE_VOLTS;
        }

        // A closed claw coming back would hit the Cup in the pocket. One already in the pocket may close and leave.
        // The 15 degrees keep a small overshoot at HOVER from counting as "already in the pocket".
        target_ = claw_closed && angle < config::HOVER + 15 ? std::min(goal_, config::HOVER) : goal_;

        path_.update(target_, SPEED, ACCEL, dt);

        // Learns the load once the path has arrived, so a full claw does not hang low. It is part of the weight, so it
        // follows the arm angle like G does, and starts over when the claw picks up or lets go.
        const double pull = std::cos(angle * 3.14159265358979 / 180);
        if (claw_closed != was_closed_) extra_ = 0;
        was_closed_ = claw_closed;
        if (std::abs(target_ - path_.at) < 2 && std::abs(pull) > 0.3)
            extra_ = std::clamp(extra_ + std::copysign(I, pull) * (path_.at - angle) * dt, -2.5, 2.5);

        const double rate = (angle - last_) / dt;
        last_ = angle;
        const double volts = (G + extra_) * pull + V * path_.speed + P * (path_.at - angle) + D * (path_.speed - rate);
        return std::clamp(volts, -12.0, 12.0);
    }

    bool fault() const { return fault_; }
    double target() const { return target_; }

private:
    bool fault_ = true;         // no movement before start()
    bool was_closed_ = false, pressing_ = false;
    double goal_ = 0, target_ = 0, last_ = 0, offset_ = 0, extra_ = 0;
    Ramp path_;
};

// Autonomous: puts the preloaded Pin in the near Alliance Goal, backs off and brings the arm home.
// Each step waits until the robot, the arm and the clock are all done. A step that takes too long stops the routine for
// good with the claw as it was, because the robot is then not where it thinks it is.
class Autonomous {
public:
    static constexpr double SPEED = 30, ACCEL = 60, TURN_SPEED = 150, TURN_ACCEL = 300;    // in and degrees, per s
    static constexpr double DRIVE_V = 1 / 76.6, DRIVE_P = 0.12, DRIVE_D = 0.018, DRIVE_I = 0.30;     // share of full power; from the simulation
    static constexpr double TURN_V = 1 / 627.0, TURN_P = 0.022, TURN_D = 0.003, TURN_I = 0.05;
    static constexpr double NEAR_IN = 0.25, NEAR_DEG = 0.7, NEAR_ARM = 2.5, SETTLE = 0.15, TIMEOUT = 3;

    struct Out { Sides drive; double lift; bool grip; };

    // side: -1 when the Alliance Goal is on the robot's left, 1 on its right, 0 to stay still.
    void start(int side, double travel, double heading, double arm) {
        const double ahead = config::GOAL_AHEAD - config::PULL_OUT;
        const double bearing = side * std::atan2(config::GOAL_ASIDE, ahead) * 180 / 3.14159265358979;
        const double at_goal = config::PULL_OUT + std::hypot(ahead, config::GOAL_ASIDE) - config::REACH;
        steps_ = {{
            {0, 0, config::LOADED, true, 0.3},                      // grip the Pin
            {config::PULL_OUT, 0, config::ALLIANCE, true, 0},
            {config::PULL_OUT, bearing, config::ALLIANCE, true, 0},
            {at_goal, bearing, config::ALLIANCE, true, 0.2},
            {at_goal, bearing, config::ALLIANCE, false, 0.4},       // let go
            {at_goal - 6, bearing, config::ALLIANCE, false, 0},
            {at_goal - 6, bearing, config::LOADED, false, 0},
        }};
        travel0_ = last_travel_ = travel;
        heading0_ = last_ = heading;
        // An arm away from the pocket has no Pin in it, or its sensor has not been set up.
        state_ = side != 0 && std::isfinite(travel) && std::isfinite(heading) && std::abs(arm - config::LOADED) < 10 ? RUN : STOPPED;
        drive_ = turn_ = {};
        step_ = 0;
        time_ = still_ = drive_extra_ = turn_extra_ = 0;
        out_ = {{0, 0}, arm, false};
    }

    Out update(double travel, double heading, double arm, bool lift_fault, double dt) {
        out_.drive = {0, 0};
        if (state_ != RUN) return out_;
        if (lift_fault || !std::isfinite(travel) || !std::isfinite(heading) || time_ > TIMEOUT) {
            state_ = STOPPED;
            out_.lift = arm;        // hold the arm where it is
            return out_;
        }
        const Step& s = steps_[step_];
        out_.lift = s.lift;
        out_.grip = s.grip;
        drive_.update(s.travel, SPEED, ACCEL, dt);
        turn_.update(s.heading, TURN_SPEED, TURN_ACCEL, dt);
        const double speed = (travel - last_travel_) / dt, rate = (heading - last_) / dt;
        last_travel_ = travel;
        last_ = heading;
        const double off = drive_.at - (travel - travel0_), spin = turn_.at - (heading - heading0_);
        // These sums push through friction once the planned move is over.
        if (std::abs(drive_.at - s.travel) < 0.1 && std::abs(turn_.at - s.heading) < 0.3) {
            drive_extra_ = std::clamp(drive_extra_ + DRIVE_I * off * dt, -0.1, 0.1);
            turn_extra_ = std::clamp(turn_extra_ + TURN_I * spin * dt, -0.15, 0.15);
        }
        out_.drive = arcade(DRIVE_V * drive_.speed + DRIVE_P * off + DRIVE_D * (drive_.speed - speed) + drive_extra_,
                            TURN_V * turn_.speed + TURN_P * spin + TURN_D * (turn_.speed - rate) + turn_extra_);

        time_ += dt;
        const bool there = std::abs(s.travel - (travel - travel0_)) < NEAR_IN && std::abs(s.heading - (heading - heading0_)) < NEAR_DEG
            && std::abs(s.lift - arm) < NEAR_ARM;
        still_ = there ? still_ + dt : 0;
        if (still_ >= SETTLE && time_ >= s.wait) {
            time_ = still_ = drive_extra_ = turn_extra_ = 0;
            if (++step_ == steps_.size()) state_ = DONE;
        }
        return out_;
    }

    bool done() const { return state_ == DONE; }
    bool stopped() const { return state_ == STOPPED; }

private:
    struct Step { double travel, heading, lift; bool grip; double wait; };      // from the start: in, degrees; then arm, claw, s
    enum { RUN, DONE, STOPPED } state_ = STOPPED;
    std::array<Step, 7> steps_{};
    std::size_t step_ = 0;
    Ramp drive_, turn_;
    double travel0_ = 0, heading0_ = 0, last_ = 0, last_travel_ = 0, time_ = 0, still_ = 0, drive_extra_ = 0, turn_extra_ = 0;
    Out out_{{0, 0}, config::LOADED, false};
};

}  // namespace control
