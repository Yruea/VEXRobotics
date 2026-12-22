// Control maths with no hardware in it, so test/control_test.cpp can run it on a computer.
#pragma once
#include <algorithm>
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

// Moves the arm to an angle along a speed-limited path and holds it there.
class Lift {
public:
    static constexpr double SPEED = 150, ACCEL = 300;       // deg/s, deg/s2
    static constexpr double G = 1.0, V = 0.041, P = 0.6, D = 0.01, I = 1.5;     // volts; from the simulation, tune on the robot
    static constexpr double DISAGREE = 15;                  // deg between sensor and motor before it stops

    // Call when control starts and to clear a fault: hold where the arm is now.
    void start(double angle, double motor_deg) {
        fault_ = !std::isfinite(angle) || !std::isfinite(motor_deg);
        target_ = goal_ = path_ = last_ = angle;
        speed_ = extra_ = 0;
        offset_ = angle - motor_deg / config::LIFT_RATIO;
    }

    void go_to(double angle) { goal_ = std::clamp(angle, config::LIFT_MIN, config::LOADED); }

    // Volts for the motor. Zero after a fault, when the caller must brake instead.
    double update(double angle, double motor_deg, bool claw_closed, double dt) {
        // A lost sensor, a loose shaft or a wrong sign all show up as the two readings drifting apart.
        if (!std::isfinite(angle) || !std::isfinite(motor_deg) ||
            std::abs(angle - motor_deg / config::LIFT_RATIO - offset_) > DISAGREE) fault_ = true;
        if (fault_) return 0;

        // A closed claw coming back would hit the Cup in the pocket. One already in the pocket may close and leave.
        // The 15 degrees keep a small overshoot at HOVER from counting as "already in the pocket".
        target_ = claw_closed && angle < config::HOVER + 15 ? std::min(goal_, config::HOVER) : goal_;

        const double left = target_ - path_;
        const double brake = std::sqrt(2 * ACCEL * std::abs(left));
        const double want = std::copysign(std::min({SPEED, brake, std::abs(left) / dt}), left);
        speed_ += std::clamp(want - speed_, -ACCEL * dt, ACCEL * dt);
        path_ += speed_ * dt;

        // Learns the load once the path has arrived, so a full claw does not hang low. It is part of the weight, so it
        // follows the arm angle like G does, and starts over when the claw picks up or lets go.
        const double pull = std::cos(angle * 3.14159265358979 / 180);
        if (claw_closed != was_closed_) extra_ = 0;
        was_closed_ = claw_closed;
        if (std::abs(target_ - path_) < 2 && std::abs(pull) > 0.3)
            extra_ = std::clamp(extra_ + std::copysign(I, pull) * (path_ - angle) * dt, -2.5, 2.5);

        const double rate = (angle - last_) / dt;
        last_ = angle;
        const double volts = (G + extra_) * pull + V * speed_ + P * (path_ - angle) + D * (speed_ - rate);
        return std::clamp(volts, -12.0, 12.0);
    }

    bool fault() const { return fault_; }
    double target() const { return target_; }

private:
    bool fault_ = true;         // no movement before start()
    bool was_closed_ = false;
    double goal_ = 0, target_ = 0, path_ = 0, speed_ = 0, last_ = 0, offset_ = 0, extra_ = 0;
};

}  // namespace control
