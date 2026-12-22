// Runs the control maths against a simple model of the robot. python code/test/run.py
#include <cstdio>
#include <cstdlib>
#include <initializer_list>
#include "../include/control.hpp"

using namespace control;
#define CHECK(x) do { if (!(x)) { std::printf("FAILED line %d: %s\n", __LINE__, #x); std::exit(1); } } while (0)

constexpr double PI = 3.14159265358979, DT = 0.01, ARM_M = 6.5 * 0.0254;

// The arm on its 200 rpm motor: published torque curve and 2.0 A limit, as in analysis/drivetrain.py.
struct Arm {
    double kg, a, w = 0, motor;             // moving mass at the wrist, degrees, deg/s
    double seen;                            // the readings arrive one step late
    bool reversed = false, loose = false;   // sensor mounted the wrong way; sensor shaft not turning with the arm
    double first;
    Arm(double kg_, double a_) : kg(kg_), a(a_), motor(a_ * config::LIFT_RATIO), seen(a_), first(a_) {}
    double sensor() const { return loose ? first : reversed ? 2 * first - seen : seen; }
    void step(double volts) {
        seen = a;
        motor = a * config::LIFT_RATIO;
        for (int i = 0; i < 20; ++i) {
            const double h = DT / 20, wm = w * PI / 180 * config::LIFT_RATIO;
            const double top = 2 * 122.7 * PI / 30, limit = 1.05 * config::LIFT_MA / 2500.0;
            double t = std::clamp(3.97 / 2 * (volts / 12 - wm / top), -limit, limit) * config::LIFT_RATIO * 0.9;
            t -= kg * 9.81 * ARM_M * std::cos(a * PI / 180) + 0.1 * std::tanh(w / 2);
            w += t / (kg * ARM_M * ARM_M + 0.003) * 180 / PI * h;
            a += w * h;
        }
    }
};

// Time to settle within 1.5 degrees; also checks the travel limits all the way.
double run(Lift& lift, Arm& arm, double goal, bool closed) {
    lift.go_to(goal);
    double settled = 0;
    for (int i = 0; i < 400; ++i) {
        arm.step(lift.update(arm.sensor(), arm.motor, closed, DT));
        CHECK(!lift.fault());
        CHECK(arm.a > 8.5 && arm.a < config::LOADED + 2);
        if (std::abs(arm.a - goal) > 1.5) settled = (i + 1) * DT;
    }
    CHECK(settled < 4);
    return settled;
}

int main() {
    // sticks and mixing
    CHECK(stick(0) == 0 && stick(5) == 0 && stick(127) == 1 && stick(-127) == -1);
    CHECK(stick(2147483647) == 0);      // what PROS returns when it cannot read the controller
    CHECK(arcade(1, 0).left == 1 && arcade(1, 0).right == 1);
    CHECK(arcade(0, 1).left == 1 && arcade(0, 1).right == -1);
    CHECK(arcade(1, 1).left == 1 && arcade(1, 1).right == 0);

    // sensor to arm angle
    CHECK(std::abs(arm_angle(config::LIFT_RAW_AT_LOADED) - config::LOADED) < 1e-9);
    CHECK(std::abs(arm_angle(std::fmod(config::LIFT_RAW_AT_LOADED + 360 - 201.4, 360)) - 10) < 1e-9);
    CHECK(!std::isfinite(arm_angle(NAN)));

    // every goal and back: empty claw (0.35 kg at the wrist from the CAD), full claw (VEX lists a Cup and a Pin
    // at 0.15 kg together), and twice that
    for (double kg : {0.35, 0.5, 1.0}) {
        for (double goal : {config::ALLIANCE, config::NEUTRAL, config::CENTRE}) {
            Arm arm(kg, config::LOADED);
            Lift lift;
            lift.start(arm.sensor(), arm.motor);
            const double up = run(lift, arm, goal, true);
            arm.kg = 0.35;      // it only goes back into the pocket with the claw open, so empty
            const double down = run(lift, arm, config::LOADED, false);
            std::printf("%.2f kg  to %3.0f deg in %.2f s, back in %.2f s\n", kg, goal, up, down);
        }
    }

    // a closed claw waits above the pocket, then goes down once it opens
    {
        Arm arm(0.5, 90);
        Lift lift;
        lift.start(arm.sensor(), arm.motor);
        lift.go_to(config::LOADED);
        for (int i = 0; i < 300; ++i) {
            arm.step(lift.update(arm.sensor(), arm.motor, true, DT));
            CHECK(arm.a < 150);
        }
        CHECK(std::abs(arm.a - config::HOVER) < 1.5);
        run(lift, arm, config::LOADED, false);
    }

    // sensor backwards, loose or unplugged: stop early and stay stopped until start()
    for (int kind = 0; kind < 3; ++kind) {
        Arm arm(0.5, 150);
        arm.reversed = kind == 0;
        arm.loose = kind == 1;
        Lift lift;
        lift.start(arm.sensor(), arm.motor);
        lift.go_to(config::NEUTRAL);
        for (int i = 0; i < 300 && !lift.fault(); ++i)
            arm.step(lift.update(kind == 2 && i > 20 ? NAN : arm.sensor(), arm.motor, false, DT));
        CHECK(lift.fault());
        CHECK(std::abs(arm.a - 150) < 25);
        CHECK(lift.update(arm.a, arm.motor, false, DT) == 0);
        lift.start(arm.a, arm.motor);
        CHECK(!lift.fault());
    }
    CHECK(Lift().fault());      // never moves before start()

    // heading hold: one side 10% weaker, 3 s straight
    for (bool hold : {false, true}) {
        HeadingHold h;
        double heading = 40, rate = 0;
        for (int i = 0; i < 300; ++i) {
            const auto s = arcade(0.7, hold ? h.update(0.7, 0, heading, DT) : 0);
            const double want = (s.left - 0.9 * s.right) * 380;     // deg/s: 77 in/s over a 14.6 in track, less scrub
            rate += (want - rate) * DT / 0.12;
            heading += rate * DT;
        }
        std::printf("heading drift, hold %s: %.1f deg\n", hold ? "on" : "off", heading - 40);
        CHECK(hold ? std::abs(heading - 40) < 5 : std::abs(heading - 40) > 30);
    }
    HeadingHold h;
    CHECK(h.update(0.5, 0.2, NAN, DT) == 0.2 && h.update(0.5, 0.2, 10, DT) == 0.2 && h.update(0, 0, 10, DT) == 0);
    std::puts("all control tests passed");
}
