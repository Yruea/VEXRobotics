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

// The robot on the field: x and y of its centre in inches, heading clockwise from facing away from the wall.
// Each side is a straight-line motor curve with the 2.5 A limit; friction and mass are assumed.
struct Robot {
    double kg = 6.9, weak = 1, wheel = 1, drag = 5, scrub = 1.2;    // right side strength, wheel size, N, Nm
    double x = 0, y = 0, h = 0, v = 0, w = 0, travel = 0;            // in, in, degrees, m/s, rad/s, in read by the encoders
    Sides now{0, 0};
    void step(Sides s) {
        for (int i = 0; i < 20; ++i) {
            const double t = DT / 20, half = 7 * 0.0254, top = 1.946;
            now.left += (s.left - now.left) * t / 0.02;             // the motor takes a moment to follow
            now.right += (s.right - now.right) * t / 0.02;
            const double vl = v + w * half, vr = v - w * half;
            const double fl = std::clamp(43 * (now.left - vl / top), -25.0, 25.0);
            const double fr = std::clamp(43 * (now.right - vr / top), -25.0, 25.0) * weak;
            v += (fl + fr - drag * std::tanh(v / 0.01)) / kg * t;
            w += ((fl - fr) * half - scrub * std::tanh(w / 0.05)) / (kg * 0.032) * t;
            h += w * 180 / PI * t;
            x += v / 0.0254 * std::sin(h * PI / 180) * t;
            y += v / 0.0254 * std::cos(h * PI / 180) * t;
            travel += v / 0.0254 * t / wheel;
        }
    }
    // Distance from a point on the field to the robot's outline (0 inside), and to a point ahead of its centre.
    double gap(double px, double py) const {
        const double s = std::sin(h * PI / 180), c = std::cos(h * PI / 180), dx = px - x, dy = py - y;
        const double ahead = dx * s + dy * c, aside = dx * c - dy * s;
        return std::hypot(std::max({ahead - 9.0, -8.625 - ahead, 0.0}), std::max(std::abs(aside) - 8.65, 0.0));
    }
    double lowest() const {     // of its corners, measured from the wall
        double low = 99;
        for (double a : {9.0, -8.625}) for (double b : {8.65, -8.65})
            low = std::min(low, y + a * std::cos(h * PI / 180) - b * std::sin(h * PI / 180));
        return low;
    }
};

struct Result { double miss = 99, time = 99; bool done = false, stopped = false, dropped = false; };

// Plays the autonomous routine from the wall and measures how far from the goal's middle the Pin was let go.
Result play(int side, Robot bot, double blocked_after = 99, double imu_lost_after = 99, double arm_start = config::LOADED) {
    Arm arm(0.5, arm_start);
    Lift lift;
    Autonomous routine;
    Result r;
    bot.y = 8.625;
    const double gx = side * config::GOAL_ASIDE, gy = bot.y + config::GOAL_AHEAD, h0 = bot.h;
    lift.start(arm.sensor(), arm.motor);
    routine.start(side, bot.travel, bot.h - h0 + 500, arm.sensor());
    bool gripped = false;
    for (int i = 0; i < 1500; ++i) {
        const double t = i * DT;
        const auto out = routine.update(bot.travel, t > imu_lost_after ? NAN : bot.h - h0 + 500, arm.sensor(), lift.fault(), DT);
        lift.go_to(out.lift);
        arm.step(lift.update(arm.sensor(), arm.motor, out.grip, DT));
        CHECK(!lift.fault());
        const double held = 7 + 6.5 * std::cos(arm.a * PI / 180) + 1.4;
        if (gripped && !out.grip) {
            r.dropped = true;
            r.miss = std::hypot(bot.x + held * std::sin(bot.h * PI / 180) - gx, bot.y + held * std::cos(bot.h * PI / 180) - gy);
            arm.kg = 0.35;
        }
        gripped = out.grip;
        const Robot before = bot;
        bot.step(out.drive);
        if (t > blocked_after) bot.x = before.x, bot.y = before.y, bot.travel = before.travel, bot.v = 0;    // pushed against something
        CHECK(bot.lowest() > -0.4);                                     // the wall
        CHECK(bot.gap(gx, gy) > 3.22);                                  // the goal
        for (double cup : {-49.82, -46.66, -43.50, 43.50, 46.66, 49.82, 20.39, -20.39}) CHECK(bot.gap(cup, 1.58) > 1.58);
        CHECK(bot.gap(0, 46.66) > 1.58);                                // the Pin at the Midfield's corner
        if (routine.done() && !r.done) r.done = true, r.time = t;
        if (routine.stopped()) {
            r.stopped = true;
            CHECK(out.drive.left == 0 && out.drive.right == 0);
        }
    }
    return r;
}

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

    // Toggle bars: a steady push that does not grow while the Toggle holds them up, a stop at the bottom, and back up
    {
        Arm arm(0.35, config::TOGGLE_READY);
        Lift lift;
        lift.start(arm.sensor(), arm.motor);
        lift.press(true);
        for (int i = 0; i < 500; ++i) {
            const double volts = lift.update(arm.sensor(), arm.motor, false, DT);
            arm.step(volts);
            if (arm.a < 98) arm.a = 98, arm.w = 0;          // resting on the Toggle
            CHECK(volts < -1 && volts > -3);
        }
        CHECK(arm.a == 98);
        for (int i = 0; i < 200; ++i) {                     // the Toggle has turned away from under them
            arm.step(lift.update(arm.sensor(), arm.motor, false, DT));
            CHECK(arm.a > config::TOGGLE_LOW - 5);
        }
        CHECK(std::abs(arm.a - config::TOGGLE_LOW) < 3);
        lift.press(false);
        run(lift, arm, config::TOGGLE_READY, false);

        Arm high(0.35, config::LOADED);                     // pressing with the arm over the pocket does nothing
        lift.start(high.sensor(), high.motor);
        lift.press(true);
        for (int i = 0; i < 200; ++i) high.step(lift.update(high.sensor(), high.motor, false, DT));
        CHECK(std::abs(high.a - config::LOADED) < 1.5);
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

    // autonomous: both sides, then a heavier, stickier, uneven robot. The Pin's tip has 0.48 in to spare in the goal's hole
    {
        Robot good, light, heavy, uneven;
        light.kg = 5, light.drag = 2, light.scrub = 0.5;
        heavy.kg = 8, heavy.drag = 10, heavy.scrub = 2.5;
        uneven.weak = 0.85;
        for (const Robot& bot : {good, light, heavy, uneven})
            for (int side : {-1, 1}) {
                const Result r = play(side, bot);
                std::printf("autonomous %+d, %.1f kg: %.2f in off, %.1f s\n", side, bot.kg, r.miss, r.time);
                CHECK(r.done && r.miss < 0.48 && r.time < 12);
            }
        // errors the robot cannot see: set down 1 degree off, wheels 1% small
        Robot crooked, small;
        crooked.h = 1;
        small.wheel = 1.01;
        std::printf("set down 1 degree off: %.2f in off. Wheels 1%% small: %.2f in off\n", play(1, crooked).miss, play(1, small).miss);

        // stop, and keep hold of the Pin, when something is in the way or a sensor drops out; never start with the arm elsewhere
        for (const Result& r : {play(1, good, 0.6), play(1, good, 99, 2.5), play(1, good, 99, 99, 150), play(0, good)})
            CHECK(r.stopped && !r.done && !r.dropped);
        Autonomous a;
        a.start(1, 0, 0, 150);
        CHECK(a.stopped() && !a.update(0, 0, 150, false, DT).grip);
        a.start(1, 0, 0, config::LOADED);
        CHECK(!a.stopped() && a.update(0, 0, config::LOADED, false, DT).grip);
    }
    std::puts("all control tests passed");
}
