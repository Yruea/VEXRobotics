// The part of the PROS 4 API that src/main.cpp uses, typed from the PROS docs, so the file can be compile-checked
// without the V5 toolchain. It does nothing. A real build with PROS is still the test that counts.
#pragma once
#include <cstdint>
#include <initializer_list>
#include <vector>

#define PROS_ERR (INT32_MAX)

namespace pros {
enum class MotorGears { red, green, blue, invalid };
enum class MotorUnits { degrees, rotations, counts, invalid };
enum class MotorBrake { coast, brake, hold, invalid };
enum controller_id_e_t { E_CONTROLLER_MASTER, E_CONTROLLER_PARTNER };
enum controller_analog_e_t { E_CONTROLLER_ANALOG_LEFT_X, E_CONTROLLER_ANALOG_LEFT_Y, E_CONTROLLER_ANALOG_RIGHT_X, E_CONTROLLER_ANALOG_RIGHT_Y };
enum controller_digital_e_t { E_CONTROLLER_DIGITAL_L1 = 6, E_CONTROLLER_DIGITAL_L2, E_CONTROLLER_DIGITAL_R1, E_CONTROLLER_DIGITAL_R2,
    E_CONTROLLER_DIGITAL_UP, E_CONTROLLER_DIGITAL_DOWN, E_CONTROLLER_DIGITAL_LEFT, E_CONTROLLER_DIGITAL_RIGHT,
    E_CONTROLLER_DIGITAL_X, E_CONTROLLER_DIGITAL_B, E_CONTROLLER_DIGITAL_Y, E_CONTROLLER_DIGITAL_A };

struct Motor {
    Motor(const std::int8_t port, const MotorGears = MotorGears::invalid, const MotorUnits = MotorUnits::invalid);
    std::int32_t move_voltage(const std::int32_t) const;
    std::int32_t brake() const;
    double get_position(const std::uint8_t = 0) const;
    double get_temperature(const std::uint8_t = 0) const;
    std::int32_t set_current_limit(const std::int32_t, const std::uint8_t = 0) const;
    std::int32_t set_brake_mode(const MotorBrake, const std::uint8_t = 0) const;
};
struct MotorGroup {
    MotorGroup(const std::initializer_list<std::int8_t>, const MotorGears = MotorGears::invalid, const MotorUnits = MotorUnits::invalid);
    std::int32_t move_voltage(const std::int32_t) const;
    std::vector<double> get_position_all() const;
    std::vector<double> get_temperature_all() const;
    std::int32_t set_current_limit_all(const std::int32_t) const;
};
struct Rotation {
    Rotation(const std::int8_t port);
    std::int32_t get_angle() const;
    std::int32_t set_reversed(bool) const;
};
struct Imu {
    Imu(const std::uint8_t port);
    std::int32_t reset(bool blocking = false) const;
    bool is_calibrating() const;
    double get_rotation() const;
};
struct Controller {
    explicit Controller(controller_id_e_t);
    std::int32_t get_analog(controller_analog_e_t);
    std::int32_t get_digital(controller_digital_e_t);
    std::int32_t get_digital_new_press(controller_digital_e_t);
    std::int32_t set_text(std::uint8_t, std::uint8_t, const char*);
    std::int32_t rumble(const char*);
    template <typename... P> std::int32_t print(std::uint8_t, std::uint8_t, const char*, P...) { return 1; }
};
struct Task { static void delay_until(std::uint32_t* const, const std::uint32_t); };
namespace adi { struct DigitalOut { explicit DigitalOut(std::uint8_t, bool = false); std::int32_t set_value(const std::int32_t) const; }; }
namespace competition { std::uint8_t is_connected(); }
namespace battery { double get_capacity(); }
std::uint32_t millis();
void delay(const std::uint32_t);
}  // namespace pros
