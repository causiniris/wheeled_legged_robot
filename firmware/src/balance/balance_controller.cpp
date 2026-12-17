#include "robot_balance/balance_controller.hpp"

#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

BalanceOutput BalanceController::update(const BalanceInput& input) {
  filtered_speed_rad_s_ += input.dt_s / (0.10f + input.dt_s) *
                           (input.wheel_speed_rad_s - filtered_speed_rad_s_);
  // A default zero reference preserves the tuned standing controller.
  output_.speed_lean_deg = control_math::speedLeanDeg(
    filtered_speed_rad_s_ - input.wheel_speed_reference_rad_s, input.dt_s,
    SPEED_KP, SPEED_KI, MAX_SPEED_LEAN_DEG, speed_integral_);
  output_.controller_voltage_v = control_math::voltagePid(
    input.pitch_deg, input.trim_deg + output_.speed_lean_deg, input.pitch_rate_deg_s,
    gains.kp, gains.ki, gains.kd, input.dt_s, MOTOR_VOLTAGE_LIMIT, angle_integral_);
  output_.voltage_v = control_math::clamp(
    output_.controller_voltage_v + input.voltage_disturbance_v,
    -MOTOR_VOLTAGE_LIMIT, MOTOR_VOLTAGE_LIMIT);
  return output_;
}

void BalanceController::stop() {
  output_ = {};
  speed_integral_ = 0.0f;
  angle_integral_ = 0.0f;
}

void BalanceController::reset() {
  stop();
  filtered_speed_rad_s_ = 0.0f;
}

}  // namespace robot_balance
