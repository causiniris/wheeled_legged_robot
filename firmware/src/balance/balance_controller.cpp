#include "robot_balance/balance_controller.hpp"

#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

BalanceOutput BalanceController::update(const BalanceInput& input) {
  filtered_speed_rad_s_ += input.dt_s / (0.10f + input.dt_s) *
                           (input.wheel_speed_rad_s - filtered_speed_rad_s_);
  // Keep the wheel filter current, but only apply PI during a travel command.
  if (input.speed_reference_rad_s == 0.0f) {
    speed_integral_ = 0.0f;
    output_.speed_lean_deg = 0.0f;
  } else {
    output_.speed_lean_deg = control_math::speedLeanDeg(
      filtered_speed_rad_s_ - input.speed_reference_rad_s, input.dt_s,
      speed_kp, speed_ki, MAX_SPEED_LEAN_DEG, speed_integral_);
  }
  output_.voltage_v = control_math::voltagePid(
    input.pitch_deg, input.trim_deg + output_.speed_lean_deg, input.pitch_rate_deg_s,
    gains.kp, gains.ki, gains.kd, input.dt_s, MOTOR_VOLTAGE_LIMIT, angle_integral_);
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
