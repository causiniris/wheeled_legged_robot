#include "robot_balance/balance_controller.hpp"

#include "robot_balance/control_math.hpp"

namespace robot_balance {
using namespace config;

BalanceOutput BalanceController::update(const BalanceInput& input) {
#ifdef ROBOT_LQR
  // Fixed legs, no slip: absolute wheel rate = shaft rate + body rate.
  // Common Uq = -Kx, x = [axle speed (m/s), pitch (rad), pitch rate (rad/s)].
  static_assert(BALANCE_PERIOD_US == 5000, "Redesign LQR for the selected period");
  const float theta = control_math::wrapDeg(input.pitch_deg - input.trim_deg) * control_math::RAD_PER_DEG;
  const float rate = input.pitch_rate_deg_s * control_math::RAD_PER_DEG;
  constexpr float radius_m = 0.0425f;
  const float speed = radius_m * (input.wheel_speed_rad_s + rate);
  float speed_error = speed;
#ifdef ROBOT_WIFI_REMOTE
  // Only a held direction supplies a reference. Keep the neutral calculation
  // identical to the wired regulator, including the measured wheel feedback.
  if (input.speed_reference_rad_s != 0.0f)
    speed_error -= radius_m * input.speed_reference_rad_s;
#endif
  const float voltage = 9.997018f * speed_error + 72.999945f * theta + 7.935527f * rate;
  output_.voltage_v = control_math::clamp(voltage, -MOTOR_VOLTAGE_LIMIT, MOTOR_VOLTAGE_LIMIT);
#else
  filtered_speed_rad_s_ += input.dt_s / (0.10f + input.dt_s) *
                           (input.wheel_speed_rad_s - filtered_speed_rad_s_);
  // Zero reference requests zero wheel speed, including after button release.
  output_.speed_lean_deg = control_math::speedLeanDeg(
    filtered_speed_rad_s_ - input.speed_reference_rad_s, input.dt_s,
    speed_kp, speed_ki, MAX_SPEED_LEAN_DEG, speed_integral_);
  output_.voltage_v = control_math::voltagePid(
    input.pitch_deg, input.trim_deg + output_.speed_lean_deg, input.pitch_rate_deg_s,
    gains.kp, gains.ki, gains.kd, input.dt_s, MOTOR_VOLTAGE_LIMIT, angle_integral_);
#endif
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
