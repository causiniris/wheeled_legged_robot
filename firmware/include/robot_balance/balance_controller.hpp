#pragma once

#include "robot_balance/config.hpp"

namespace robot_balance {

struct PidGains {
  float kp = config::INITIAL_ANGLE_KP;
  float ki = config::INITIAL_ANGLE_KI;
  float kd = config::INITIAL_ANGLE_KD;
};

struct BalanceInput {
  BalanceInput() = default;
  BalanceInput(float pitch, float rate, float trim, float speed, float dt,
               float reference = 0.0f, float disturbance = 0.0f)
      : pitch_deg(pitch), pitch_rate_deg_s(rate), trim_deg(trim),
        wheel_speed_rad_s(speed), dt_s(dt), wheel_speed_reference_rad_s(reference),
        voltage_disturbance_v(disturbance) {}
  float pitch_deg;
  float pitch_rate_deg_s;
  float trim_deg;
  float wheel_speed_rad_s;
  float dt_s;
  float wheel_speed_reference_rad_s = 0.0f;
  float voltage_disturbance_v = 0.0f;
};

struct BalanceOutput {
  float voltage_v = 0.0f;
  float controller_voltage_v = 0.0f;
  float speed_lean_deg = 0.0f;
};

class BalanceController {
 public:
  BalanceOutput update(const BalanceInput& input);
  void stop();
  void reset();
  const BalanceOutput& output() const { return output_; }

  PidGains gains;

 private:
  friend struct BalanceNodeFixture;

  BalanceOutput output_;
  float angle_integral_ = 0.0f;
  float speed_integral_ = 0.0f;
  float filtered_speed_rad_s_ = 0.0f;
};

}  // namespace robot_balance
