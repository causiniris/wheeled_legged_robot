#pragma once

#include "robot_balance/config.hpp"

namespace robot_balance {

struct PidGains {
  float kp = config::INITIAL_ANGLE_KP;
  float ki = config::INITIAL_ANGLE_KI;
  float kd = config::INITIAL_ANGLE_KD;
};

struct BalanceInput {
  float pitch_deg;
  float pitch_rate_deg_s;
  float trim_deg;
  float wheel_speed_rad_s;
  float dt_s;
};

struct BalanceOutput {
  float voltage_v = 0.0f;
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
