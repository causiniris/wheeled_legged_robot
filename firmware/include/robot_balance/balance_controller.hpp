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
  float speed_reference_rad_s;
  BalanceInput(float pitch, float rate, float trim, float speed, float dt, float reference = 0.0f)
      : pitch_deg(pitch), pitch_rate_deg_s(rate), trim_deg(trim), wheel_speed_rad_s(speed),
        dt_s(dt), speed_reference_rad_s(reference) {}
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
  float speed_kp = config::SPEED_KP;
  float speed_ki = config::SPEED_KI;

 private:
  friend struct BalanceNodeFixture;

  BalanceOutput output_;
  float angle_integral_ = 0.0f;
  float speed_integral_ = 0.0f;
  float filtered_speed_rad_s_ = 0.0f;
};

}  // namespace robot_balance
