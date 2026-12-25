#pragma once

#include "robot_balance/config.hpp"

namespace robot_balance {

struct PidGains {
#ifdef ROBOT_LQR
  float kp = 0, ki = 0, kd = 0;
#else
  float kp = config::INITIAL_ANGLE_KP;
  float ki = config::INITIAL_ANGLE_KI;
  float kd = config::INITIAL_ANGLE_KD;
#endif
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
#ifdef ROBOT_LQR
  // Retain the serial schema, reporting zero for inactive PID gains.
  float speed_kp = 0.0f;
  float speed_ki = 0.0f;
#else
  float speed_kp = config::SPEED_KP;
  float speed_ki = config::SPEED_KI;
#endif

 private:
  friend struct BalanceNodeFixture;

  BalanceOutput output_;
  float angle_integral_ = 0.0f;
  float speed_integral_ = 0.0f;
  float filtered_speed_rad_s_ = 0.0f;
};

}  // namespace robot_balance
