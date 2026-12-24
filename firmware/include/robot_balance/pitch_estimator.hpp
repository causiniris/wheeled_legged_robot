#pragma once

#include "robot_balance/config.hpp"
#include "robot_balance/mpu6050.hpp"

namespace robot_balance {

struct ImuSample {
  int16_t ax, ay, az, gx, gy, gz;
};

struct PitchUpdate {
  bool valid;
  const char* fault;
  ImuSample sample;
};

class PitchEstimator {
 public:
  bool initialize();
  bool calibrate(bool manual_zero = false);
  PitchUpdate update(float dt_s);
  void print_read_diagnostic(const ImuSample& sample) const;

  bool ready() const { return ready_; }
  float zero_deg() const { return zero_deg_; }
  float pitch_deg() const { return pitch_deg_; }
  float rate_deg_s() const { return rate_deg_s_; }
  float control_rate_deg_s() const { return control_rate_deg_s_; }
  uint32_t last_sample_us() const { return last_sample_us_; }
  uint32_t read_duration_us() const { return read_duration_us_; }

 private:
  friend struct BalanceNodeFixture;
  const char* read(ImuSample& sample);
  void warn_data_range(const char* reason);

  Mpu6050 mpu_{Wire, config::MPU6050_ADDRESS};
  float gyro_bias_ = 0.0f;
  float pitch_deg_ = 0.0f;
  float rate_deg_s_ = 0.0f;
  float control_rate_deg_s_ = 0.0f;
  float zero_deg_ = 0.0f;
  bool ready_ = false;
  uint32_t last_sample_us_ = 0;
  uint32_t last_warning_ms_ = 0;
  bool range_warning_sent_ = false;
  uint32_t read_duration_us_ = 0;
};

}  // namespace robot_balance
