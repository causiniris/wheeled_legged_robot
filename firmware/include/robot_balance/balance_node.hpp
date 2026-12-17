#pragma once

#include "robot_balance/balance_controller.hpp"
#include "robot_balance/mt6701_sensor.hpp"
#include "robot_balance/pitch_estimator.hpp"

#include "robot_balance/body_id.hpp"

namespace robot_balance {

class BalanceNode {
 public:
  void setup();
  void spin_once();

 private:
  friend struct BalanceNodeFixture;

  bool driving() const;
  bool can_start();
  void stop_motors(const char* reason);
  void latch_fault(const char* reason);
  bool calibrate_imu();
  bool update_pitch(float dt_s);
  bool pitch_change_exceeded(uint32_t time_us);
  void update_control(float dt_s);
  void process_serial();
  void print_settings() const;
  void print_motor_settings() const;
  void apply_wheel_pi();
  void start_wheel_test(uint8_t wheel, float speed_reference_rad_s);
  void publish_telemetry();
  void print_encoder_diagnostics(bool include_healthy = false) const;
  void process_body_id_command(const char* line);
  void start_body_id_trial(body_id::Mode mode, float amplitude, float frequency_hz,
                           float active_s);
  void finish_body_id_trial(const char* reason);
  void publish_body_id_sample(uint32_t now_us, int phase, float vref_m_s,
                              float voltage_disturbance_v, float axle_speed_m_s);
  static bool initialize_motor(
    BLDCMotor& motor, BLDCDriver3PWM& driver, Mt6701Sensor& sensor, bool& linked,
    const char* label);

  struct PitchSample {
    uint32_t time_us;
    float angle_deg;
  };
  // Include both endpoints of the 500 ms window at the fastest control rate.
  static constexpr unsigned PITCH_HISTORY_SIZE =
    config::PITCH_CHANGE_WINDOW_US / config::BALANCE_PERIOD_US + 1;
  PitchSample pitch_history_[PITCH_HISTORY_SIZE];
  unsigned pitch_history_count_ = 0;
  unsigned pitch_history_next_ = 0;

  BalanceController controller_;
  PitchEstimator estimator_;
  Mt6701Sensor left_sensor_{Wire};
  Mt6701Sensor right_sensor_{Wire1};
  BLDCMotor left_motor_{config::POLE_PAIRS};
  BLDCMotor right_motor_{config::POLE_PAIRS};
  BLDCDriver3PWM left_driver_{config::LEFT_IN1, config::LEFT_IN2, config::LEFT_IN3, config::LEFT_EN};
  BLDCDriver3PWM right_driver_{config::RIGHT_IN1, config::RIGHT_IN2, config::RIGHT_IN3, config::RIGHT_EN};

  float trim_deg_ = 0.0f;
  bool left_linked_ = false;
  bool right_linked_ = false;
  bool motors_ready_ = false;
  bool fault_latched_ = false;
  bool armed_ = false;
  const char* fault_reason_ = nullptr;
  bool autotune_guard_ = false;
  char wheel_pi_command_[120]{};
  uint8_t wheel_pi_command_length_ = 0;
  bool receiving_wheel_pi_ = false;
  bool discard_wheel_pi_ = false;
  uint8_t test_wheel_ = 0;
  float test_speed_rad_s_ = 0.0f;
  uint32_t test_start_ms_ = 0;
  uint32_t last_autotune_heartbeat_ms_ = 0;
  uint32_t last_control_us_ = 0;
  uint32_t last_telemetry_ms_ = 0;
  uint32_t last_foc_us_ = 0;
  uint32_t max_foc_gap_us_ = 0;
  body_id::Trial body_id_trial_;
  bool body_id_configured_ = false;
  uint32_t last_body_id_heartbeat_ms_ = 0;
#ifdef BODY_ID_EXPERIMENT
  char body_id_command_[120]{};
  uint8_t body_id_command_length_ = 0;
  bool receiving_body_id_command_ = false;
  bool discard_body_id_command_ = false;
#endif
};

}  // namespace robot_balance
