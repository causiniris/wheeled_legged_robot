#pragma once

#include "robot_balance/balance_controller.hpp"
#include "robot_balance/mt6701_sensor.hpp"
#include "robot_balance/pitch_estimator.hpp"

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
  bool calibrate_imu(bool manual_calibration = false);
  bool recalibrate();
  bool update_pitch(float dt_s);
  bool pitch_change_exceeded(uint32_t time_us);
  void update_control(float dt_s);
  void adjust_trim(char key);
  void process_serial();
  void process_remote();
#if defined(ROBOT_LQR) && !defined(ROBOT_WIFI_REMOTE)
  uint32_t move_started_ms_ = 0;
  uint32_t last_move_key_ms_ = 0;
  bool move_key_seen_ = false;
  void expire_move();
#endif
  float remote_speed_ = 0.0f;
  float remote_turn_ = 0.0f;
  bool remote_owned_ = false;
  uint32_t remote_last_ms_ = 0;
  void print_settings() const;
  void print_motor_settings() const;
  void apply_wheel_pi();
  void start_wheel_test(uint8_t wheel, float speed_reference_rad_s);
  void publish_telemetry();
  void print_encoder_diagnostics(bool include_healthy = false) const;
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

  float trim_deg_ = config::INITIAL_TRIM_DEG;
  bool left_linked_ = false;
  bool right_linked_ = false;
  bool motors_ready_ = false;
  bool fault_latched_ = false;
  bool armed_ = false;
  const char* fault_reason_ = nullptr;
  bool autotune_guard_ = false;
  char wheel_pi_command_[32]{};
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
};

}  // namespace robot_balance
